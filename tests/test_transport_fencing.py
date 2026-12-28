"""Actual offline navigation worker + event-controlled app sockets.

Only observations and external I/O are faked. Navigation, packet construction,
leases, cancellation, watchdog and stop transactions execute production code.
The final test documents the known limit: an already-entered write cannot be revoked.
"""
import http.client
import importlib.util
import json
from pathlib import Path
import socket
import threading
import time
from types import SimpleNamespace
import unittest
from typing import Any
from unittest.mock import patch


SPEC = importlib.util.spec_from_file_location(
    "beep_transport_fencing", Path(__file__).resolve().parents[1] / "beep_bridge/beep_bridge.py")
assert SPEC is not None and SPEC.loader is not None
bridge: Any = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(bridge)


class SocketRig:
    def __init__(self, stage=None, behavior="block"):
        self.stage = stage
        self.behavior = behavior
        self.entered = threading.Event()
        self.release = threading.Event()
        self.writes = []
        self.connections = 0
        self.recv_count = 0
        self.triggered = False
        self.nonblocking = []

    def gate(self, stage):
        if self.triggered or self.stage != stage:
            return False
        self.triggered = True
        self.entered.set()
        if not self.release.wait(3):
            raise AssertionError("test failed to release transport event")
        if self.behavior == "timeout":
            raise TimeoutError("injected transport timeout")
        return True

    def connect(self, *_args, **_kwargs):
        self.connections += 1
        number = self.connections
        if number == 1:
            self.gate("connect")
        rig = self

        class FakeSocket:
            def __enter__(self):
                return self

            def __exit__(self, *_):
                return False

            def settimeout(self, _value):
                pass

            def setblocking(self, value):
                rig.nonblocking.append(value)

            def recv(self, _size):
                rig.recv_count += 1
                if number == 1:
                    rig.gate("recv")
                return b"ready"

            def sendall(self, data):
                rig.writes.append((number, bytes(data)))

            def send(self, data):
                stage = "mode" if data == bridge.pkt(0x0F, [1]) else "motion"
                gated = number == 1 and rig.gate(stage)
                if gated and rig.behavior == "block":
                    # A full send buffer did not accept any bytes. Production
                    # must revalidate before retrying, not silently sendall.
                    raise BlockingIOError()
                if gated and rig.behavior == "partial":
                    rig.writes.append((number, bytes(data[:2])))
                    return 2
                rig.writes.append((number, bytes(data)))
                return len(data)

        return FakeSocket()


class TransportFencingTests(unittest.TestCase):
    def setUp(self):
        bridge._reset_motion_state_for_tests()
        bridge._reset_mission_state_for_tests()
        self.addCleanup(bridge._reset_motion_state_for_tests)
        self.addCleanup(bridge._reset_mission_state_for_tests)
        self.status = {
            "scan_seen": True, "scan_age_s": 0.01,
            "sectors": dict.fromkeys(
                ("front", "front_left", "front_right", "left", "right", "rear"), 2.0),
            "slam": {"usable": True, "pose_valid": True,
                     "pose_age_s": 0.01, "map_age_s": 0.01},
            "pose": {"x": 0, "y": 0, "yaw": 0},
        }
        self.lease = bridge.MotionLease("transport-lease", "offline", time.monotonic() + 60)
        self.mission = {
            "id": "transport-mission", "lease_id": self.lease.lease_id,
            "lease": self.lease, "mode": "explore", "state": "running",
            "duration_s": 0.15, "started_at": None, "finished_at": None,
        }
        bridge._active_motion_lease = self.lease
        bridge._active_mission = self.mission
        self.workers = []
        self.rig = SocketRig()
        patches: Any = (
            ("snapshot", {"side_effect": lambda *a, **k: self.status}),
            ("MOTOR_BACKEND", {"new": "app"}),
            ("sdk_init", {"side_effect": AssertionError("SDK hardware forbidden")}),
        )
        for target, kwargs in patches:
            p = patch.object(bridge, target, **kwargs)
            p.start()
            self.addCleanup(p.stop)
        for target in ("socket.create_connection", "urllib.request.urlopen"):
            p = patch(target, side_effect=AssertionError("network forbidden"))
            p.start()
            self.addCleanup(p.stop)
        p = patch.object(bridge.socket, "create_connection", side_effect=lambda *a, **k: self.rig.connect(*a, **k))
        p.start()
        self.addCleanup(p.stop)
        self.addCleanup(self.cleanup_workers)

    def cleanup_workers(self):
        self.lease.cancel_event.set()
        self.rig.release.set()
        for worker in self.workers:
            worker.join(4)
            self.assertFalse(worker.is_alive(), "transport/ownership lock deadlock")

    def start(self, stage=None, behavior="block", curve=False):
        self.rig = SocketRig(stage, behavior)
        if curve:
            self.status["sectors"]["right"] = 1.0
        worker = threading.Thread(target=bridge._autonomous_mission_worker,
                                  args=(self.mission, self.lease, {"save": False}), daemon=True)
        self.workers.append(worker)
        worker.start()
        if stage:
            self.assertTrue(self.rig.entered.wait(2), "worker did not reach actual transport")
        return worker

    def finish(self, worker):
        self.rig.release.set()
        worker.join(4)
        self.assertFalse(worker.is_alive(), "worker failed to drain")
        self.assertIsNotNone(self.mission["finished_at"])

    def first_writes(self):
        return [packet for connection, packet in self.rig.writes if connection == 1]

    def test_worker_happy_path_reaches_nonblocking_transport(self):
        worker = self.start()
        self.finish(worker)
        self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1]), bridge.pkt(0x11, [0, 100])])
        self.assertTrue(self.rig.nonblocking)
        self.assertEqual(set(self.rig.nonblocking), {False})

    def test_cancel_during_connect_has_no_motion_transaction_writes(self):
        worker = self.start("connect")
        self.lease.cancel_event.set()
        self.finish(worker)
        self.assertEqual(self.first_writes(), [])

    def test_expiry_during_greeting_has_no_motion_transaction_writes(self):
        worker = self.start("recv")
        self.lease.deadline = time.monotonic() - 1
        self.finish(worker)
        self.assertEqual(self.first_writes(), [])
        self.assertTrue(self.lease.cancel_event.is_set())

    def test_optional_greeting_timeout_allows_valid_owned_motion(self):
        worker = self.start("recv", "timeout")
        self.finish(worker)
        self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1]),
                                               bridge.pkt(0x11, [0, 100])])

    def test_optional_greeting_timeout_allows_owned_reverse_packet(self):
        self.rig = SocketRig("recv", "timeout")
        self.rig.release.set()
        bridge.motion_context.lease = self.lease
        try:
            bridge.app_send("backward")
        finally:
            del bridge.motion_context.lease
        self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1]),
                                               bridge.pkt(0x11, [0, 0x9C])])

    def test_full_scale_reverse_and_stop_extend_slam_settling_window(self):
        self.rig = SocketRig()
        with patch.dict(bridge.state, {"moving": False, "last_motion_at": None}):
            bridge.motion_context.lease = self.lease
            try:
                bridge.app_send("backward", step=10)
            finally:
                del bridge.motion_context.lease
            self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1]),
                                                   bridge.pkt(0x11, [0, 0x9C])])
            started = bridge.state["last_motion_at"]
            self.assertIsNotNone(started)
            bridge.app_send("stop")
            stopped = bridge.state["last_motion_at"]
            self.assertGreaterEqual(stopped, started)
            self.assertFalse(bridge.state["moving"])
            bridge.app_send("stop")
            self.assertEqual(bridge.state["last_motion_at"], stopped)

    def test_every_app_motion_direction_updates_slam_motion_clock(self):
        for action in ("forward", "back", "backward", "turnleft", "turnright"):
            with self.subTest(action=action), patch.dict(
                    bridge.state, {"moving": False, "last_motion_at": None}):
                self.rig = SocketRig()
                bridge.motion_context.lease = self.lease
                try:
                    bridge.app_send(action)
                finally:
                    del bridge.motion_context.lease
                self.assertIsNotNone(bridge.state["last_motion_at"])
                self.assertTrue(bridge.state["moving"])

    def test_cancel_during_greeting_timeout_still_fences_motion(self):
        worker = self.start("recv", "timeout")
        self.lease.cancel_event.set()
        self.finish(worker)
        self.assertEqual(self.first_writes(), [])

    def test_stale_sensors_after_greeting_timeout_still_fence_motion(self):
        worker = self.start("recv", "timeout")
        self.status["scan_age_s"] = 30
        self.finish(worker)
        self.assertEqual(self.first_writes(), [])

    def test_cancel_during_mode_backpressure_does_not_retry(self):
        worker = self.start("mode")
        self.lease.cancel_event.set()
        self.finish(worker)
        self.assertEqual(self.first_writes(), [])

    def test_cancel_during_curve_translation_suppresses_translation_and_yaw(self):
        worker = self.start("motion", curve=True)
        self.lease.cancel_event.set()
        self.finish(worker)
        self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1])])

    def test_write_timeout_suppresses_remaining_packets(self):
        worker = self.start("motion", "timeout", curve=True)
        self.finish(worker)
        self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1])])
        self.assertTrue(self.lease.cancel_event.is_set())

    def test_partial_write_is_not_retried_after_cancellation(self):
        worker = self.start("motion", "partial", curve=True)
        self.lease.cancel_event.set()
        self.finish(worker)
        # Bytes accepted by an in-flight call cannot be recalled. No remainder
        # or later yaw packet may be sent after that call returns.
        self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1]), b"$0"])

    def test_collision_change_during_backpressure_vetoes_retry(self):
        worker = self.start("motion")
        self.status["sectors"]["front"] = 0.1
        self.finish(worker)
        self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1])])
        self.assertTrue(self.lease.cancel_event.is_set())

    def test_detected_veto_remains_the_terminal_cause_when_cancel_races(self):
        # Interleave the exact cancel request after the real guard saw the veto.
        server = bridge.ThreadingHTTPServer(("127.0.0.1", 0), bridge.Handler)
        http_worker = threading.Thread(target=server.serve_forever, daemon=True)
        http_worker.start()
        self.addCleanup(http_worker.join, 2)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

        def cancel_over_loopback(replies):
            conn = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=4)
            try:
                # The shared create_connection is fenced for fake motor sockets.
                conn.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                conn.sock.settimeout(4)
                conn.sock.connect(("127.0.0.1", server.server_port))
                conn.request("POST", "/mission/cancel", json.dumps({
                    "mission_id": self.mission["id"], "lease_id": self.lease.lease_id}))
                response = conn.getresponse()
                replies.append((response.status, json.loads(response.read())))
            finally:
                conn.close()

        original_guard = bridge.app_packet_guard
        for stage, behavior, expected in (
            ("recv", "block", []),
            ("mode", "block", []),
            ("mode", "partial", [b"$0"]),
            ("motion", "block", [bridge.pkt(0x0F, [1])]),
            ("motion", "partial", [bridge.pkt(0x0F, [1]), b"$0"]),
        ):
            with self.subTest(stage=stage, behavior=behavior):
                self.status["sectors"]["left"] = 2.0
                self.status.update(scan_count=100, scan_provenance=None)
                self.lease = bridge.MotionLease("transport-" + behavior + stage, "offline", time.monotonic() + 60)
                self.mission.update(lease=self.lease, lease_id=self.lease.lease_id, finished_at=None)
                bridge._active_motion_lease = self.lease
                bridge._active_mission = self.mission
                observed = threading.Event()
                drain = threading.Event()

                def hold_veto(*args, **kwargs):
                    try:
                        original_guard(*args, **kwargs)
                    except bridge.AppPacketCollisionVeto:
                        observed.set()
                        if not drain.wait(3):
                            raise AssertionError("cancel did not reach a known veto")
                        raise

                with patch.object(bridge, "app_packet_guard", side_effect=hold_veto):
                    worker = self.start(stage, behavior)
                    # The 0.035 m ray is valid for the guard, but excluded from
                    # the legacy downsampled occupancy scan (floor 0.04 m).
                    beam = SimpleNamespace(angle_min=0.0, angle_increment=bridge.math.pi/4,
                        ranges=[2.0]*2 + [0.035] + [2.0]*5, range_max=12.0,
                        header=SimpleNamespace(frame_id="laser", stamp=SimpleNamespace(sec=3, nanosec=4)))
                    with patch.dict(bridge.state, scan_count=100):
                        bridge.scan_callback(beam)
                        self.status.update(scan_count=bridge.state["scan_count"],
                                           sectors=bridge.state["sectors"],
                                           scan_provenance=bridge.state["scan_provenance"])
                    self.rig.release.set()
                    replies = []
                    cancel = threading.Thread(target=cancel_over_loopback, args=(replies,), daemon=True)
                    try:
                        self.assertTrue(observed.wait(1), "live veto was not observed")
                        self.status.update(scan_count=102, sectors={**self.status["sectors"], "left": 2.0},
                                           scan_provenance=None)
                        cancel.start()
                        self.workers.append(cancel)
                        self.assertTrue(self.lease.cancel_event.wait(1), "cancel did not latch")
                    finally:
                        drain.set()
                        self.finish(worker)
                        if cancel.ident:
                            cancel.join(4)
                    self.assertFalse(cancel.is_alive())
                self.assertEqual(self.first_writes(), expected)
                self.assertEqual(len(replies), 1)
                self.assertEqual(replies[0][0], 200)
                self.assertTrue(replies[0][1]["cancelled"])
                self.assertEqual(self.mission["state"], "failed")
                self.assertEqual(self.mission["cause"], "clearance_veto")
                self.assertEqual(self.mission["primitive_reason"], "app_packet_collision_veto")
                self.assertTrue(self.mission["stop_confirmed"])
                self.assertIsNotNone(self.mission["release_id"])
                veto, = [e for e in self.mission["stop_provenance"] if e["reason"] == "app_packet_collision_veto"]
                cancel_record, = [e for e in self.mission["stop_provenance"] if e["kind"] == "cancel"]
                self.assertIs(cancel_record["bytes_possibly_written"], bool(expected))
                self.assertIsNone(cancel_record["scan_id"])  # Cancel did not consult a LiDAR sample.
                self.assertIsNone(cancel_record["sectors"])
                self.assertEqual(bridge.mission_snapshot()["stop_provenance"], self.mission["stop_provenance"])
                self.assertEqual((veto["scan_id"], veto["sectors"]["left"]), (101, 0.035))
                self.assertEqual(veto["scan"]["stamp_ros_ns"], 3_000_000_004)
                self.assertEqual(veto["scan"]["sector_min_beams"]["left"],
                                 {"index": 2, "angle_deg": 90.0, "range_m": 0.035})
                self.assertEqual(veto["lease_id"], self.lease.lease_id)
                self.assertEqual(veto["mission_id"], self.mission["id"])
                self.assertEqual(veto["command"], "forward")
                self.assertIs(veto["bytes_possibly_written"], bool(expected))
                timing = veto["timing"]
                self.assertLessEqual(timing["pre_gate_s"], timing["stop_decision_s"])
                if stage != "recv":
                    self.assertLessEqual(timing["pre_gate_s"], timing["pre_write_s"])
                    self.assertLessEqual(timing["pre_write_s"], timing["stop_decision_s"])
                else:
                    self.assertIsNone(timing["pre_write_s"])
                self.assertLessEqual(timing["stop_decision_s"], timing["stop_started_s"])
                self.assertLessEqual(timing["stop_started_s"], timing["stop_first_attempt_s"])
                self.assertLessEqual(timing["stop_first_attempt_s"], timing["stop_completed_s"])
                self.assertIsNone(veto["settled_yaw"])

    def test_in_motion_side_guard_reaches_first_stop_without_extra_sample_or_wait(self):
        # Exercise the real mission and streaming supervisor, not a second
        # packet veto: the breach is visible only after motion's last write.
        self.rig = SocketRig()
        clear = {**self.status, "scan_count": 41}
        close = {**clear, "scan_count": 42, "sectors": {**clear["sectors"], "left": 0.11}}
        start = time.monotonic()
        elapsed = [0.0]
        sleeps = []
        tripped = [False]
        stop_at = []
        def clock_sleep(s):
            sleeps.append(s)
            elapsed[0] += s
        def sample(*_args, **_kwargs):
            if not tripped[0] and bridge.state["moving"]:
                tripped[0] = True
                return close
            return clear
        original_app_send = bridge.app_send
        def send(action, step=None):
            if action == "stop" and not stop_at:
                self.assertTrue(tripped[0])
                stop_at.append((start + elapsed[0], len(sleeps)))
            return original_app_send(action, step)
        clock = SimpleNamespace(monotonic=lambda: start + elapsed[0], time=lambda: 10_000.0 + elapsed[0],
                                sleep=clock_sleep)
        # Keep fake time advancing through the outer deadline after guard recovery.
        self.mission["duration_s"] = 0.15
        with patch.object(bridge, "time", clock), patch.object(bridge, "snapshot", side_effect=sample), \
                patch.object(bridge, "app_send", side_effect=send):
            bridge._autonomous_mission_worker(self.mission, self.lease, {"save": False})
        hit, = [e for e in self.mission["stop_provenance"]
                if e["reason"] == "forward_footprint_breach"]
        self.assertEqual((hit["scan_id"], hit["sectors"]["left"]), (42, 0.11))
        self.assertIs(hit["bytes_possibly_written"], True)
        self.assertEqual(stop_at, [(hit["timing"]["stop_decision_s"], 0)])
        self.assertEqual(hit["timing"]["stop_first_attempt_s"], stop_at[0][0])

    def test_stale_sensors_after_connect_veto_all_packets(self):
        worker = self.start("connect")
        self.status["scan_age_s"] = 30
        self.finish(worker)
        self.assertEqual(self.first_writes(), [])

    def test_replaced_owner_neither_moves_nor_stops_replacement(self):
        worker = self.start("recv")
        replacement = bridge.MotionLease("new-lease", "offline", time.monotonic() + 60)
        bridge._active_motion_lease = replacement
        self.finish(worker)
        self.assertEqual(self.rig.writes, [])
        self.assertIs(bridge.active_motion_lease(), replacement)
        self.assertFalse(replacement.cancel_event.is_set())
        self.assertEqual(self.mission["cause"], "owner_replaced")
        self.assertFalse(self.mission["stop_confirmed"])
        self.assertIsNone(self.mission["release_id"])

    def test_watchdog_latches_without_waiting_for_blocked_worker_transport(self):
        worker = self.start("recv")
        self.lease.deadline = time.monotonic() - 1
        watchdog = threading.Thread(target=bridge.motion_lease_watchdog, args=(self.lease,), daemon=True)
        self.workers.append(watchdog)
        watchdog.start()
        self.assertTrue(self.lease.cancel_event.wait(1), "watchdog latch blocked behind I/O")
        self.assertTrue(watchdog.is_alive())
        self.finish(worker)
        watchdog.join(4)
        self.assertFalse(watchdog.is_alive())
        self.assertEqual(self.first_writes(), [])

    def test_mission_cancel_latches_and_drains_without_lock_inversion(self):
        worker = self.start("recv")
        results = []
        cancel = threading.Thread(target=lambda: results.append(
            bridge.cancel_autonomous_mission(self.mission["id"], lease_id=self.lease.lease_id)), daemon=True)
        self.workers.append(cancel)
        cancel.start()
        self.assertTrue(self.lease.cancel_event.wait(1))
        self.finish(worker)
        cancel.join(4)
        self.assertFalse(cancel.is_alive())
        self.assertTrue(results[0]["cancelled"])
        self.assertEqual(self.first_writes(), [])

    def test_stop_does_not_wait_for_vendor_greeting(self):
        self.rig = SocketRig("recv")
        self.assertIsNone(bridge.request_stop("no_greeting", n=1))
        self.assertEqual(self.rig.recv_count, 0)
        self.assertEqual(self.rig.writes[-1][1], bridge.pkt(0x12, [0]))

    def test_unowned_pre_stop_handshake_cannot_write_after_stop_and_reset(self):
        bridge._active_motion_lease = None
        bridge._active_mission = None
        self.rig = SocketRig("recv")
        errors = []
        worker = threading.Thread(target=lambda: self._unowned_forward(errors), daemon=True)
        self.workers.append(worker)
        worker.start()
        self.assertTrue(self.rig.entered.wait(1))
        self.assertIsNone(bridge.request_stop("unowned_race", n=1))
        # A later control cycle may reset the generic cancelled flag; the
        # in-flight, pre-stop socket must still be fenced by stop sequence.
        with bridge.state_lock:
            bridge.state["motion_cancelled"] = False
        self.rig.release.set()
        worker.join(3)
        self.assertFalse(worker.is_alive())
        self.assertTrue(errors)
        self.assertEqual([packet for _, packet in self.rig.writes
                          if packet == bridge.pkt(0x11, [0, 100])], [])
        self.assertFalse(bridge.state["moving"])

    @staticmethod
    def _unowned_forward(errors):
        try:
            bridge.app_send("forward", step=10)
        except bridge.MotionCancelled as error:
            errors.append(error)

    def test_stop_preempts_stalled_greeting_before_motion_writes(self):
        """Host stop I/O must not queue behind a stalled motion greeting."""
        worker = self.start("recv")
        completed = threading.Event()
        result = []
        stopper = threading.Thread(target=lambda: (result.append(bridge.request_stop("phase_c_probe", n=1)),
                                                   completed.set()), daemon=True)
        self.workers.append(stopper)
        stopper.start()
        self.assertTrue(self.lease.cancel_event.wait(1), "stop cancellation latch delayed")
        self.assertTrue(completed.wait(.6), "stop packet queued behind greeting")
        self.assertTrue(worker.is_alive(), "movement greeting was not held during stop")
        self.assertIsNone(result[0])
        self.assertEqual(self.first_writes(), [])
        self.assertEqual(bridge.state["last_command"], "app:stop")
        self.assertFalse(bridge.state["moving"])
        self.finish(worker)
        self.assertEqual(bridge.state["last_command"], "app:stop")
        self.assertFalse(bridge.state["moving"])
        stopper.join(4)
        self.assertFalse(stopper.is_alive())

    def test_stop_preempts_stalled_connect_before_motion_writes(self):
        worker = self.start("connect")
        completed = threading.Event()
        stopper = threading.Thread(target=lambda: (bridge.request_stop("phase_c_connect", n=1),
                                                   completed.set()), daemon=True)
        self.workers.append(stopper)
        stopper.start()
        self.assertTrue(self.lease.cancel_event.wait(1))
        self.assertTrue(completed.wait(.6), "stop packet queued behind connect")
        self.assertEqual(self.first_writes(), [])
        self.finish(worker)

    def test_stop_still_waits_for_already_entered_write_known_limit(self):
        worker = self.start("motion", "late_accept", curve=True)
        completed = threading.Event()
        stopper = threading.Thread(target=lambda: (bridge.request_stop("phase_c_inflight", n=1),
                                                   completed.set()), daemon=True)
        self.workers.append(stopper)
        stopper.start()
        self.assertTrue(self.lease.cancel_event.wait(1))
        self.assertFalse(completed.wait(.05), "in-flight wire call was not serialized")
        self.finish(worker)
        self.assertTrue(completed.wait(2))
        self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1]),
                                               bridge.pkt(0x11, [0, 100])])
        self.assertEqual(bridge.state["last_command"], "app:stop")

    def test_inflight_write_is_not_revocable_known_limit(self):
        worker = self.start("motion", "late_accept", curve=True)
        self.lease.cancel_event.set()
        self.finish(worker)
        # Deliberately adversarial transport accepts an already-entered call
        # after cancellation. This is a limitation witness, NOT a safety pass:
        # no host check can retroactively revoke it. Yaw is still suppressed.
        self.assertEqual(self.first_writes(), [bridge.pkt(0x0F, [1]), bridge.pkt(0x11, [0, 100])])
        self.assertFalse(bridge.mission_snapshot()["semantic_execution_enabled"])


if __name__ == "__main__":
    unittest.main()
