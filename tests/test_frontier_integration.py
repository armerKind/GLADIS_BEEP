import importlib.util
import json
import math
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
import threading
import time
import unittest
import urllib.error
import urllib.request
from unittest.mock import MagicMock, call, patch

from beep_bridge.frontier_planner import OccupancyGrid
from beep_agent.map_revision import MapRevisionTracker


BRIDGE_PATH = Path(__file__).resolve().parents[1] / "beep_bridge" / "beep_bridge.py"
SPEC = importlib.util.spec_from_file_location("beep_bridge_frontier_integration", BRIDGE_PATH)
assert SPEC is not None and SPEC.loader is not None
bridge = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(bridge)


class FrontierIntegrationTests(unittest.TestCase):
    def setUp(self):
        bridge._reset_motion_state_for_tests()
        bridge._reset_mission_state_for_tests()

    def tearDown(self):
        bridge._reset_motion_state_for_tests()
        bridge._reset_mission_state_for_tests()

    def test_independent_watchdog_stops_exact_expired_lease(self):
        lease = bridge.MotionLease("watchdog-1", "unit_test", time.monotonic() - 0.01)
        with bridge.motion_owner_lock:
            setattr(bridge, "_active_motion_lease", lease)
        with patch.object(bridge, "stop_burst", return_value=None) as stop:
            bridge.motion_lease_watchdog(lease)

        self.assertTrue(lease.cancel_event.is_set())
        self.assertTrue(bridge.state["motion_cancelled"])
        stop.assert_called_once_with(3)

    def test_watchdog_never_stops_an_ended_lease(self):
        lease = bridge.MotionLease("watchdog-old", "unit_test", time.monotonic() - 0.01)
        lease.ended_event.set()
        with patch.object(bridge, "stop_burst", return_value=None) as stop:
            bridge.motion_lease_watchdog(lease)
        stop.assert_not_called()

    def test_slam_map_http_endpoint_exports_authoritative_grid(self):
        grid = OccupancyGrid(2, 2, 0.05, -0.1, -0.1, [0, 50, -1, 100])
        server = bridge.ThreadingHTTPServer(("127.0.0.1", 0), bridge.Handler)
        server_thread = threading.Thread(target=server.serve_forever, daemon=True)
        server_thread.start()
        try:
            with patch.object(bridge, "slam_grid", grid), patch.dict(
                bridge.state, {"slam": {"map_age_s": 0.2, "map_at": time.time() - 0.2,
                                        "frame_id": "cartographer_map",
                                        "known_cells": 3, "occupied_cells": 2}}
            ):
                with urllib.request.urlopen(f"http://127.0.0.1:{server.server_port}/slam_map", timeout=1.0) as response:
                    payload = json.load(response)
            self.assertTrue(payload["ok"])
            self.assertEqual(payload["frame_id"], "cartographer_map")
            self.assertEqual((payload["width"], payload["height"]), (2, 2))
            self.assertEqual(payload["data"], [0, 50, -1, 100])
            self.assertGreaterEqual(payload["map_age_s"], 0.19)
            self.assertLess(payload["map_age_s"], 1.0)
        finally:
            server.shutdown()
            server.server_close()
            server_thread.join(1.0)

    def test_submap_callback_and_map_publish_live_provenance(self):
        def item(x, version=0):
            return SimpleNamespace(trajectory_id=0, submap_index=0, submap_version=version,
                pose=SimpleNamespace(position=SimpleNamespace(x=x, y=0),
                    orientation=SimpleNamespace(x=0, y=0, z=0, w=1)))
        origin = SimpleNamespace(position=SimpleNamespace(x=0, y=0),
            orientation=SimpleNamespace(x=0, y=0, z=0, w=1))
        grid = SimpleNamespace(info=SimpleNamespace(width=2, height=2, resolution=0.1,
            origin=origin), header=SimpleNamespace(frame_id="map"), data=[0, 0, -1, 100])
        with patch.object(bridge, "map_revisions", MapRevisionTracker()), \
             patch.object(bridge, "_map_epoch", 0), \
             patch.object(bridge, "_trajectory_ids", frozenset()), \
             patch.object(bridge, "_map_snapshot_sequence", 0):
            self.assertFalse(bridge.submap_callback(SimpleNamespace(submap=[])))
            self.assertIn("empty submap list", bridge.snapshot()["slam"]["submap_error"])
            self.assertTrue(bridge.submap_callback(SimpleNamespace(submap=[item(0)])))
            self.assertIsNone(bridge.snapshot()["slam"].get("submap_error"))
            self.assertTrue(bridge.occupancy_callback(grid))
            first = bridge.slam_map_snapshot()
            self.assertEqual(first["boot_id"], bridge.BOOT_ID)
            self.assertEqual((first["map_epoch"], first["map_revision"],
                              first["map_revision_status"], first["map_snapshot_id"]),
                             (0, 0, "verified", "grid-1"))
            self.assertTrue(bridge.submap_callback(SimpleNamespace(submap=[item(0, 1)])))
            self.assertEqual(bridge.snapshot()["slam"]["map_revision"], 0)
            self.assertTrue(bridge.submap_callback(SimpleNamespace(submap=[item(.1, 2)])))
            self.assertTrue(bridge.occupancy_callback(grid))
            status = bridge.snapshot()
            self.assertEqual(status["boot_id"], bridge.BOOT_ID)
            self.assertEqual((status["slam"]["map_revision"],
                              status["slam"]["map_snapshot_id"]), (1, "grid-2"))
            self.assertEqual(bridge.slam_map_snapshot()["map_snapshot_id"], "grid-2")

    def test_missing_submap_message_keeps_scan_map_and_tf_subscriptions(self):
        subscriptions = []
        def module(name, **items):
            result = ModuleType(name)
            result.__dict__.update(items)
            return result
        class Node:
            def __init__(self, *_): pass
            def create_subscription(self, _type, name, _callback, _qos):
                subscriptions.append(name)
                return object()
            def create_timer(self, *_): pass
            def destroy_node(self): pass
        class Buffer: pass
        class TransformListener:
            def __init__(self, buffer, node):
                subscriptions.append("tf")
        fake = {
            "rclpy": module("rclpy", init=lambda **kw: None,
                            spin=lambda node: None, shutdown=lambda: None),
            "rclpy.node": module("rclpy.node", Node=Node),
            "rclpy.time": module("rclpy.time", Time=object),
            "sensor_msgs": module("sensor_msgs"),
            "sensor_msgs.msg": module("sensor_msgs.msg", LaserScan=object),
            "nav_msgs": module("nav_msgs"),
            "nav_msgs.msg": module("nav_msgs.msg", OccupancyGrid=object),
            "tf2_ros": module("tf2_ros", Buffer=Buffer, TransformListener=TransformListener),
            "cartographer_ros_msgs": None,
            "cartographer_ros_msgs.msg": None,
        }
        with patch.dict(sys.modules, fake), patch.dict(bridge.state, {"slam": {}}):
            bridge.ros_thread()
            self.assertIn("cartographer_ros_msgs", bridge.state["slam"]["submap_error"])
        self.assertEqual(subscriptions, ["/scan", "/map", "tf"])

    def test_mission_bias_http_fences_owner_ttl_and_never_dispatches_motor(self):
        lease = bridge.begin_motion("autonomous_mission", max_duration=15)
        mission = {"id": "mission-test", "lease_id": lease.lease_id, "lease": lease,
                   "state": "running", "mode": "local", "duration_s": 15,
                   "started_at": time.time()}
        with bridge.mission_lock:
            setattr(bridge, "_active_mission", mission)
        server = bridge.ThreadingHTTPServer(("127.0.0.1", 0), bridge.Handler)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        def send(**changes):
            payload = dict(boot_id=bridge.BOOT_ID, mission_id=mission["id"],
                           lease_id=lease.lease_id, ttl_s=0.05, preferred_direction="left")
            payload.update(changes)
            request = urllib.request.Request(
                f"http://127.0.0.1:{server.server_port}/mission/bias",
                data=json.dumps(payload).encode(), headers={"Content-Type": "application/json"})
            try:
                with urllib.request.urlopen(request, timeout=2) as response:
                    return response.status, json.load(response)
            except urllib.error.HTTPError as error:
                with error:
                    return error.code, json.load(error)
        try:
            with patch.object(bridge, "motor_send") as motor, patch.object(bridge, "stop_burst") as stop:
                self.assertEqual(send(lease_id="obsolete")[0], 409)
                self.assertEqual(send(boot_id="obsolete")[0], 409)
                self.assertEqual(send(ttl_s=8.01)[0], 400)
                self.assertEqual(send(ttl_s=float("nan"))[0], 400)
                self.assertEqual(send(preferred_bearing_rad=float("inf"))[0], 400)
                self.assertEqual(send(preferred_direction="back")[0], 400)
                status, result = send()
                self.assertEqual(status, 202)
                self.assertFalse(result["motor_authority"])
                self.assertFalse(result["semantic_execution_enabled"])
                self.assertEqual(bridge.active_mission_bias()["preferred_direction"], "left")
                self.assertEqual(send(preferred_direction=None, preferred_bearing_rad=None)[0], 202)
                self.assertIsNone(bridge.active_mission_bias())
                self.assertEqual(send()[0], 202)
                time.sleep(.07)
                self.assertIsNone(bridge.active_mission_bias())
                lease.cancel_event.set()
                self.assertEqual(send()[0], 409)
                motor.assert_not_called()
                stop.assert_not_called()
        finally:
            server.shutdown()
            server.server_close()
            worker.join(1)
            bridge.end_motion(lease)

    def test_bias_steering_requires_six_sector_sweep_and_forward_envelope(self):
        sectors = {key: 1.0 for key in
                   ("front", "front_left", "front_right", "left", "right", "rear")}
        bias = {"preferred_direction": "left", "preferred_bearing_rad": None}
        self.assertEqual(bridge.choose_fluent_steering(sectors, bias=bias), "curveleft")
        self.assertEqual(bridge.choose_fluent_steering(sectors, bias={
            "preferred_direction": "left", "preferred_bearing_rad": -math.pi / 2}, yaw=0), "curveright")
        for sector in sectors:
            unsafe = dict(sectors, **{sector: bridge.TURN_SWEEP_M - .01})
            self.assertNotEqual(bridge.choose_fluent_steering(unsafe, bias=bias), "curveleft")
        self.assertEqual(bridge.choose_fluent_steering({"front": 1.0}, bias=bias), "forward")

    def test_app_step_is_sdk_velocity_not_joystick_percentage(self):
        # Installed app server: int(percent / 100 * 0.2 * width[50]).
        # The prior encoding of step=10 as ten percent produced speed 1.
        self.assertEqual(bridge.app_joystick_percent(10), 100)
        self.assertEqual(bridge.app_joystick_percent(5), 50)
        self.assertEqual(bridge.app_joystick_percent(12), 100)
        self.assertEqual(int(bridge.app_joystick_percent(10) / 100 * 0.2 * 50), 10)
        self.assertEqual(int(10 / 100 * 0.2 * 50), 1)

    def test_repeated_camera_http_reads_never_touch_app_port_or_last_command(self):
        jpeg = b"\xff\xd8moving-frame\xff\xd9"
        class Response:
            def __enter__(self): return self
            def __exit__(self, *_): return False
            def read(self, _size): return jpeg
        server = bridge.ThreadingHTTPServer(("127.0.0.1", 0), bridge.Handler)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        client_open = urllib.request.urlopen
        real_connect = bridge.socket.create_connection
        app_connections = []
        def connect(address, *args, **kwargs):
            if address[1] == bridge.APP_PORT:
                app_connections.append(address)
                raise AssertionError("camera read opened motor port")
            return real_connect(address, *args, **kwargs)
        previous_command = bridge.state["last_command"]
        try:
            with patch.object(bridge, "_camera_mode_ready", True), \
                 patch.object(bridge.socket, "create_connection", side_effect=connect), \
                 patch.object(bridge.urllib.request, "urlopen", return_value=Response()) as stream:
                for moving in (False, True):
                    with patch.object(bridge, "active_motion_lease", return_value=object() if moving else None):
                        for _ in range(3):
                            with client_open(f"http://127.0.0.1:{server.server_port}/frame.jpg", timeout=2) as response:
                                self.assertEqual(response.read(), jpeg)
                self.assertEqual(stream.call_count, 6)
                self.assertEqual(app_connections, [])
                self.assertEqual(bridge.state["last_command"], previous_command)
        finally:
            server.shutdown()
            server.server_close()
            worker.join(1)

    def test_camera_mode_setup_once_and_failure_retry_never_sends_stop(self):
        sock = MagicMock()
        connection = MagicMock()
        connection.__enter__.return_value = sock
        with patch.object(bridge, "_camera_mode_ready", False), \
             patch.object(bridge.socket, "create_connection", return_value=connection) as control:
            self.assertTrue(bridge.setup_camera_mode())
            self.assertTrue(bridge.setup_camera_mode())
            self.assertEqual(control.call_count, 1)
            self.assertEqual([x.args[0] for x in sock.sendall.call_args_list],
                             [bridge.pkt(0x0F, [1])])

    def test_failed_stream_reprepares_mode_once_without_motor_stop(self):
        jpeg = b"\xff\xd8recovered\xff\xd9"
        class Response:
            def __enter__(self): return self
            def __exit__(self, *_): return False
            def read(self, _size): return jpeg
        sock = MagicMock()
        connection = MagicMock()
        connection.__enter__.return_value = sock
        with patch.object(bridge, "_camera_mode_ready", True), \
             patch.object(bridge.socket, "create_connection", return_value=connection) as control, \
             patch.object(bridge.urllib.request, "urlopen",
                          side_effect=[TimeoutError("camera stalled"), Response()]) as stream:
            self.assertEqual(bridge.capture_frame(timeout=1), jpeg)
            self.assertEqual(control.call_count, 1)
            self.assertEqual(stream.call_count, 2)
            self.assertEqual([x.args[0] for x in sock.sendall.call_args_list],
                             [bridge.pkt(0x0F, [1])])

    def test_app_backward_uses_normal_gait_negative_analog_packet(self):
        sock = MagicMock()
        sock.recv.side_effect = TimeoutError()
        connection = MagicMock()
        connection.__enter__.return_value = sock
        with patch.object(bridge.socket, "create_connection", return_value=connection):
            bridge.app_send("backward")
        sent = [entry.args[0] for entry in sock.sendall.call_args_list]
        self.assertEqual(sent, [
            bridge.pkt(0x0F, [0x01]),
            bridge.pkt(0x11, [0x00, 0x9C]),
        ])

    def test_app_translation_respects_requested_joystick_amplitude(self):
        sock = MagicMock()
        sock.recv.side_effect = TimeoutError()
        connection = MagicMock()
        connection.__enter__.return_value = sock
        with patch.object(bridge.socket, "create_connection", return_value=connection):
            bridge.app_send("forward", step=10)
        sent = [entry.args[0] for entry in sock.sendall.call_args_list]
        self.assertEqual(sent[-1], bridge.pkt(0x11, [0x00, 0x64]))

    def test_app_reverse_arc_combines_negative_x_and_yaw(self):
        sock = MagicMock()
        sock.recv.side_effect = TimeoutError()
        connection = MagicMock()
        connection.__enter__.return_value = sock
        with patch.object(bridge.socket, "create_connection", return_value=connection):
            bridge.app_send("arcbackright")
        sent = [entry.args[0] for entry in sock.sendall.call_args_list]
        self.assertEqual(sent, [
            bridge.pkt(0x0F, [0x01]),
            bridge.pkt(0x11, [0x00, 0x9C]),
            bridge.pkt(0x12, [0x06]),
        ])

    def test_app_stop_neutralizes_both_axes_before_button_stop(self):
        sock = MagicMock()
        sock.recv.side_effect = TimeoutError()
        connection = MagicMock()
        connection.__enter__.return_value = sock
        with patch.object(bridge.socket, "create_connection", return_value=connection):
            bridge.app_send("stop")
        sent = [entry.args[0] for entry in sock.sendall.call_args_list]
        self.assertEqual(sent, [
            bridge.pkt(0x0F, [0x01]),
            bridge.pkt(0x11, [0x00, 0x00]),
            bridge.pkt(0x12, [0x00]),
        ])

    def test_app_reverse_does_not_change_gait_profile(self):
        with patch.object(bridge, "MOTOR_BACKEND", "app"), \
             patch.object(bridge, "app_send") as app:
            bridge.motor_send("backward", step=10)
        app.assert_called_once_with("backward", step=10)

    def test_reverse_arc_rejects_turn_sweep_breach_before_motor_command(self):
        status = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "sectors": {"front": 0.27, "front_left": 0.8, "front_right": 0.8,
                        "left": 0.8, "right": 0.8, "rear": 0.8},
            "pose": {},
        }
        with patch.object(bridge, "snapshot", return_value=status), \
             patch.object(bridge, "motor_send") as motor:
            result = bridge.run_supervised_calibration("arcbackleft", 1.2)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "reverse_arc_envelope_blocked")
        motor.assert_not_called()

    def test_perception_and_transport_failures_do_not_cancel_motion(self):
        self.assertFalse(bridge.handler_failure_requires_stop("/frame.jpg", TimeoutError("camera timeout")))
        self.assertFalse(bridge.handler_failure_requires_stop("/camera.jpg", RuntimeError("bad frame")))
        self.assertFalse(bridge.handler_failure_requires_stop("/status", BrokenPipeError("client left")))
        self.assertFalse(bridge.handler_failure_requires_stop("/mission/bias", ValueError("bad advisory")))
        self.assertFalse(bridge.handler_failure_requires_stop("/mission", ConnectionResetError("client left")))
        self.assertTrue(bridge.handler_failure_requires_stop("/move", RuntimeError("motor handler failed")))
        self.assertTrue(bridge.handler_failure_requires_stop("/coverage_explore", TimeoutError("controller failed")))

    def test_async_mission_returns_while_worker_moves_and_can_be_cancelled(self):
        entered = threading.Event()
        release = threading.Event()

        def fake_walk(**_kwargs):
            entered.set()
            release.wait(2.0)
            cancelled = bridge.motion_is_cancelled()
            return {"ok": not cancelled, "reason": "motion_cancelled" if cancelled else "max_duration", "elapsed_s": 0.1}

        with patch.object(bridge, "snapshot", return_value={
                 "scan_seen": True, "scan_age_s": 0.01, "slam": {"usable": True},
                 "sectors": {"front": 1.2, "front_left": 0.8, "front_right": 0.8,
                             "left": 0.8, "right": 0.8, "rear": 0.8}}), \
             patch.object(bridge, "scan_ok", return_value=True), \
             patch.object(bridge, "slam_ok", return_value=True), \
             patch.dict(bridge.state, {"moving": False}), \
             patch.object(bridge, "lidar_walk", side_effect=fake_walk), \
             patch.object(bridge, "stop_burst", return_value=None):
            accepted = bridge.start_autonomous_mission("coverage", 90, save=False)
            self.assertTrue(accepted["accepted"])
            self.assertTrue(entered.wait(0.5))
            running = bridge.mission_snapshot()
            self.assertEqual(running["state"], "running")
            self.assertEqual(running["duration_s"], 90.0)
            self.assertIsNotNone(bridge.active_motion_lease())
            with bridge.mission_lock:
                thread = bridge._active_mission["thread"]

            stale = bridge.cancel_autonomous_mission("mission-stale")
            self.assertFalse(stale["cancelled"])
            self.assertEqual(stale["reason"], "mission_id_mismatch")
            self.assertFalse(bridge.active_motion_lease().cancel_event.is_set())
            cancelled = bridge.cancel_autonomous_mission(running["id"])
            self.assertTrue(cancelled["cancelled"])
            release.set()
            thread.join(1.0)

        self.assertFalse(thread.is_alive())
        self.assertEqual(bridge.mission_snapshot()["state"], "cancelled")
        self.assertIsNone(bridge.active_motion_lease())

    def test_five_minute_worker_preserves_duration_but_rejects_a_bare_max_duration_label(self):
        observed = []
        with patch.object(bridge, 'snapshot', return_value={
                'scan_seen': True, 'scan_age_s': .01,
                'slam': {'usable': True},
                'sectors': dict.fromkeys(('front', 'front_left', 'front_right',
                                          'left', 'right', 'rear'), 1.2)}), \
                patch.object(bridge, 'scan_ok', return_value=True), \
                patch.object(bridge, 'slam_ok', return_value=True), \
                patch.dict(bridge.state, {'moving': False}), \
                patch.object(bridge, 'lidar_walk', side_effect=lambda **kw: (
                    observed.append(kw) or {'ok': True, 'reason': 'max_duration'})), \
                patch.object(bridge, 'stop_burst', return_value=None):
            accepted = bridge.start_autonomous_mission('coverage', 300, min_duration=300, save=False)
            self.assertTrue(accepted['accepted'])
            with bridge.mission_lock:
                mission = bridge._active_mission or bridge._latest_mission
                thread = mission['thread']
            thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(bridge.mission_snapshot()['state'], 'failed')
        self.assertEqual(bridge.mission_snapshot()['cause'], 'deadline_unverified')
        self.assertFalse(bridge.mission_snapshot()['deadline_reached'])
        self.assertEqual(bridge.mission_snapshot()['duration_s'], 300.0)
        self.assertEqual(observed[0]['max_duration'], 300.0)
        self.assertEqual(observed[0]['min_duration'], 300.0)
        self.assertTrue(observed[0]['coverage_goal'])
        self.assertIsNone(bridge.active_motion_lease())

    def test_frontier_mission_runs_planner_under_its_own_fenced_lease(self):
        entered = threading.Event()
        release = threading.Event()
        observed = []
        def fake_frontier(**kwargs):
            entered.set()
            release.wait(2)
            observed.append((kwargs, bridge.active_mission_bias()))
            return {"ok": True, "reason": "coverage_complete_or_no_reachable_frontiers", "cause": "coverage_complete"}
        with patch.object(bridge, "snapshot", return_value={
                 "scan_seen": True, "scan_age_s": 0.01, "slam": {"usable": True},
                 "sectors": dict.fromkeys(("front", "front_left", "front_right",
                                           "left", "right", "rear"), 1.2)}), \
             patch.object(bridge, "scan_ok", return_value=True), \
             patch.object(bridge, "slam_ok", return_value=True), \
             patch.dict(bridge.state, {"moving": False}), \
             patch.object(bridge, "frontier_explore", side_effect=fake_frontier), \
             patch.object(bridge, "stop_burst", return_value=None):
            accepted = bridge.start_autonomous_mission("frontier", 20, chaos=.3)
            self.assertTrue(accepted["accepted"])
            self.assertTrue(entered.wait(.5))
            mission = bridge.mission_snapshot()
            self.assertTrue(bridge.set_mission_bias({
                "boot_id": bridge.BOOT_ID, "mission_id": mission["id"],
                "lease_id": mission["lease_id"], "ttl_s": 5,
                "preferred_bearing_rad": 1.2})["accepted"])
            with bridge.mission_lock:
                worker = bridge._active_mission["thread"]
            release.set()
            worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertEqual(observed[0][0]["chaos"], .3)
        self.assertEqual(observed[0][1]["preferred_bearing_rad"], 1.2)
        self.assertEqual(bridge.mission_snapshot()["state"], "completed")
        self.assertIsNone(bridge.active_mission_bias())

    def test_friday_demo_endpoint_remains_available(self):
        self.assertIn('p.path in ("/lidar_walk", "/demo_walk")', BRIDGE_PATH.read_text())

    def test_http_mission_control_remains_responsive_while_worker_runs(self):
        entered = threading.Event()
        release = threading.Event()

        def fake_walk(**_kwargs):
            entered.set()
            release.wait(2.0)
            cancelled = bridge.motion_is_cancelled()
            return {"ok": not cancelled, "reason": "motion_cancelled" if cancelled else "max_duration", "elapsed_s": 0.1}

        server = bridge.ThreadingHTTPServer(("127.0.0.1", 0), bridge.Handler)
        server_thread = threading.Thread(target=server.serve_forever, daemon=True)
        server_thread.start()
        base = f"http://127.0.0.1:{server.server_address[1]}"

        def request(path, body=None):
            data = None if body is None else json.dumps(body).encode()
            req = urllib.request.Request(base + path, data=data, headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=1.0) as response:
                return response.status, json.load(response)

        try:
            with patch.object(bridge, "snapshot", return_value={
                 "scan_seen": True, "scan_age_s": 0.01, "slam": {"usable": True},
                 "sectors": {"front": 1.2, "front_left": 0.8, "front_right": 0.8,
                             "left": 0.8, "right": 0.8, "rear": 0.8}}), \
                 patch.object(bridge, "scan_ok", return_value=True), \
                 patch.object(bridge, "slam_ok", return_value=True), \
                 patch.object(bridge, "lidar_walk", side_effect=fake_walk), \
                 patch.object(bridge, "stop_burst", return_value=None):
                started_at = time.monotonic()
                code, accepted = request("/mission/start", {"mode": "coverage", "duration_s": 90})
                self.assertLess(time.monotonic() - started_at, 0.5)
                self.assertEqual(code, 202)
                self.assertTrue(accepted["accepted"])
                self.assertTrue(entered.wait(0.5))

                code, status = request("/mission")
                self.assertEqual(code, 200)
                self.assertEqual(status["mission"]["state"], "running")
                code, advisory = request("/mission/bias", {
                    "boot_id": bridge.BOOT_ID, "mission_id": status["mission"]["id"],
                    "lease_id": status["mission"]["lease_id"],
                    "ttl_s": 8.0, "preferred_direction": "right"})
                self.assertEqual(code, 202)
                self.assertFalse(advisory["motor_authority"])
                self.assertEqual(bridge.active_mission_bias()["preferred_direction"], "right")
                code, cancelled = request("/mission/cancel", {"mission_id": status["mission"]["id"]})
                self.assertEqual(code, 200)
                self.assertTrue(cancelled["cancelled"])
                self.assertIsNone(bridge.active_mission_bias())
                release.set()
                with bridge.mission_lock:
                    worker = bridge._active_mission["thread"]
                worker.join(1.0)
                self.assertFalse(worker.is_alive())
        finally:
            release.set()
            server.shutdown()
            server.server_close()
            server_thread.join(1.0)

    def test_request_stop_cancels_owned_lease_before_motor_stop(self):
        observations = []
        lease = bridge.begin_motion("unit_test")

        def fake_stop(n=3):
            observations.append((lease.cancel_event.is_set(), n))
            return None

        with patch.object(bridge, "stop_burst", side_effect=fake_stop):
            error = bridge.request_stop("unit_test")

        self.assertIsNone(error)
        self.assertTrue(lease.cancel_event.is_set())
        self.assertTrue(bridge.state["motion_cancelled"])
        self.assertEqual(observations, [(True, 3)])

    def test_cancelled_lease_cannot_be_revived_by_new_lease(self):
        first = bridge.begin_motion("first")
        with patch.object(bridge, "stop_burst", return_value=None):
            bridge.request_stop("unit_test")
        bridge.end_motion(first)

        second = bridge.begin_motion("second")

        self.assertTrue(first.cancel_event.is_set())
        self.assertFalse(second.cancel_event.is_set())
        self.assertFalse(bridge.motion_is_cancelled())

    def test_overlapping_motion_is_rejected_instead_of_queued(self):
        first = bridge.begin_motion("first")

        with self.assertRaises(bridge.MotionBusy):
            bridge.begin_motion("second")

        self.assertIs(bridge.active_motion_lease(), first)

    def test_fresh_pose_without_fresh_map_is_not_usable_slam(self):
        original = dict(bridge.state["slam"])
        try:
            now = bridge.time.time()
            bridge.state["slam"] = {
                "pose_at": now,
                "pose_valid": True,
                "map_at": None,
                "map_width": None,
                "map_height": None,
                "resolution_m": None,
            }
            missing_map = bridge.snapshot()["slam"]
            self.assertTrue(missing_map["active"])
            self.assertFalse(missing_map["usable"])
            self.assertEqual(missing_map["usable_reason"], "map_missing_stale_or_empty")

            bridge.state["slam"].update({"map_at": now, "map_width": 20, "map_height": 20, "resolution_m": 0.05})
            self.assertTrue(bridge.snapshot()["slam"]["usable"])
        finally:
            bridge.state["slam"] = original

    def test_lidar_forward_supervisor_honors_persistent_cancellation(self):
        clear = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "sectors": {"front": 1.2, "front_left": 0.8, "front_right": 0.8},
        }
        lease = bridge.begin_motion("unit_test")
        lease.cancel_event.set()
        with patch.object(bridge, "snapshot", return_value=clear):
            result = bridge.supervise_lidar_forward(1.0)

        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "motion_cancelled")

    def test_manual_non_stop_move_rejects_zero_duration(self):
        with self.assertRaisesRegex(ValueError, "positive bounded duration"):
            bridge.run_action("forward", 0.0)

    def test_run_action_stop_latches_cancellation(self):
        lease = bridge.begin_motion("unit_test")
        with patch.object(bridge, "stop_burst", return_value=None) as stop:
            result = bridge.run_action("stop", 0.2)

        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "motion_cancelled")
        self.assertTrue(lease.cancel_event.is_set())
        stop.assert_called_once_with(3)

    def test_coverage_plateau_requires_full_window_and_low_map_growth(self):
        self.assertFalse(bridge.coverage_has_plateaued([(0, 100), (20, 110)], 20, 45, 150))
        self.assertTrue(bridge.coverage_has_plateaued([(1, 1000), (23, 1040), (46, 1070)], 46, 45, 150))
        self.assertFalse(bridge.coverage_has_plateaued([(1, 1000), (23, 1120), (46, 1300)], 46, 45, 150))

    def test_sdk_curve_combines_forward_and_yaw_then_straightens_without_stop(self):
        dog = MagicMock()
        original = dict(bridge.state)
        try:
            with patch.object(bridge, "sdk_init", return_value=dog), \
                 patch.object(bridge, "sdk_profile_key", None):
                bridge.sdk_curve("right", forward_step=20, yaw_step=30)
                bridge.sdk_straighten()
            dog.gait_type.assert_not_called()
            dog.pace.assert_called_once_with(bridge.SDK_PACE)
            dog.translation.assert_called_once_with("z", 108)
            dog.attitude.assert_called_once_with("y", 0)
            dog.imu.assert_called_once_with(0)
            dog.move_x.assert_called_once_with(20)
            self.assertEqual(dog.turn.call_args_list, [call(-30), call(0)])
            self.assertTrue(bridge.state["moving"])
            self.assertEqual(bridge.state["last_command"], "sdk:forward")
        finally:
            bridge.state.clear()
            bridge.state.update(original)

    def test_sit_is_named_social_camera_action(self):
        trick = bridge.resolve_trick(name="social_sit")
        self.assertEqual(trick["name"], "sit")
        self.assertEqual(trick["id"], 12)
        self.assertTrue(trick["safe_for_fair"])

    def test_fall_signature_is_exposed_in_status(self):
        original = dict(bridge.state)
        try:
            bridge.state["sectors"] = {"front": 0.05, "front_left": None, "front_right": 0.37,
                                       "left": None, "right": 0.34, "rear": 0.06}
            self.assertTrue(bridge.snapshot()["fall_suspected"])
        finally:
            bridge.state.clear()
            bridge.state.update(original)

    def test_lidar_forward_supervisor_stops_on_fresh_close_obstacle(self):
        close = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "sectors": {"front": 0.30, "front_left": 0.8, "front_right": 0.8,
                        "left": 0.8, "right": 0.8, "rear": 0.8},
        }
        with patch.object(bridge, "snapshot", return_value=close):
            result = bridge.supervise_lidar_forward(1.0)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "obstacle_during_lidar_walk")

    def test_pose_guard_rejects_stationary_drift_but_keeps_raw_diagnosable(self):
        accepted, anchor, valid, reason = bridge.guard_slam_pose(None, None, (0.0, 0.0, 0.0), False)
        self.assertTrue(valid)
        accepted, anchor, valid, reason = bridge.guard_slam_pose(accepted, anchor, (0.03, -0.02, 0.03), False)
        self.assertTrue(valid)
        guarded, anchor, valid, reason = bridge.guard_slam_pose(accepted, anchor, (1.4, -0.8, 0.5), False)
        self.assertFalse(valid)
        self.assertEqual(reason, "stationary_drift")
        self.assertEqual(guarded, accepted)

    def test_pose_guard_accepts_plausible_motion_and_rejects_teleport(self):
        accepted = (0.0, 0.0, 0.0)
        moved, anchor, valid, reason = bridge.guard_slam_pose(accepted, accepted, (0.12, 0.02, 0.20), True)
        self.assertTrue(valid)
        self.assertEqual(reason, "moving_update")
        guarded, anchor, valid, reason = bridge.guard_slam_pose(moved, anchor, (2.0, 0.0, 2.0), True)
        self.assertFalse(valid)
        self.assertEqual(reason, "impossible_moving_jump")
        self.assertEqual(guarded, moved)

    def test_successful_sdk_stop_does_not_touch_app_backend(self):
        with patch.object(bridge, "MOTOR_BACKEND", "sdk"), \
             patch.object(bridge, "sdk_send") as sdk_send, \
             patch.object(bridge, "app_send") as app_send, \
             patch.object(bridge.time, "sleep"):
            error = bridge.stop_burst(3)

        self.assertIsNone(error)
        self.assertEqual(sdk_send.call_count, 3)
        app_send.assert_not_called()
        self.assertFalse(bridge.snapshot()["moving"])

    def test_sdk_stop_failure_uses_app_emergency_fallback(self):
        with patch.object(bridge, "MOTOR_BACKEND", "sdk"), \
             patch.object(bridge, "sdk_send", side_effect=RuntimeError("sdk unavailable")), \
             patch.object(bridge, "app_send") as app_send, \
             patch.object(bridge.time, "sleep"):
            error = bridge.stop_burst(2)

        self.assertIsNone(error)
        self.assertEqual(app_send.call_count, 2)

    def test_stop_failure_on_both_backends_remains_a_motor_error(self):
        with patch.object(bridge, "MOTOR_BACKEND", "sdk"), \
             patch.object(bridge, "sdk_send", side_effect=RuntimeError("sdk unavailable")), \
             patch.object(bridge, "app_send", side_effect=TimeoutError("app unavailable")), \
             patch.object(bridge.time, "sleep"):
            error = bridge.stop_burst(2)

        self.assertIn("app unavailable", error)

    def test_consecutive_forward_windows_start_gait_only_once(self):
        commands = []
        with patch.object(bridge, "motor_send", side_effect=lambda action, step=None: commands.append((action, step))):
            action, first_started = bridge.start_or_continue_fluent_forward(None, 20)
            action, second_started = bridge.start_or_continue_fluent_forward(action, 20)

        self.assertTrue(first_started)
        self.assertFalse(second_started)
        self.assertEqual(action, "forward")
        self.assertEqual(commands, [("forward", 20)])

    def test_fluent_steering_prefers_more_open_side(self):
        base = {"front": 1.0, "front_left": 0.9, "front_right": 0.55,
                "left": 0.8, "right": 0.50, "rear": 0.8}
        self.assertEqual(bridge.choose_fluent_steering(base), "curveleft")
        mirrored = dict(base, front_left=0.55, front_right=0.9, left=0.50, right=0.8)
        self.assertEqual(bridge.choose_fluent_steering(mirrored), "curveright")
        open_corridor = dict(base, front=1.8, front_left=1.0, front_right=0.95, left=0.9, right=0.9)
        self.assertEqual(bridge.choose_fluent_steering(open_corridor), "forward")
        ordinary_asymmetry = dict(base, front=1.0, front_left=0.80, front_right=0.60,
                                  left=0.80, right=0.60)
        self.assertEqual(bridge.choose_fluent_steering(ordinary_asymmetry), "forward")
        # A rear sector below the active sweep floor blocks a curve even when
        # a forward corridor and frontal opening are available.
        clear_forward_narrow_rear = dict(base, front=2.47, front_left=0.63,
                                         front_right=0.97, left=0.49,
                                         right=1.02, rear=0.444)
        self.assertEqual(bridge.choose_fluent_steering(clear_forward_narrow_rear), "forward")
        near_front_narrow_rear = dict(base, rear=bridge.TURN_SWEEP_M - 0.01)
        self.assertEqual(bridge.choose_fluent_steering(near_front_narrow_rear), "forward")
        tight_curve = dict(base, front=0.70, front_left=0.70, front_right=1.2, left=0.65, right=0.8)
        self.assertEqual(bridge.choose_fluent_steering(tight_curve, current_action="curveleft"), "forward")

    def test_fluent_motion_changes_yaw_without_stop(self):
        with patch.object(bridge, "MOTOR_BACKEND", "sdk"), \
             patch.object(bridge, "motor_send") as motor, \
             patch.object(bridge, "sdk_curve") as curve, \
             patch.object(bridge, "sdk_straighten") as straighten:
            action, changed = bridge.start_or_update_fluent_motion(None, "forward", step=20)
            self.assertTrue(changed)
            action, changed = bridge.start_or_update_fluent_motion(action, "curveleft", step=20, yaw_step=18)
            self.assertTrue(changed)
            action, changed = bridge.start_or_update_fluent_motion(action, "forward", step=20)
            self.assertTrue(changed)
        motor.assert_called_once_with("forward", step=20)
        curve.assert_called_once_with("left", forward_step=20, yaw_step=18)
        straighten.assert_called_once_with()

    def test_app_curve_to_forward_releases_app_yaw_and_never_calls_sdk(self):
        with patch.object(bridge, "MOTOR_BACKEND", "app"), \
             patch.object(bridge, "app_straighten") as app_straighten, \
             patch.object(bridge, "sdk_straighten") as sdk_straighten:
            action, changed = bridge.start_or_update_fluent_motion("curveleft", "forward", step=10)
        self.assertTrue(changed)
        self.assertEqual(action, "forward")
        app_straighten.assert_called_once_with(forward_step=10)
        sdk_straighten.assert_not_called()

    def test_app_stop_preempts_stalled_straighten_and_is_final(self):
        commands = []
        release_started = threading.Event()
        allow_restart = threading.Event()

        def app_send(action, step=None):
            commands.append((action, step))
            if action == "stop" and not release_started.is_set():
                release_started.set()
                allow_restart.wait(1.0)

        lease = bridge.begin_motion("app_straighten_race")
        try:
            with patch.object(bridge, "MOTOR_BACKEND", "app"), \
                 patch.object(bridge, "app_send", side_effect=app_send):
                transition = threading.Thread(target=bridge.app_straighten, kwargs={"forward_step": 10})
                transition.start()
                self.assertTrue(release_started.wait(1.0))
                stopper = threading.Thread(target=bridge.request_stop, args=("race_test",))
                stopper.start()
                self.assertTrue(lease.cancel_event.wait(1.0))
                stopper.join(0.6)
                self.assertFalse(stopper.is_alive(), "stop waited behind motion transition")
                allow_restart.set()
                transition.join(1.0)
                stopper.join(2.0)
            self.assertFalse(transition.is_alive())
            self.assertFalse(stopper.is_alive())
            self.assertEqual(commands[0], ("stop", None))
            self.assertEqual(commands[-1], ("stop", None))
            self.assertNotIn(("forward", 10), commands)
        finally:
            allow_restart.set()
            bridge.end_motion(lease)

    def test_app_stop_uses_active_backend_without_sdk_when_release_succeeds(self):
        with patch.object(bridge, "MOTOR_BACKEND", "app"), \
             patch.object(bridge, "app_send") as app_send, \
             patch.object(bridge, "sdk_send") as sdk_send, \
             patch.object(bridge.time, "sleep"):
            error = bridge.stop_burst(3)
        self.assertIsNone(error)
        self.assertEqual(app_send.call_count, 3)
        sdk_send.assert_not_called()

    def test_app_stop_falls_back_to_sdk_only_after_app_release_fails(self):
        with patch.object(bridge, "MOTOR_BACKEND", "app"), \
             patch.object(bridge, "app_send", side_effect=TimeoutError("app unavailable")) as app_send, \
             patch.object(bridge, "sdk_send") as sdk_send, \
             patch.object(bridge.time, "sleep"):
            error = bridge.stop_burst(2)
        self.assertIsNone(error)
        self.assertEqual(app_send.call_count, 2)
        self.assertEqual(sdk_send.call_count, 2)

    def test_frontier_failed_turn_stops_blacklists_route_and_replans(self):
        grid = OccupancyGrid(15, 15, 0.10, 0.0, 0.0, [0] * 225)
        status = {"scan_seen": True, "scan_age_s": .01, "moving": False,
                  "fall_suspected": False,
                  "slam": {"usable": True, "pose_valid": True,
                           "pose_age_s": .01, "map_age_s": .01},
                  "pose": {"yaw": 0.0},
                  "sectors": {"front": .65, "front_left": .65, "front_right": .65,
                              "left": .7, "right": .7, "rear": .7}}
        pose = {"x": .7, "y": .7, "yaw": 0.0}
        plan = {"target_world": (1.15, .7), "cluster_size": 3,
                "frontier_clusters": 1, "reachable_frontiers": 1, "score": 1.0,
                "path": [(7, 7), (8, 7)], "target_cell": (11, 7)}
        decision = {"action": "turnleft", "step": 30, "duration": .3,
                    "reason": "test_plan", "heading_error": .5}
        failed = {"ok": False, "reason": "wrong_direction:-16.0deg", "elapsed_s": .4}
        with patch.object(bridge, "slam_grid_copy", return_value=grid), \
                patch.object(bridge, "snapshot", return_value=status), \
                patch.object(bridge, "pose_copy", return_value=pose), \
                patch.object(bridge, "find_frontier_plan", side_effect=[plan, None]) as planner, \
                patch.object(bridge, "choose_natural_motion", return_value=decision), \
                patch.object(bridge, "guarded_slam_turn", return_value=failed) as turn, \
                patch.object(bridge, "stop_burst") as stop:
            result = bridge.frontier_explore(max_duration=3, save=False)
        self.assertEqual(result["reason"], "coverage_complete_or_no_reachable_frontiers")
        self.assertEqual(planner.call_count, 2)
        turn.assert_called_once()
        self.assertTrue(any(x.get("event") == "turn_stop_reassess" and
                            x.get("suggested_opposite") == "turnright" for x in result["trace_tail"]))
        self.assertGreaterEqual(stop.call_count, 1)

    def test_bounded_frontier_loop_plans_motion_and_finishes_stopped(self):
        width = height = 15
        data = [-1] * (width * height)
        for y in range(4, 11):
            for x in range(4, 11):
                data[y * width + x] = 0
        setattr(bridge, "slam_grid", OccupancyGrid(width, height, 0.10, 0.0, 0.0, data))
        commands = []
        stops = []
        clock = {"value": 0.0}

        def now():
            clock["value"] += 0.02
            return clock["value"]

        status = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "slam": {"active": True, "pose_valid": True, "usable": True, "pose_age_s": 0.02, "map_age_s": 0.05},
            "pose": {"yaw": 0.0},
            "sectors": {"front": 1.4, "front_left": 1.0, "front_right": 1.0,
                        "left": 1.2, "right": 1.1, "rear": 1.0},
        }
        pose = {"x": 0.7, "y": 0.7, "yaw": 0.0, "source": "cartographer_slam", "confidence": 0.95, "scan_match_score": None}

        with patch.object(bridge.time, "time", side_effect=now), \
             patch.object(bridge.time, "monotonic", side_effect=now), \
             patch.object(bridge.time, "time_ns", return_value=123456), \
             patch.object(bridge.time, "sleep", return_value=None), \
             patch.object(bridge, "snapshot", side_effect=lambda full=False: dict(status)), \
             patch.object(bridge, "pose_copy", side_effect=lambda: dict(pose)), \
             patch.object(bridge, "motor_send", side_effect=lambda action, step=None: commands.append((action, step))), \
             patch.object(bridge, "stop_burst", side_effect=lambda n=3: stops.append(n)):
            result = bridge.frontier_explore(max_duration=2.0, chaos=0.45, seed=7, save=False)

        self.assertEqual(result["mode"], "frontier_explore")
        self.assertTrue(result["ok"] or result["reason"].startswith("turn_no_progress")
                        or result["reason"] in ("turn_timeout", "insufficient_turn_budget"))
        self.assertTrue(any(action != "stop" for action, _ in commands))
        self.assertGreaterEqual(len(commands), 1)
        self.assertEqual(stops[-1], 3)
        self.assertTrue(any(item.get("event") == "frontier_selected" for item in result["trace_tail"]))
        self.assertTrue(any(item.get("event") == "motion" for item in result["trace_tail"]))


if __name__ == "__main__":
    unittest.main()
