import argparse
from contextlib import redirect_stdout
import io
import json
import subprocess
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock, patch

from PIL import Image

from beep_bridge import beep_bridge as controller
from scripts.run_beep_explore import main, run


class FakeBridge:
    def __init__(self, *, ready=True):
        self.ready = ready
        self.calls = []
        self.active: dict[str, Any] | None = None
        self.lease = None

    def mission(self):
        return {"mission": self.active,
                "status": {"moving": bool(self.active and self.active["state"] == "running"),
                           "motion_lease_id": self.lease,
                           "scan_age_s": 0.03 if self.ready else 2.0,
                           "slam": {"usable": self.ready}}}

    def _json(self, path, body):
        self.calls.append((path, body))
        if path == "/mission/start":
            self.lease = "lease-exact"
            self.active = {"id": "mission-exact", "lease_id": self.lease, "state": "running"}
            return {"accepted": True, "mission": dict(self.active)}
        if path == "/mission/cancel":
            if self.active and body == {"mission_id": self.active["id"], "lease_id": self.lease}:
                self.active.update(state="cancelled", cause="operator_cancel", stop_confirmed=True,
                                   release_id="release-exact")
                self.lease = None
                return {"ok": True, "cancelled": True}
        raise AssertionError((path, body))


def options():
    return argparse.Namespace(base_url="http://beep", duration=5, panel=9, fps=3.0,
                              timeout=1.0, inference_interval=2.0, target="scene",
                              mock_response=None, max_inferences=1, output_root="captures/test")


class ConcurrentExploreTests(unittest.TestCase):
    def test_worker_and_cli_distinguish_turn_timeout_deadline_and_unverified_stop(self):
        class WorkerAdapter:
            @staticmethod
            def mission():
                return controller.mission_readback_with_preflight()

            @staticmethod
            def _json(path, body):
                if path == "/mission/start":
                    return controller.start_autonomous_mission(**body)
                raise AssertionError(f"unexpected bridge write {path}")

        for scenario, expected, code in (("turn_timeout", "primitive_failed", 1),
                                         ("guard_at_deadline", "primitive_failed", 1),
                                         ("deadline", "deadline_reached", 0),
                                         ("stop_io", "stop_io_failed", 1)):
            with self.subTest(scenario=scenario):
                controller._reset_motion_state_for_tests()
                controller._reset_mission_state_for_tests()
                t = [0.0]
                clock = SimpleNamespace(monotonic=lambda: t[0], time=lambda: 10000.0 + t[0],
                                        sleep=lambda delay: t.__setitem__(0, t[0] + delay))
                clear: dict[str, float] = dict.fromkeys(
                    ("front", "front_left", "front_right", "left", "right", "rear"), 2.0)
                # Gradual loss of clearance, not a separate dynamic-obstacle yield.
                if scenario == "turn_timeout":
                    clear.update(front=0.65, front_left=0.70, front_right=0.70)
                turn_now = {**clear, "front": 0.43, "front_left": 0.65, "front_right": 0.46}
                turn_at = 22.7  # Reconstruct a nested timeout around 26 s including settling.

                def status():
                    return {**controller.state, "robot_monotonic_s": t[0], "scan_seen": True, "scan_age_s": 0.01,
                            "sectors": turn_now if scenario == "turn_timeout" and t[0] >= turn_at else clear,
                            "pose": {"yaw": 0.0}, "slam": {"usable": True, "pose_valid": True,
                                "pose_age_s": 0.01, "map_age_s": 0.01, "known_cells": 100}}

                def forward(_duration):
                    t[0] = turn_at if scenario == "turn_timeout" else 300.0
                    if scenario == "guard_at_deadline":
                        return {"ok": False, "reason": "obstacle_during_lidar_walk", "elapsed_s": 0.5}
                    return {"ok": True, "reason": "window_complete", "elapsed_s": 0.5}

                def motor(action, **_):
                    if action == "turnleft":
                        t[0] += 2.5  # Delayed dispatch, then unachieved turn target.

                def child(*_, **__):
                    # The tests falsify the real worker and the CLI independently;
                    # there is no fabricated final bridge payload here.
                    mission = controller._active_mission or controller._latest_mission
                    mission["thread"].join(3)
                    self.assertFalse(mission["thread"].is_alive())
                    return subprocess.CompletedProcess([], 0, stdout="{}", stderr="")

                args = options()
                args.duration = 300
                args.no_cloud_vision = True
                output = io.StringIO()
                with (patch.object(controller, "time", clock),
                      patch.dict(controller.state, {"moving": False}),
                      patch.object(controller, "snapshot", side_effect=status),
                      patch.object(controller, "pose_copy", return_value={"yaw": 0.0}),
                      patch.object(controller, "motion_lease_watchdog"),
                      patch.object(controller, "motor_send", side_effect=motor),
                      patch.object(controller, "supervise_lidar_forward", side_effect=forward),
                      patch.object(controller, "stop_burst", return_value=None, side_effect=(
                          [None, "vendor STOP ACK missing"] if scenario == "stop_io" else None)),
                      patch("scripts.run_beep_explore.parse_args", return_value=args),
                      patch("scripts.run_beep_explore.BridgeBodyAdapter", return_value=WorkerAdapter()),
                      patch("scripts.run_beep_explore.subprocess.run", side_effect=child),
                      redirect_stdout(output)):
                    exit_code = main()
                terminal = controller._latest_mission
                result = json.loads(output.getvalue())
                self.assertEqual(terminal["state"], "completed" if code == 0 else "failed")
                self.assertEqual(terminal["cause"], expected)
                self.assertEqual(terminal["stop_confirmed"], scenario != "stop_io")
                self.assertEqual(result["cause"], expected)
                self.assertEqual(result["requested_s"], 300)
                self.assertEqual(result["motion_outcome"], "completed" if code == 0 else "failed")
                self.assertEqual(result["deadline_verified"], code == 0)
                self.assertEqual(exit_code, code)
                if scenario == "turn_timeout":
                    self.assertEqual(terminal["result"]["reason"], "turn_timeout")
                    self.assertEqual(result["primitive"], "guarded_slam_turn")
                    self.assertEqual(result["primitive_reason"], "turn_timeout")
                    self.assertGreaterEqual(result["elapsed_s"], 26.0)
                    self.assertLess(result["elapsed_s"], 27.0)
                elif scenario == "guard_at_deadline":
                    self.assertEqual(result["primitive_reason"], "obstacle_during_lidar_walk")
                    self.assertGreaterEqual(result["elapsed_s"], 300.0)
                self.assertEqual(result["original_lease_released"], True)

    def test_real_child_and_http_bridge_keep_mission_running_during_perception(self):
        state = {"mission": None, "lease": None, "starts": 0, "cancels": 0,
                 "captured_while_running": 0}
        image = io.BytesIO()
        Image.new("RGB", (160, 120), "gray").save(image, format="JPEG")

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path == "/mission":
                    payload = {"mission": state["mission"], "status": self.status()}
                elif self.path == "/status":
                    payload = self.status()
                elif self.path == "/slam_map":
                    payload = {"ok": False, "reason": "fake_map"}
                elif self.path.startswith("/frame.jpg"):
                    if state["mission"] and state["mission"]["state"] == "running":
                        state["captured_while_running"] += 1
                    self.reply(image.getvalue(), "image/jpeg")
                    return
                else:
                    self.send_error(404)
                    return
                self.reply(json.dumps(payload).encode(), "application/json")

            def status(self):
                return {"moving": bool(state["lease"]), "motion_lease_id": state["lease"],
                        "scan_age_s": 0.03, "slam": {"usable": True, "pose_valid": True},
                        "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "sectors": {"front": 2.0}}

            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                if self.path == "/mission/start":
                    self_outer = state
                    self_outer["starts"] += 1
                    self_outer["lease"] = "lease-http"
                    self_outer["mission"] = {"id": "mission-http", "lease_id": "lease-http",
                                             "state": "running"}
                    payload = {"accepted": True, "mission": self_outer["mission"]}
                elif self.path == "/mission/cancel":
                    if body != {"mission_id": "mission-http", "lease_id": "lease-http"}:
                        self.send_error(409)
                        return
                    state["cancels"] += 1
                    state["mission"].update(state="cancelled", cause="operator_cancel", stop_confirmed=True,
                                            release_id="release-http")
                    state["lease"] = None
                    payload = {"ok": True, "cancelled": True}
                else:
                    self.send_error(405)
                    return
                self.reply(json.dumps(payload).encode(), "application/json")

            def reply(self, body, content_type):
                self.send_response(200)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, format, *args):
                pass

        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as directory:
                args = options()
                args.base_url = f"http://127.0.0.1:{server.server_port}"
                args.mock_response = Path(__file__).parent / "fixtures" / "eyes_response.json"
                args.output_root = Path(directory)
                result = run(args)
                self.assertEqual(result["eyes_exit_code"], 0, result["eyes_error"])
                self.assertEqual(result["final_mission_state"], "cancelled")
                self.assertTrue(result["original_lease_released"])
                self.assertEqual(state["starts"], 1)
                self.assertEqual(state["cancels"], 1)
                self.assertGreaterEqual(state["captured_while_running"], 1)
                self.assertEqual(len(list(Path(directory).glob("*/summary.json"))), 1)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)

    def test_starts_coverage_then_eyes_shadow_while_mission_continues(self):
        bridge = FakeBridge()

        def model_waiting(command, **kwargs):
            assert bridge.active is not None
            self.assertEqual(bridge.active["state"], "running")
            self.assertEqual(bridge.lease, "lease-exact")
            self.assertEqual([path for path, _ in bridge.calls], ["/mission/start"])
            self.assertEqual(bridge.calls[0][1]["mode"], "coverage")
            # The child is shadow-only by construction: no arming flag exists.
            self.assertNotIn("--arm", command)
            self.assertNotIn("--mode", command)
            self.assertIn("run_moving_eyes.py", command[1])
            self.assertLessEqual(kwargs["timeout"], 25)
            time.sleep(0.25)  # Simulated slow model; onboard owner keeps its gait.
            assert bridge.active is not None
            self.assertEqual(bridge.active["state"], "running")
            self.assertEqual(bridge.lease, "lease-exact")
            self.assertEqual([path for path, _ in bridge.calls], ["/mission/start"])
            return subprocess.CompletedProcess(command, 0, stdout='{"inferences":1}', stderr="")

        result = run(options(), adapter=bridge, runner=model_waiting)
        self.assertTrue(result["accepted"])
        self.assertEqual(result["eyes_exit_code"], 0)
        self.assertIsNotNone(bridge.active)
        self.assertEqual(bridge.active["state"], "cancelled")
        self.assertIsNone(bridge.lease)
        self.assertEqual(bridge.calls[1], ("/mission/cancel",
                                           {"mission_id": "mission-exact", "lease_id": "lease-exact"}))

    def test_no_cloud_mode_forwards_to_child_without_visual_mock(self):
        bridge = FakeBridge()
        args = options()
        args.mock_response = None
        args.no_cloud_vision = True
        args.memory_file = Path('/local/beep_memory_bank.json')
        args.vision_switch_file = Path('/local/vision-switch')
        def child(command, **_kwargs):
            self.assertIn('--no-cloud-vision', command)
            self.assertEqual(command[command.index('--memory-file') + 1],
                             '/local/beep_memory_bank.json')
            self.assertEqual(command[command.index('--vision-switch-file') + 1],
                             '/local/vision-switch')
            self.assertNotIn('--mock-response', command)
            return subprocess.CompletedProcess(command, 0, stdout='{}', stderr='')
        result = run(args, adapter=bridge, runner=child)
        self.assertTrue(result['original_lease_released'])
        self.assertEqual([path for path, _ in bridge.calls],
                         ['/mission/start', '/mission/cancel'])

    def test_five_minute_no_cloud_contract_and_terminal_release(self):
        bridge = FakeBridge()
        args = options()
        args.duration = 300
        args.no_cloud_vision = True
        def child(command, **kwargs):
            self.assertEqual(command[command.index('--duration') + 1], '300')
            self.assertIn('--no-cloud-vision', command)
            self.assertEqual(kwargs['timeout'], 300 + args.timeout + 15)
            assert bridge.active is not None
            bridge.active.update(state='completed', cause='deadline_reached', deadline_reached=True,
                                 requested_s=300, elapsed_s=300.0, stop_confirmed=True, release_id='release-exact')
            bridge.lease = None
            return subprocess.CompletedProcess(command, 0, stdout='{}', stderr='')
        result = run(args, adapter=bridge, runner=child)
        self.assertEqual(bridge.calls, [('/mission/start', {
            'mode': 'coverage', 'duration_s': 300, 'min_duration': 300,
            'save': False})])
        self.assertEqual(result['motion_outcome'], 'completed')
        self.assertTrue(result['original_lease_released'])
        self.assertFalse(result['cleanup_requested'])

    def test_failed_motion_is_nonzero_even_when_vision_exits_cleanly(self):
        bridge = FakeBridge()
        def child(command, **_kwargs):
            assert bridge.active is not None
            bridge.active.update(state="failed", error="guarded navigation fault")
            bridge.lease = None
            return subprocess.CompletedProcess(command, 0, stdout='{}', stderr='')
        output = io.StringIO()
        with (patch('scripts.run_beep_explore.parse_args', return_value=options()),
              patch('scripts.run_beep_explore.BridgeBodyAdapter', return_value=bridge),
              patch('scripts.run_beep_explore.subprocess.run', side_effect=child),
              redirect_stdout(output)):
            exit_code = main()
        result = json.loads(output.getvalue())
        self.assertEqual(exit_code, 1)
        self.assertEqual(result['eyes_exit_code'], 0)
        self.assertEqual(result['perception_outcome'], 'completed')
        self.assertEqual(result['final_mission_state'], 'failed')
        self.assertEqual(result['motion_outcome'], 'failed')
        self.assertEqual(result['motion_reason'], 'guarded navigation fault')
        self.assertFalse(result['cleanup_requested'])
        self.assertEqual([path for path, _ in bridge.calls], ['/mission/start'])

    def test_operator_cleanup_is_distinct_from_motion_failure(self):
        bridge = FakeBridge()
        output = io.StringIO()
        with (patch('scripts.run_beep_explore.parse_args', return_value=options()),
              patch('scripts.run_beep_explore.BridgeBodyAdapter', return_value=bridge),
              patch('scripts.run_beep_explore.subprocess.run', return_value=
                    subprocess.CompletedProcess([], 0, stdout='{}', stderr='')),
              redirect_stdout(output)):
            exit_code = main()
        result = json.loads(output.getvalue())
        self.assertEqual(exit_code, 1)  # Clean early teardown is not a timed pass.
        self.assertEqual(result['motion_outcome'], 'intentional_cleanup')
        self.assertFalse(result['deadline_verified'])
        self.assertTrue(result['cleanup_requested'])
        self.assertTrue(result['cleanup_acknowledged'])

    def test_cancelled_with_failed_stop_io_is_not_success(self):
        class FailedStopBridge(FakeBridge):
            def _json(self, path, body):
                reply = super()._json(path, body)
                if path == '/mission/cancel':
                    assert self.active is not None
                    self.active.update(cause='stop_io_failed', stop_confirmed=False)
                    return {'ok': False, 'cancelled': True, 'error': 'vendor stop I/O failed'}
                return reply
        bridge = FailedStopBridge()
        output = io.StringIO()
        with (patch('scripts.run_beep_explore.parse_args', return_value=options()),
              patch('scripts.run_beep_explore.BridgeBodyAdapter', return_value=bridge),
              patch('scripts.run_beep_explore.subprocess.run', return_value=
                    subprocess.CompletedProcess([], 0, stdout='{}', stderr='')),
              redirect_stdout(output)):
            exit_code = main()
        result = json.loads(output.getvalue())
        self.assertEqual(exit_code, 1)
        self.assertEqual(result['perception_outcome'], 'completed')
        self.assertEqual(result['final_mission_state'], 'cancelled')
        self.assertTrue(result['original_lease_released'])
        self.assertTrue(result['cleanup_requested'])
        self.assertFalse(result['cleanup_acknowledged'])
        self.assertEqual(result['cleanup_error'], 'vendor stop I/O failed')
        self.assertEqual(result['motion_reason'], 'vendor stop I/O failed')
        self.assertNotEqual(result['motion_outcome'], 'intentional_cleanup')

    def test_lost_cancel_reply_is_not_replayed_or_mistaken_for_a_pass(self):
        class LostReplyBridge(FakeBridge):
            def _json(self, path, body):
                reply = super()._json(path, body)
                if path == '/mission/cancel':
                    raise TimeoutError('response lost after stop')
                return reply

        bridge = LostReplyBridge()
        report = run(options(), adapter=bridge, runner=Mock(return_value=
            subprocess.CompletedProcess([], 0, stdout='{}', stderr='')))
        self.assertEqual([path for path, _ in bridge.calls], ['/mission/start', '/mission/cancel'])
        self.assertFalse(report['cleanup_acknowledged'])
        self.assertTrue(report['original_lease_released'])
        self.assertTrue(report['stop_confirmed'])  # Independently proven by the final readback.
        self.assertEqual(report['cause'], 'operator_cancel')
        self.assertFalse(report['deadline_verified'])

    def test_legacy_completed_label_without_deadline_attestation_fails_closed(self):
        bridge = FakeBridge()

        def child(*_, **__):
            assert bridge.active is not None
            bridge.active.update(state='completed', elapsed_s=26.47, release_id='release-exact',
                                 result={'ok': True, 'reason': 'max_duration'})
            bridge.lease = None
            return subprocess.CompletedProcess([], 0, stdout='{}', stderr='')

        args = options()
        args.duration = 300
        report = run(args, adapter=bridge, runner=child)
        self.assertEqual(report['final_mission_state'], 'completed')  # Legacy readback, not our verdict.
        self.assertEqual(report['cause'], 'deadline_unverified')
        self.assertEqual(report['elapsed_s'], 26.47)
        self.assertFalse(report['deadline_verified'])

    def test_model_failure_still_cancels_exact_mission(self):
        bridge = FakeBridge()
        with self.assertRaisesRegex(RuntimeError, "model failed"):
            run(options(), adapter=bridge, runner=Mock(side_effect=RuntimeError("model failed")))
        self.assertIsNotNone(bridge.active)
        self.assertEqual(bridge.active["state"], "cancelled")
        self.assertIsNone(bridge.lease)

    def test_no_start_when_map_or_scan_unusable(self):
        bridge = FakeBridge(ready=False)
        with self.assertRaisesRegex(RuntimeError, "fresh scan"):
            run(options(), adapter=bridge, runner=Mock())
        self.assertEqual(bridge.calls, [])

    def test_never_cancels_replacement_mission(self):
        bridge = FakeBridge()
        def replaced(*_, **__):
            bridge.active = {"id": "replacement", "lease_id": "lease-new", "state": "running"}
            bridge.lease = "lease-new"
            return subprocess.CompletedProcess([], 0, stdout="", stderr="")
        report = run(options(), adapter=bridge, runner=replaced)
        self.assertEqual([path for path, _ in bridge.calls], ["/mission/start"])
        self.assertEqual(bridge.lease, "lease-new")
        self.assertEqual(report["cause"], "owner_replaced")
        self.assertFalse(report["original_lease_released"])
        self.assertFalse(report["stop_confirmed"])

    def test_terminal_mission_waits_for_lease_release_without_cancel(self):
        class FinishingBridge(FakeBridge):
            finish_polls = 0
            def mission(self):
                if self.active is not None and self.active["state"] == "completed":
                    self.finish_polls += 1
                    if self.finish_polls >= 3:
                        self.lease = None
                return super().mission()
        bridge = FinishingBridge()
        def finishes(*_, **__):
            assert bridge.active is not None
            bridge.active.update(state="completed", release_id="release-exact", stop_confirmed=True,
                                 cause="deadline_reached", deadline_reached=True, requested_s=5, elapsed_s=5.0)
            return subprocess.CompletedProcess([], 0, stdout="", stderr="")
        result = run(options(), adapter=bridge, runner=finishes)
        self.assertEqual(result["final_mission_state"], "completed")
        self.assertTrue(result["original_lease_released"])
        self.assertEqual([path for path, _ in bridge.calls], ["/mission/start"])


if __name__ == "__main__":
    unittest.main()
