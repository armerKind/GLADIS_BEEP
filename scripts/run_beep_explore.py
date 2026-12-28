#!/usr/bin/env python3
"""Start one map-guided onboard mission with parallel shadow camera perception.

LiDAR/SLAM and the bridge own gait and obstacle handling. Gemini is never in the
motor loop; the moving-eyes child observes continuously while inference runs.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import time

# Direct invocation from any working directory must find the sibling packages.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from beep_agent.body import BridgeBodyAdapter


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-url", default="http://192.168.8.88:8766")
    parser.add_argument("--duration", type=float, default=90.0)
    parser.add_argument("--panel", type=int, choices=(4, 6, 9), default=9)
    parser.add_argument("--fps", type=float, default=3.0)
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--inference-interval", type=float, default=2.0)
    parser.add_argument("--target", default="scene")
    parser.add_argument("--memory-file", type=Path,
                        help="existing host semantic bank; never stores raw frames")
    parser.add_argument("--mock-response", type=Path, help="Offline/test perception only")
    parser.add_argument("--no-cloud-vision", action="store_true",
                        help="LiDAR mission only: child makes no camera or cloud vision requests")
    parser.add_argument("--vision-switch-file", type=Path,
                        help="local one-way runtime switch file for an occluded camera")
    parser.add_argument("--occlusion-audio-file", type=Path,
                        help="optional pre-rendered one-shot lens-cap reaction")
    parser.add_argument("--max-inferences", type=int, default=0)
    parser.add_argument("--output-root", type=Path, default=Path("captures/eyes/moving"))
    return parser.parse_args()


def run(args, *, adapter=None, runner=None):
    if not 5 <= args.duration <= 600:
        raise ValueError("duration must be within [5, 600]")
    if getattr(args, 'no_cloud_vision', False) and args.mock_response:
        raise ValueError('--no-cloud-vision cannot use mock visual responses')
    adapter = adapter or BridgeBodyAdapter(args.base_url, args.timeout)
    runner = runner or subprocess.run
    preflight = adapter.mission()
    status = preflight["status"]
    existing = preflight.get("mission")
    if (existing and existing.get("state") in {"starting", "running"}) or status.get("moving") or status.get("motion_lease_id"):
        raise RuntimeError("another mission or motor lease owns BEEP")
    slam = status.get("slam") or {}
    age = status.get("scan_age_s")
    if not isinstance(age, (int, float)) or age < 0 or age > 0.6 or slam.get("usable") is not True:
        raise RuntimeError("map-guided mission needs fresh scan and usable SLAM")

    # The cleanup is armed before we parse the response: an accepted request
    # whose reply is malformed must not be left intentionally running.
    started = False
    mission_id = lease_id = None
    child_result = None
    outcome = {"accepted": False, "eyes_exit_code": None,
               "perception_outcome": "not_started", "motion_outcome": "not_started",
               "motion_reason": None, "cleanup_requested": False,
               "mission_outcome": "not_started", "cause": None, "primitive": None,
               "primitive_reason": None, "requested_s": args.duration, "elapsed_s": None}
    try:
        response = adapter._json("/mission/start", {
            "mode": "coverage", "duration_s": args.duration,
            "min_duration": args.duration, "save": False,
        })
        started = response.get("accepted") is True
        if not started:
            outcome.update({"motion_outcome": "start_rejected", "mission_outcome": "start_rejected",
                            "cause": "start_rejected",
                            "reason": response.get("reason") or response.get("error"),
                            "motion_reason": response.get("reason") or response.get("error")})
            return outcome
        mission = response.get("mission") or {}
        mission_id, lease_id = mission.get("id"), mission.get("lease_id")
        if not mission_id or not lease_id:
            raise RuntimeError("accepted mission lacks exact ID/lease; onboard watchdog retains deadline")
        command = [
            sys.executable, str(Path(__file__).with_name("run_moving_eyes.py")),
            "--base-url", args.base_url, "--duration", str(args.duration),
            "--panel", str(args.panel), "--fps", str(args.fps),
            "--timeout", str(args.timeout), "--inference-interval", str(args.inference_interval),
            "--target", args.target, "--output-root", str(args.output_root),
        ]
        if args.mock_response:
            command += ["--mock-response", str(args.mock_response)]
        if getattr(args, 'memory_file', None) is not None:
            command += ['--memory-file', str(args.memory_file)]
        if getattr(args, 'no_cloud_vision', False):
            command.append('--no-cloud-vision')
        if getattr(args, 'vision_switch_file', None) is not None:
            command += ['--vision-switch-file', str(args.vision_switch_file)]
        if getattr(args, 'occlusion_audio_file', None) is not None:
            command += ['--occlusion-audio-file', str(args.occlusion_audio_file)]
        if args.max_inferences:
            command += ["--max-inferences", str(args.max_inferences)]
        child_result = runner(command, capture_output=True, text=True, timeout=args.duration + args.timeout + 15)
        outcome.update({"accepted": True, "mission_id": mission_id, "lease_id": lease_id,
                        "eyes_exit_code": child_result.returncode,
                        "perception_outcome": ("completed" if child_result.returncode == 0 else "failed"),
                        "eyes_output": child_result.stdout[-3000:],
                        "eyes_error": child_result.stderr[-1000:]})
        return outcome
    finally:
        if started:
            try:
                current = adapter.mission()

                def exact(mission):
                    return (mission_id is not None and lease_id is not None
                            and (mission.get("id"), mission.get("lease_id")) == (mission_id, lease_id))

                active = current.get("mission") or {}
                # When the child's timer ends during the controller's final
                # stop, give the controller a bounded chance to publish its
                # own deadline result instead of manufacturing a cancellation.
                for _ in range(4):
                    if (not exact(active) or active.get("state") != "running"
                            or active.get("remaining_s") != 0.0):
                        break
                    time.sleep(0.25)
                    current = adapter.mission()
                    active = current.get("mission") or {}
                if (exact(active) and active.get("state") in {"starting", "running"}
                        and current["status"].get("motion_lease_id") == lease_id):
                    outcome["cleanup_requested"] = True
                    try:
                        cancel_reply = adapter._json("/mission/cancel", {"mission_id": mission_id,
                                                                           "lease_id": lease_id})
                        outcome["cleanup_acknowledged"] = (cancel_reply.get("ok") is True
                                                            and cancel_reply.get("cancelled") is True)
                        if not outcome["cleanup_acknowledged"]:
                            outcome["cleanup_error"] = (cancel_reply.get("error") or cancel_reply.get("reason")
                                                        or "bridge did not confirm successful cancellation and stop")
                    except (OSError, ValueError) as exc:
                        # One exact request only. Its reply can be lost after I/O.
                        outcome.update(cleanup_acknowledged=False, cleanup_error=str(exc))
                terminal_states = {"completed", "cancelled", "failed"}
                for _ in range(12):
                    active = current.get("mission") or {}
                    live_lease = current["status"].get("motion_lease_id")
                    if (active and not exact(active)) or live_lease not in (None, lease_id):
                        break
                    if live_lease is None and (not active or active.get("state") in terminal_states):
                        break
                    time.sleep(0.25)
                    current = adapter.mission()
                final_mission = current.get("mission") or {}
                live_lease = current["status"].get("motion_lease_id")
                replaced = (bool(final_mission) and not exact(final_mission)
                            or live_lease not in (None, lease_id))
                final_state = ("replaced" if replaced else
                               final_mission.get("state") if exact(final_mission) else None)
                terminal = exact(final_mission) and not replaced and final_state in terminal_states
                released = terminal and live_lease is None and bool(final_mission.get("release_id"))
                stopped = (released and final_mission.get("stop_confirmed") is True
                           and current["status"].get("moving") is False)
                mission_result = (final_mission.get("result") or {}) if terminal else {}
                motion_reason = (final_mission.get("error") or mission_result.get("reason")) if terminal else None
                motion_reason = motion_reason or outcome.get("cleanup_error")
                elapsed = final_mission.get("elapsed_s") if terminal else None
                cause = final_mission.get("cause") if terminal else None
                if replaced:
                    cause = "owner_replaced"
                elif not terminal:
                    cause = "terminal_unverified"
                elif not stopped and cause in (None, "operator_cancel", "deadline_reached"):
                    cause = ("stop_io_failed" if outcome.get("cleanup_error") else
                             "deadline_unverified" if cause in (None, "deadline_reached") and final_state == "completed"
                             else "stop_unverified")
                deadline_verified = (final_state == "completed" and cause == "deadline_reached" and stopped
                                     and final_mission.get("deadline_reached") is True
                                     and final_mission.get("requested_s") == args.duration
                                     and isinstance(elapsed, (int, float)) and not isinstance(elapsed, bool)
                                     and math.isfinite(elapsed)
                                     and elapsed >= args.duration)
                if deadline_verified:
                    motion_outcome = "completed"
                elif final_state == "failed" or cause == "stop_io_failed":
                    motion_outcome = "failed"
                elif final_state == "completed":
                    cause = "deadline_unverified" if cause in (None, "deadline_reached") else cause
                    motion_outcome = "unverified_or_external_termination"
                elif (final_state == "cancelled" and cause == "operator_cancel" and stopped
                      and outcome["cleanup_requested"] and outcome.get("cleanup_acknowledged") is True):
                    motion_outcome = "intentional_cleanup"
                else:
                    motion_outcome = "unverified_or_external_termination"
                outcome.update(final_mission_state=final_state, original_lease_released=released,
                               stop_confirmed=stopped, deadline_verified=deadline_verified,
                               motion_outcome=motion_outcome, mission_outcome=motion_outcome,
                               motion_reason=motion_reason, cause=cause, elapsed_s=elapsed,
                               primitive=final_mission.get("primitive") if terminal else None,
                               primitive_reason=final_mission.get("primitive_reason") if terminal else None)
            except Exception as exc:
                # Do not hide an earlier model error or invent a successful stop.
                print(json.dumps({"cleanup_unverified": str(exc), "mission_id": mission_id,
                                  "lease_id": lease_id}), file=sys.stderr, flush=True)
                raise


def main():
    result = run(parse_args())
    print(json.dumps(result, sort_keys=True))
    return 0 if (result.get("accepted") and result.get("eyes_exit_code") == 0
                 and not result.get("cleanup_error")
                 and result.get("deadline_verified") is True) else 1


if __name__ == "__main__":
    raise SystemExit(main())
