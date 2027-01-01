#!/usr/bin/env python3
"""
BEEP bridge v0.3: fast HTTP nervous system for Yahboom DogZilla S2.

Goals:
- No browser/Jupyter in the control loop.
- Low-latency compact status.
- App-port 6000 movement wrapper with bounded commands and stop bursts.
- ROS2 /scan LiDAR sectors.
- Camera frame capture from MJPEG port 6500.
- Adaptive forward approach with stall detection and optional small reorientation.
"""
from __future__ import annotations

import json
import math
import os
import random
import re
import socket
import subprocess
import sys
import threading
import time
import uuid
import urllib.request
from pathlib import Path
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, str(Path(__file__).resolve().parent))

# Restart-proof identities: old persisted clients cannot own a new process.
BOOT_ID = uuid.uuid4().hex
from frontier_planner import (  # noqa: E402
    OccupancyGrid as FrontierGrid,
    astar_path,
    choose_natural_motion,
    find_frontier_plan,
    inflate_obstacles,
    nearest_free_cell,
)
from beep_agent.map_revision import MapRevisionTracker  # noqa: E402

HOST = os.environ.get("BEEP_APP_HOST", "192.168.8.88")
APP_PORT = int(os.environ.get("BEEP_APP_PORT", "6000"))
CAMERA_URL = os.environ.get("BEEP_CAMERA_URL", f"http://{HOST}:6500/video_feed")
HTTP_BIND = os.environ.get("BEEP_BRIDGE_BIND", "0.0.0.0")
HTTP_PORT = int(os.environ.get("BEEP_BRIDGE_PORT", "8766"))
MAX_MOVE_S = float(os.environ.get("BEEP_MAX_MOVE_S", "5.0"))
FORWARD_UNTIL_MAX_S = float(os.environ.get("BEEP_FORWARD_UNTIL_MAX_S", "12.0"))
FRONT_STOP_M = max(0.22, float(os.environ.get("BEEP_FRONT_STOP_M", "0.30")))
SIDE_STOP_M = float(os.environ.get("BEEP_SIDE_STOP_M", "0.22"))
SCAN_STALE_S = float(os.environ.get("BEEP_SCAN_STALE_S", "0.60"))
HARD_CLEARANCE_M = max(0.15, float(os.environ.get("BEEP_HARD_CLEARANCE_M", "0.20")))
# Startup-only room-scale defaults, never a live safety override. Distances
# are LiDAR-origin ranges, not physically measured body-edge margins.
CLEARANCE_PROFILE = os.environ.get("BEEP_CLEARANCE_PROFILE", "room_scale")
if CLEARANCE_PROFILE not in ("room_scale", "conservative", "commissioning_030"):
    raise ValueError("unknown BEEP_CLEARANCE_PROFILE")
# Keep app reverse at the captured full-scale joystick value (0x9C); the SDK
# backend is explicit opt-in. Avoid repeated stop/start pulses during recovery.
REVERSE_ESCAPE_STEP = min(12, max(10, int(os.environ.get("BEEP_REVERSE_STEP", "10"))))
def clearance_setting(name, default, minimum):
    floor = max(minimum, 0.30) if CLEARANCE_PROFILE == "commissioning_030" else minimum
    value = float(os.environ.get(name, str(default)))
    if not math.isfinite(value):
        raise ValueError("nonfinite clearance: " + name)
    return max(floor, value)


FOOTPRINT_FRONT_M = clearance_setting("BEEP_FOOTPRINT_FRONT_M", 0.38, 0.28)
FOOTPRINT_DIAGONAL_M = clearance_setting("BEEP_FOOTPRINT_DIAGONAL_M", 0.30, 0.22)
FOOTPRINT_SIDE_M = clearance_setting("BEEP_FOOTPRINT_SIDE_M", 0.24, 0.18)
FOOTPRINT_REAR_M = clearance_setting("BEEP_FOOTPRINT_REAR_M", 0.28, 0.22)
FORWARD_CORRIDOR_M = max(FOOTPRINT_FRONT_M, clearance_setting("BEEP_FORWARD_CORRIDOR_M", 0.45, 0.32))
TURN_SWEEP_M = clearance_setting("BEEP_TURN_SWEEP_M", 0.28, 0.22)
TURN_START_CLEARANCE_M = max(TURN_SWEEP_M,
    clearance_setting("BEEP_TURN_START_CLEARANCE_M", 0.28, 0.22))
EARLY_DIAGONAL_TURN_M = max(FORWARD_CORRIDOR_M,
    clearance_setting("BEEP_EARLY_DIAGONAL_TURN_M", 0.53, 0.45))
# In-place yaw has a separate floor from forward-curving; its use in marking
# and other non-recovery turns is not physically commissioned either.
# The 0.22 m admission margin and 0.20 m in-turn floor are uncommissioned
# body-envelope assumptions; do not relax the 0.28 m curve/sweep floor.
RECOVERY_TURN_SWEEP_M = max(HARD_CLEARANCE_M,
    clearance_setting("BEEP_RECOVERY_TURN_SWEEP_M", 0.20, 0.20))
RECOVERY_TURN_START_M = max(RECOVERY_TURN_SWEEP_M,
    clearance_setting("BEEP_RECOVERY_TURN_START_M", 0.22, 0.22))
SIDE_STEER_M = clearance_setting("BEEP_SIDE_STEER_M", 0.36, 0.26)
ESCAPE_CLEARANCE_GAIN_M = max(0.08, float(os.environ.get("BEEP_ESCAPE_CLEARANCE_GAIN_M", "0.08")))
BACKOFF_MAX_FRONT_LOSS_M = max(0.02, float(os.environ.get("BEEP_BACKOFF_MAX_FRONT_LOSS_M", "0.12")))
BACKOFF_MAX_HEADING_DRIFT_RAD = math.radians(
    max(5.0, float(os.environ.get("BEEP_BACKOFF_MAX_HEADING_DRIFT_DEG", "20.0")))
)
REVERSE_ESCAPE_MAX_S = min(1.2, max(
    0.30, float(os.environ.get("BEEP_REVERSE_ESCAPE_MAX_S", "1.2"))))
ROBOT_FOOTPRINT_RADIUS_M = max(0.22, float(os.environ.get("BEEP_ROBOT_FOOTPRINT_RADIUS_M", "0.28")))
TURN_PROGRESS_WINDOW_S = max(0.50, float(os.environ.get("BEEP_TURN_PROGRESS_WINDOW_S", "0.75")))
TURN_PROGRESS_MIN_RAD = math.radians(max(5.0, float(os.environ.get("BEEP_TURN_PROGRESS_MIN_DEG", "10.0"))))
TURN_WRONG_DIRECTION_ABORT_RAD = math.radians(15.0)
TURN_SETTLE_SAMPLES = 3
TURN_SETTLE_YAW_TOLERANCE_RAD = math.radians(2.0)
TURN_SETTLE_MAX_S = 0.35

CMD_PAYLOAD = {"stop": 0x00, "turnleft": 0x05, "turnright": 0x06}
APP_ANALOG_PAYLOAD = {
    "forward": (0x00, 0x64),
    "back": (0x00, 0x9C),
    "backward": (0x00, 0x9C),
    "left": (0x64, 0x00),
    "right": (0x9C, 0x00),
}
APP_REVERSE_ARC_TURN = {"arcbackleft": 0x05, "arcbackright": 0x06}
SDK_STEP_DEFAULT = int(os.environ.get("BEEP_SDK_STEP", "10"))
# The vendor app does not write a gait for normal driving.  Preserve the
# firmware gait unless an operator explicitly requests an override.
SDK_GAIT = os.environ.get("BEEP_SDK_GAIT", "firmware").strip().lower()
SDK_PACE = os.environ.get("BEEP_SDK_PACE", "normal")
SDK_BODY_HEIGHT = min(110, max(76, int(os.environ.get("BEEP_SDK_BODY_HEIGHT", "108"))))
SDK_SHOULDER_YAW = min(10, max(-10, int(os.environ.get("BEEP_SDK_SHOULDER_YAW", "0"))))
SDK_IMU = 1 if os.environ.get("BEEP_SDK_IMU", "0").strip().lower() in ("1", "true", "yes", "on") else 0
MOTOR_BACKEND = os.environ.get("BEEP_MOTOR_BACKEND", "app")  # app-parity locomotion; sdk is explicit opt-in
MAP_DIR = Path(os.environ.get("BEEP_MAP_DIR", "/home/pi/beep_bridge/maps"))
MAP_RES_M = float(os.environ.get("BEEP_MAP_RES_M", "0.05"))
MAP_SIZE_M = float(os.environ.get("BEEP_MAP_SIZE_M", "8.0"))
EXPLORE_SAFE_FRONT_M = float(os.environ.get("BEEP_EXPLORE_SAFE_FRONT_M", "0.45"))
EXPLORE_SAFE_SIDE_M = float(os.environ.get("BEEP_EXPLORE_SAFE_SIDE_M", "0.25"))
# Crude dead-reckoning constants. Replace with ROS/Cartographer pose when available.
SDK_FORWARD_M_PER_S = float(os.environ.get("BEEP_SDK_FORWARD_M_PER_S", "0.045"))
SDK_STRAFE_M_PER_S = float(os.environ.get("BEEP_SDK_STRAFE_M_PER_S", "0.035"))
SDK_TURN_RAD_PER_S = float(os.environ.get("BEEP_SDK_TURN_RAD_PER_S", "0.45"))
TRICK_SETTLE_S = float(os.environ.get("BEEP_TRICK_SETTLE_S", "2.0"))
MARK_TURN_DIRECTION = os.environ.get("BEEP_MARK_TURN_DIRECTION", "left").strip().lower()
MARK_TURN_DEGREES = float(os.environ.get("BEEP_MARK_TURN_DEGREES", "90.0"))
MARK_TURN_TIMEOUT_S = float(os.environ.get("BEEP_MARK_TURN_TIMEOUT_S", "8.0"))
MARK_TARGET_FRONT_M = max(FOOTPRINT_FRONT_M, float(os.environ.get("BEEP_MARK_TARGET_FRONT_M", str(FOOTPRINT_FRONT_M))))
MARK_MIN_FRONT_M = max(FOOTPRINT_FRONT_M, float(os.environ.get("BEEP_MARK_MIN_FRONT_M", str(FOOTPRINT_FRONT_M))))
TRICK_ACTIONS = {
    # Yahboom DOGZILLA 7.4 action table, IDs 1..19. Entries describe vendor
    # presets, not validated S2 physical effects or permission to use them.
    "lie_down": {"id": 1, "label": "Lie Down", "duration_s": 4.0, "safe_for_fair": False, "aliases": ["lie", "down"]},
    "stand_up": {"id": 2, "label": "Stand Up (reserved posture)", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["rise"]},
    "reset": {"id": 255, "label": "Reset / neutral pose", "duration_s": 0.5, "safe_for_fair": True, "aliases": ["neutral", "stand", "home"]},
    "crawl": {"id": 3, "label": "Crawl", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["creep"]},
    "turn_around": {"id": 4, "label": "Turn around", "duration_s": 4.0, "safe_for_fair": False, "aliases": ["spin"]},
    "mark_time": {"id": 5, "label": "Mark Time", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["march_in_place"]},
    "squat": {"id": 6, "label": "Squat", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["crouch"]},
    "turn_roll": {"id": 7, "label": "Turn Roll", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["roll_demo"]},
    "turn_pitch": {"id": 8, "label": "Turn Pitch", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["pitch_demo"]},
    "turn_yaw": {"id": 9, "label": "Turn Yaw", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["yaw_demo"]},
    "three_axis": {"id": 10, "label": "3-axis body motion", "duration_s": 3.0, "safe_for_fair": True, "aliases": ["3axis", "axis", "body_demo"]},
    "pee": {"id": 11, "label": "Lift leg / pee", "duration_s": 8.0, "safe_for_fair": False, "aliases": ["leg_lift", "mark", "urinate"]},
    "sit": {"id": 12, "label": "Sit / upward social view", "duration_s": 4.0, "safe_for_fair": True, "aliases": ["sit_down", "social_sit", "look_up"]},
    "wave_hand": {"id": 13, "label": "Wave(Hand)", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["wave", "paw_wave"]},
    "stretch": {"id": 14, "label": "Stretch", "duration_s": 3.0, "safe_for_fair": True, "aliases": ["show", "startup_show", "lazy"]},
    "wave_body": {"id": 15, "label": "Wave(Body)", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["body_wave"]},
    "swing": {"id": 16, "label": "Swing", "duration_s": 3.0, "safe_for_fair": True, "aliases": ["shake", "wobble"]},
    "pray": {"id": 17, "label": "Pray / beg", "duration_s": 3.0, "safe_for_fair": True, "aliases": ["prey", "beg", "begging", "request_food"]},
    "seek": {"id": 18, "label": "Seek", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["search_pose"]},
    "handshake": {"id": 19, "label": "Handshake", "duration_s": 3.0, "safe_for_fair": False, "aliases": ["shake_hand", "shake_paw"]},
}
# Generic SDK actions cannot prove physical uprightness after completion.
# SDK action mappings are vendor-source-derived, NOT commissioned on this S2.
# Keep overrides explicit; do not invent app protocol bytes for postures.
POSTURE_ACTIONS = {
    "sit": int(os.environ.get("BEEP_SIT_ACTION_ID", "12")),
    "stand": int(os.environ.get("BEEP_STAND_ACTION_ID", "255")),
}
if any(not 1 <= value <= 255 for value in POSTURE_ACTIONS.values()):
    raise ValueError("posture SDK action IDs must be in 1..255")
if POSTURE_ACTIONS["sit"] == POSTURE_ACTIONS["stand"]:
    raise ValueError("sit and stand must use distinct SDK actions")
POSTURE_ACTION_IDS = frozenset({2, 12, 255, *POSTURE_ACTIONS.values()})
TRICK_ALIASES = {}
for _trick_name, _trick_meta in TRICK_ACTIONS.items():
    TRICK_ALIASES[_trick_name] = _trick_name
    TRICK_ALIASES[str(_trick_meta["id"])] = _trick_name
    for _alias in _trick_meta.get("aliases", []):
        TRICK_ALIASES[str(_alias).lower()] = _trick_name
sdk_dog = None
sdk_error = None
sdk_profile_key = None
_camera_mode_ready = False
map_revisions = MapRevisionTracker()
_map_epoch = 0
_trajectory_ids = frozenset()
_submap_versions = {}
_map_snapshot_sequence = 0

state_lock = threading.RLock()
audio_playback_lock = threading.Lock()  # independent of all motion/SLAM locks
motion_lock = threading.RLock()
motion_owner_lock = threading.RLock()
sdk_io_lock = threading.RLock()
app_io_lock = threading.RLock()
# Serialize compound motion transitions without blocking stop on connect/recv.
app_transition_lock = threading.RLock()
# Never reset this generation during normal control; a pre-stop handshake
# cannot become current again when a later lease clears motion_cancelled.
_last_stop_seq = 0
motion_context = threading.local()
_active_motion_lease = None
_stop_in_progress = 0  # Guarded by motion_owner_lock; overlapping STOPs retain the fence.
_motion_lease_sequence = 0
events = deque(maxlen=300)
last_run = None
state = {
    "version": "0.22.19-backoff-turn-handoff",
    "started_at": time.time(),
    "last_command": None,
    "last_command_at": None,
    "last_motion_at": None,
    "last_error": None,
    "scan_seen": False,
    "scan_at": None,
    "scan_count": 0,
    "scan_provenance": None,
    "sectors": {},
    "moving": False,
    "posture": "standing",
    "posture_action_acknowledged": False,
    "posture_uncertain": True,  # App startup must establish the controller's default stance.
    "motion_cancelled": False,
    "motion_lease_id": None,
    "motion_lease_source": None,
    "startup_app_stop_confirmed": None,  # Set by main() for deployed app mode.
    "audio_playback_active": False,  # Readback only; not a new admission lock.
    "audio_playback_sequence": 0,
    "last_frame_at": None,
    "last_frame_bytes": None,
    "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0, "source": "dead_reckoning", "confidence": 0.25, "scan_match_score": None},
    "slam": {"active": False, "pose_at": None, "pose_age_s": None, "map_at": None, "map_age_s": None, "map_width": None, "map_height": None, "resolution_m": None,
             "map_epoch": 0, "map_revision": None, "map_revision_status": "unknown", "map_snapshot_id": None},
    "map": {"active": False, "updated_at": None, "scan_updates": 0, "occupied_cells": 0, "free_cells": 0, "quality": "none"},
}
last_scan = None
slam_grid = None
room_map = None
active_explore = None
scan_match_ref = None
mission_lock = threading.RLock()
_active_mission = None
_latest_mission = None
_mission_sequence = 0
_idle_gesture_preflight = None  # Short-lived bridge-issued one-use idle authority.


def _stationary_audio_posture(status):
    return (status.get("startup_app_stop_confirmed") is not False
            and status.get("moving") is False and status.get("posture_uncertain") is False
            and (status.get("posture") == "standing" or
                 (status.get("posture") == "sitting" and status.get("posture_action_acknowledged") is True)))


def mission_readback_with_preflight(*, for_audio=False):
    """Issue an idle token under the same locks that admit a gesture/mission."""
    global _idle_gesture_preflight
    with mission_lock, motion_owner_lock:
        mission = mission_snapshot()
        status = snapshot()
        preflight = None
        if (_stop_in_progress == 0 and _active_mission is None
                and (mission is None or (for_audio and mission.get("release_id") and mission.get("stop_confirmed") is True))
                and _active_motion_lease is None
                and _stationary_audio_posture(status)
                and (for_audio or status.get("posture") == "standing")
                and status.get("fall_suspected") is False):
            fence = _idle_gesture_preflight
            if (fence is None or fence[1] != _mission_sequence
                    or time.monotonic() >= fence[2]):
                token = uuid.uuid4().hex
                fence = (token, _mission_sequence, time.monotonic() + 3.0)
                _idle_gesture_preflight = fence
            preflight = {"boot_id": BOOT_ID, "token": fence[0]}
        return {"mission": mission, "status": status, "stationary_preflight": preflight,
                "audio_stationary_admission": True}


def _idle_preflight_matches(expected):
    """Check the existing idle token with motion_owner_lock held."""
    fence = _idle_gesture_preflight
    return (isinstance(expected, dict) and set(expected) == {"boot_id", "token"}
            and expected["boot_id"] == BOOT_ID and isinstance(expected["token"], str)
            and fence is not None and expected["token"] == fence[0]
            and fence[1] == _mission_sequence and time.monotonic() < fence[2])


def remember(event, **data):
    item = {"t": round(time.time(), 3), "event": event, **data}
    with state_lock:
        events.append(item)
    return item


class MotionBusy(RuntimeError):
    pass


class MotionCancelled(RuntimeError):
    pass


class AppPacketCollisionVeto(MotionCancelled):
    """A live clearance veto, distinct from lease/cancellation failures."""

    def __init__(self, action, sectors, scan_count):
        self.action = action
        self.sectors = dict(sectors)
        self.scan_count = scan_count
        self.sent_bytes = 0
        self.provenance = None
        super().__init__("app packet collision veto")


class MotionLease:
    def __init__(self, lease_id, source, deadline):
        self.lease_id = lease_id
        self.source = str(source)
        self.deadline = float(deadline)
        self.cancel_event = threading.Event()
        self.deadline_expired = False
        self.stop_source = None
        self.ended_event = threading.Event()
        self.started_at = time.monotonic()
        self.ended_at = None
        self.dispatch = None  # Most recent motion transaction, never a STOP.
        self.first_guard = None
        self.stop_provenance = deque(maxlen=12)


def owned_stop_provenance(lease):
    if lease is None:
        return []
    records = list(lease.stop_provenance)
    if lease.first_guard is not None and not any(r is lease.first_guard for r in records):
        records.insert(0, lease.first_guard)
    return records


def pose_provenance(status):
    pose = status.get("pose") or {}
    slam = status.get("slam") or {}
    return {"yaw": pose.get("yaw"), "source": pose.get("source"),
            "stamp_ros_ns": pose.get("stamp_ros_ns"),
            "accepted_monotonic_s": pose.get("accepted_monotonic_s"),
            "timestamp_quality": pose.get("timestamp_quality", "missing"),
            "pose_valid": slam.get("pose_valid"), "tf_lookup_age_s": slam.get("pose_age_s"),
            "sample_monotonic_s": status.get("robot_monotonic_s")}


def capture_stop_decision(reason, command, status=None, *, lease=None, dispatch=None, kind="guard"):
    """Retain the sample the caller actually used. Never resample or wait here."""
    decision_at = time.monotonic()
    if lease is None:
        lease = getattr(motion_context, "lease", None)
    if dispatch is None and lease is not None:
        dispatch = lease.dispatch
    status = status or {}
    scan_id = status.get("scan_count") if status.get("scan_seen") else None
    scan = status.get("scan_provenance")
    if scan is not None and scan.get("scan_id") != scan_id:
        scan = None
    pose = pose_provenance(status)
    tx = dispatch.copy() if dispatch is not None else {}
    record = {
        "kind": kind, "reason": reason, "boot_id": BOOT_ID,
        "lease_id": None if lease is None else lease.lease_id,
        "lease_source": None if lease is None else lease.source,
        "mission_id": None, "command": command or tx.get("command"),
        "dispatch_command": tx.get("command"), "dispatch_backend": tx.get("backend"),
        "scan_id": scan_id, "scan": scan, "scan_age_s": status.get("scan_age_s"),
        "sectors": dict(status["sectors"]) if status.get("sectors") is not None else None,
        "pose": pose, "stop_decision_yaw": pose["yaw"], "settled_yaw": None, "settled_pose": None,
        "bytes_possibly_written": tx.get("bytes_possibly_written"),
        "timing": {"pre_gate_s": tx.get("pre_gate_s"), "last_gate_s": tx.get("last_gate_s"),
                   "pre_write_s": tx.get("pre_write_s"), "sample_s": status.get("robot_monotonic_s"),
                   "stop_decision_s": decision_at, "stop_started_s": None,
                   "stop_first_attempt_s": None, "stop_completed_s": None},
        "stop_error": None,
    }
    if lease is not None:
        mission = _active_mission
        if mission is not None and mission.get("lease") is lease:
            record["mission_id"] = mission["id"]
        if kind == "guard" and lease.first_guard is None:
            lease.first_guard = record
        lease.stop_provenance.append(record)
    return record


def active_motion_lease():
    with motion_owner_lock:
        return _active_motion_lease


def motion_lease_watchdog(lease):
    """Enforce the exact lease deadline independently of its worker thread."""
    while not lease.ended_event.is_set() and not lease.cancel_event.is_set():
        remaining = lease.deadline - time.monotonic()
        if remaining > 0:
            lease.ended_event.wait(min(0.10, remaining))
            continue
        # Latch the immutable per-run token before any ownership/state lock or
        # stop I/O. A blocked transport must not delay deadline cancellation.
        # Setting an obsolete token cannot cancel a replacement lease.
        lease.deadline_expired = True
        lease.cancel_event.set()
        with motion_owner_lock:
            if _active_motion_lease is not lease or lease.ended_event.is_set():
                return
            with state_lock:
                state["motion_cancelled"] = True
            remember("motion_lease_watchdog_deadline", lease_id=lease.lease_id, source=lease.source)
            try:
                capture_stop_decision("lease_deadline_expired", None, lease=lease, kind="cancel")
                observed_stop_burst(3, owner=lease)
            except Exception as exc:
                remember("motion_lease_watchdog_stop_failed", lease_id=lease.lease_id, error=repr(exc))
        return


def begin_motion(source="api", max_duration=600.0, *, allow_posture=False):
    """Acquire exclusive motion ownership immediately; never queue behind another run."""
    global _active_motion_lease, _motion_lease_sequence, _idle_gesture_preflight
    now = time.monotonic()
    max_duration = max(0.1, min(float(max_duration), 600.0))
    with motion_owner_lock:
        if _stop_in_progress > 0:
            raise MotionBusy("stop in progress")
        if allow_posture and source != "posture":
            raise ValueError("posture lease reserved for posture endpoint")
        with state_lock:
            if state.get("startup_app_stop_confirmed") is False:
                raise MotionBusy("vendor app STOP not confirmed after startup")
            if (state["posture"] != "standing" or state["posture_uncertain"]) and not allow_posture:
                raise MotionBusy("locomotion refused while sitting")
        if _active_motion_lease is not None:
            current = _active_motion_lease
            raise MotionBusy(f"motion busy: lease {current.lease_id} from {current.source}")
        _motion_lease_sequence += 1
        _idle_gesture_preflight = None  # Even a completed intervening owner fences old idle reads.
        lease = MotionLease(f"motion-{BOOT_ID}-{_motion_lease_sequence}", source, now + max_duration)
        _active_motion_lease = lease
        motion_context.lease = lease
    with state_lock:
        state["motion_cancelled"] = False
        state["motion_lease_id"] = lease.lease_id
        state["motion_lease_source"] = lease.source
    remember("motion_lease_started", source=lease.source, lease_id=lease.lease_id, max_duration_s=max_duration)
    threading.Thread(target=motion_lease_watchdog, args=(lease,), daemon=True,
                     name=f"beep-motion-watchdog-{lease.lease_id}").start()
    return lease


def end_motion(lease):
    """Release ownership only for the exact lease that acquired it."""
    global _active_motion_lease
    if lease is None:
        return
    lease.ended_at = time.monotonic()
    lease.ended_event.set()
    with motion_owner_lock:
        released = _active_motion_lease is lease
        if released:
            _active_motion_lease = None
    if getattr(motion_context, "lease", None) is lease:
        del motion_context.lease
    with state_lock:
        if state.get("motion_lease_id") == lease.lease_id:
            state["motion_lease_id"] = None
            state["motion_lease_source"] = None
    remember("motion_lease_ended", source=lease.source, lease_id=lease.lease_id,
             cancelled=lease.cancel_event.is_set(), elapsed_s=round(lease.ended_at - lease.started_at, 3))
    return released


def run_owned_motion(source, callback, max_duration=600.0):
    lease = begin_motion(source, max_duration=max_duration)
    try:
        result = callback()
        if isinstance(result, dict) and lease.stop_provenance:
            result = dict(result, stop_provenance=owned_stop_provenance(lease))
        return result
    finally:
        end_motion(lease)


def run_owned_gesture(source, callback, max_duration, *, posture_sensitive=False,
                      expected_release=None, expected_preflight=None):
    """Atomically admit only stationary, standing, mission-free HTTP actions."""
    global _idle_gesture_preflight
    with mission_lock, motion_owner_lock:
        if _stop_in_progress > 0:
            raise MotionBusy("stop in progress")
        with state_lock:
            if (_active_mission is not None or _active_motion_lease is not None
                    or state["moving"] or state["posture"] != "standing"
                    or state["posture_uncertain"]):
                raise MotionBusy("gesture requires stationary, standing, unowned robot with no active mission")
        if expected_preflight is not None:
            if expected_release is not None or not _idle_preflight_matches(expected_preflight) or _latest_mission is not None:
                raise MotionBusy("stationary gesture preflight expired or owner changed")
            _idle_gesture_preflight = None  # One-shot even if the SDK call fails.
        if expected_release is not None:
            latest = _latest_mission
            if (not isinstance(expected_release, dict) or latest is None
                    or latest.get("state") not in ("completed", "cancelled", "failed")
                    or (expected_release.get("boot_id"), expected_release.get("mission_id"),
                        expected_release.get("lease_id"), expected_release.get("release_id")) !=
                       (BOOT_ID, latest.get("id"), latest.get("lease_id"), latest.get("release_id"))
                    or not latest.get("release_id")):
                raise MotionBusy("gesture release provenance no longer matches latest mission")
        lease = begin_motion(source, max_duration=max_duration)
    try:
        if posture_sensitive:
            # Set before SDK I/O: a failed request may already have changed
            # physical stance; software 'standing' is not a body sensor.
            with state_lock:
                state["posture_uncertain"] = True
        return callback()
    finally:
        end_motion(lease)


def motion_is_cancelled():
    lease = getattr(motion_context, "lease", None)
    if lease is None:
        return bool(state.get("motion_cancelled"))
    if time.monotonic() >= lease.deadline and not lease.cancel_event.is_set():
        lease.deadline_expired = True
        lease.cancel_event.set()
        with state_lock:
            state["motion_cancelled"] = True
        remember("motion_lease_deadline", lease_id=lease.lease_id, source=lease.source)
    return lease.cancel_event.is_set()


def _reset_motion_state_for_tests():
    """Test isolation helper; never used by HTTP or physical control paths."""
    global _active_motion_lease, _stop_in_progress
    with motion_owner_lock:
        if _active_motion_lease is not None:
            _active_motion_lease.cancel_event.set()
            _active_motion_lease.ended_event.set()
        _active_motion_lease = None
        _stop_in_progress = 0
    if hasattr(motion_context, "lease"):
        del motion_context.lease
    with state_lock:
        state["motion_cancelled"] = False
        state["motion_lease_id"] = None
        state["motion_lease_source"] = None
        state["posture"] = "standing"
        state["posture_action_acknowledged"] = False
        state["posture_uncertain"] = False


def _reset_mission_state_for_tests():
    """Test isolation helper for completed mocked mission workers."""
    global _active_mission, _latest_mission, _mission_sequence, _idle_gesture_preflight
    with mission_lock:
        _active_mission = None
        _latest_mission = None
        _mission_sequence = 0
        _idle_gesture_preflight = None


def wait_motion(duration, poll_s=0.05):
    """Wait for a bounded motion window, returning early after a stop latch."""
    deadline = time.monotonic() + max(0.0, float(duration))
    while time.monotonic() < deadline:
        if motion_is_cancelled():
            return False
        lease = getattr(motion_context, "lease", None)
        delay = min(float(poll_s), max(0.0, deadline - time.monotonic()))
        if lease is not None:
            lease.cancel_event.wait(delay)
        else:
            time.sleep(delay)
    return not motion_is_cancelled()


def pkt(cmd: int, payload=()):
    vals = [0x01, cmd, 2 * (len(payload) + 1), *payload]
    vals.append(sum(vals) % 256)
    return ("$" + "".join(f"{v & 255:02X}" for v in vals) + "#").encode()


def motion_clearance_ok(action, sec):
    """Common same-scan admission envelope for the planner and app packets.

    Continuous supervision may additionally stop for changes in pose or range.
    A lateral translation needs room on the destination side; the opposite
    side retains the hard floor, not the in-place turn sweep.
    """
    if action == "forward":
        return (sec["front"] >= FORWARD_CORRIDOR_M and
                min(sec["front_left"], sec["front_right"]) >= FOOTPRINT_DIAGONAL_M and
                min(sec["left"], sec["right"]) >= FOOTPRINT_SIDE_M)
    if action in ("back", "backward"):
        return (sec["rear"] >= FOOTPRINT_REAR_M and
                min(sec["left"], sec["right"]) >= FOOTPRINT_SIDE_M)
    if action in ("left", "right"):
        destination, opposite = ("right", "left") if action == "right" else ("left", "right")
        return (sec["front"] >= FOOTPRINT_FRONT_M and
                min(sec["front_left"], sec["front_right"]) >= TURN_SWEEP_M and
                sec[destination] >= FOOTPRINT_SIDE_M and
                sec[opposite] >= HARD_CLEARANCE_M and
                sec["rear"] >= FOOTPRINT_REAR_M)
    if action in ("turnleft", "turnright"):
        return min(sec.values()) >= RECOVERY_TURN_SWEEP_M and sec["rear"] >= FOOTPRINT_REAR_M
    if action in ("curveleft", "curveright"):
        return (motion_clearance_ok("forward", sec) and
                min(sec.values()) >= TURN_SWEEP_M and
                sec["rear"] >= FOOTPRINT_REAR_M)
    if action in ("arcbackleft", "arcbackright"):
        return (motion_clearance_ok("back", sec) and min(sec.values()) >= TURN_SWEEP_M)
    return False


def app_packet_guard(action, lease, deadline, stop_seq=None, dispatch=None):
    """Host-side fence, not a guarantee that TCP bytes can be revoked.

    Recheck after every potentially blocking wait. The receiver does not
    enforce these tokens and SDK writes are opaque.
    """
    if dispatch is not None:
        dispatch["last_gate_s"] = time.monotonic()
    # Read identity without waiting for ownership: cancellation holds that lock
    # while draining app I/O. This is intentionally not claimed linearizable.
    owner = _active_motion_lease
    if lease is not None and owner is not lease:
        raise MotionCancelled("app packet ownership lost")
    if action != "stop" and lease is None and owner is not None:
        raise MotionCancelled("app packet has no owning lease")
    if action == "stop":
        return
    if state["posture"] != "standing" or state["posture_uncertain"]:
        raise MotionBusy("locomotion refused while sitting or posture uncertain")
    if stop_seq is not None and stop_seq != _last_stop_seq:
        raise MotionCancelled("app transaction predates stop")
    if time.monotonic() >= deadline:
        raise MotionCancelled("app transaction expired")
    if lease is not None and (lease.cancel_event.is_set() or lease.ended_event.is_set()
                              or time.monotonic() >= lease.deadline):
        raise MotionCancelled("app packet lease cancelled or expired")
    if lease is None:
        if motion_is_cancelled():
            raise MotionCancelled("app packet cancelled")
        return
    status = snapshot()
    sec = validated_sector_values(status.get("sectors") or {})
    if not scan_ok(status) or sec is None:
        capture_stop_decision("app_packet_local_sensors_invalid", action, status, lease=lease, dispatch=dispatch)
        raise MotionCancelled("app packet local sensors invalid")
    safe = motion_clearance_ok(action, sec)
    if action in ("back", "backward"):
        safe = safe and slam_ok(status)
    if not safe:
        evidence = capture_stop_decision("app_packet_collision_veto", action, status, lease=lease, dispatch=dispatch)
        remember("app_packet_collision_veto", action=action, scan_count=status.get("scan_count"),
                 sectors=sec)
        veto = AppPacketCollisionVeto(action, sec, status.get("scan_count"))
        veto.provenance = evidence
        raise veto
    # Snapshot/mission lock acquisition can itself outlast authority.
    if (lease.cancel_event.is_set() or lease.ended_event.is_set()
            or time.monotonic() >= min(deadline, lease.deadline)):
        raise MotionCancelled("app packet authority expired during validation")
    if _active_motion_lease is not lease:
        raise MotionCancelled("app packet ownership lost during validation")


def app_write_packet(sock, packet, action, lease, deadline, stop_seq=None, dispatch=None):
    """Owned motion never uses sendall's uncancellable internal retry loop."""
    offset = 0
    try:
        app_packet_guard(action, lease, deadline, stop_seq, dispatch)
        if lease is None or action == "stop":
            sock.sendall(packet)
            return
        sock.setblocking(False)
        while offset < len(packet):
            app_packet_guard(action, lease, deadline, stop_seq, dispatch)
            if dispatch is not None:
                # Until send returns, a concurrent cancel cannot know how much
                # went out. A known no-write result restores the prior state.
                before_write = dispatch["bytes_possibly_written"]
                dispatch.update(pre_write_s=time.monotonic(), bytes_possibly_written=True)
            try:
                written = sock.send(packet[offset:])
            except (BlockingIOError, InterruptedError):
                if dispatch is not None:
                    dispatch["bytes_possibly_written"] = before_write
                lease.cancel_event.wait(0.005)
                continue
            if written <= 0:
                if dispatch is not None:
                    dispatch["bytes_possibly_written"] = before_write
                raise ConnectionError("app socket closed during packet")
            offset += written
        app_packet_guard(action, lease, deadline, stop_seq, dispatch)
    except AppPacketCollisionVeto as veto:
        veto.sent_bytes = offset
        raise


def app_transaction(action, packets):
    """Serialize a register update, checking every packet and partial write.

    No ownership/mission lock is held across connect, greeting, or send. Stop
    packets are allowed after cancellation, but never from a replaced lease.
    """
    lease = getattr(motion_context, "lease", None)
    stop_seq = _last_stop_seq
    deadline = time.monotonic() + 1.5
    sent_any = False
    dispatch = None
    if lease is not None and action != "stop":
        dispatch = {"command": action, "backend": "app", "pre_gate_s": time.monotonic(),
                    "bytes_possibly_written": False}
        lease.dispatch = dispatch
    prior_guard = lease.stop_provenance[-1] if dispatch is not None and lease.stop_provenance else None
    try:
        app_packet_guard(action, lease, deadline, stop_seq, dispatch)
        # Connection setup and greeting cannot hold the register-write lock:
        # /stop must be able to acquire it while an owned socket stalls here.
        with socket.create_connection((HOST, APP_PORT), timeout=1.2) as sock:
            sock.settimeout(0.25)
            if action != "stop":
                try:
                    sock.recv(256)
                except (TimeoutError, socket.timeout):
                    # The vendor's initial battery greeting is optional and
                    # may arrive later than this read. Packet guards below
                    # still recheck lease, deadline, sensors and stop sequence.
                    pass
            with app_io_lock:
                app_packet_guard(action, lease, deadline, stop_seq, dispatch)
                for packet, delay in packets:
                    app_write_packet(sock, packet, action, lease, deadline, stop_seq, dispatch)
                    sent_any = True
                    if delay:
                        if lease is not None and action != "stop":
                            lease.cancel_event.wait(delay)
                        else:
                            time.sleep(delay)
                # Publish while still owning the wire: a later stop cannot be
                # overwritten by stale "moving=True" from this transaction.
                with state_lock:
                    now = time.time()
                    was_moving = bool(state.get("moving"))
                    state["last_command"] = ("app:curve_" + action[5:] if action.startswith("curve")
                                             else "app:" + action)
                    state["last_command_at"] = now
                    if action != "stop" or was_moving:
                        state["last_motion_at"] = now
                    state["moving"] = action != "stop"
    except Exception as exc:
        # A pre-write clearance veto is a local planning outcome, not a lease
        # cancellation. Any partially/fully transmitted command remains fatal:
        # the vendor has already seen bytes which cannot be revoked.
        prewrite_veto = (isinstance(exc, AppPacketCollisionVeto) and not sent_any
                         and not getattr(exc, "sent_bytes", 0))
        if lease is not None and action != "stop" and not prewrite_veto:
            lease.cancel_event.set()
            latest = lease.stop_provenance[-1] if lease.stop_provenance else None
            if isinstance(exc, MotionCancelled) and latest is prior_guard and lease.stop_source is None:
                capture_stop_decision(str(exc), action, lease=lease, dispatch=dispatch, kind="fence")
        raise


def app_joystick_percent(step):
    """Convert desired SDK velocity to the vendor server's joystick percent.

    The installed app uses speed=int(percent/100 * 0.2 * width), width=50
    by default. Passing SDK step 10 as 10% silently requests speed 1.
    """
    return min(100, max(1, abs(int(step)) * 10))


def app_send(action: str, step=None):
    action = str(action).lower()
    aliases = {"turn_left": "turnleft", "turn_right": "turnright",
               "rotate_left": "turnleft", "rotate_right": "turnright"}
    action = aliases.get(action, action)
    if action not in CMD_PAYLOAD and action not in APP_ANALOG_PAYLOAD and action not in APP_REVERSE_ARC_TURN:
        raise ValueError(f"unknown app action {action!r}")
    packets = [(pkt(0x0F, [0x01]), 0.025)]
    if action == "stop":
        packets.extend([(pkt(0x11, [0x00, 0x00]), 0.01), (pkt(0x12, [0x00]), 0)])
    elif action in APP_REVERSE_ARC_TURN:
        packets.extend([(pkt(0x11, APP_ANALOG_PAYLOAD["backward"]), 0.025),
                        (pkt(0x12, [APP_REVERSE_ARC_TURN[action]]), 0)])
    elif action in APP_ANALOG_PAYLOAD:
        x, y = APP_ANALOG_PAYLOAD[action]
        if step is not None:
            magnitude = app_joystick_percent(step)
            x = 0 if x == 0 else (magnitude if x < 128 else 256 - magnitude)
            y = 0 if y == 0 else (magnitude if y < 128 else 256 - magnitude)
        packets.append((pkt(0x11, [x, y]), 0))
    else:
        packets.append((pkt(0x12, [CMD_PAYLOAD[action]]), 0))
    if action == "stop":
        app_transaction(action, packets)
    else:
        with app_transition_lock:
            app_transaction(action, packets)
    remember("app_send", action=action)


def sdk_motion_profile_key():
    return (SDK_GAIT, SDK_PACE, SDK_BODY_HEIGHT, SDK_SHOULDER_YAW, SDK_IMU)


def motion_profile_snapshot():
    return {"gait": SDK_GAIT, "pace": SDK_PACE, "body_height": SDK_BODY_HEIGHT,
            "shoulder_yaw": SDK_SHOULDER_YAW, "imu": SDK_IMU,
            "applied": sdk_profile_key == sdk_motion_profile_key()}


def configure_stationary_posture(body_height=None, shoulder_yaw=None, imu: object = None,
                                 apply: object = True):
    """Adjust posture only while stationary; intended for commissioning."""
    global SDK_BODY_HEIGHT, SDK_SHOULDER_YAW, SDK_IMU
    # Exclude the race where a motion lease begins between the stationary check
    # and the posture write.
    with motion_owner_lock:
        lease = active_motion_lease()
        with state_lock:
            moving = bool(state.get("moving"))
        if lease is not None or moving:
            raise MotionBusy("posture cannot change during active motion")
        height = SDK_BODY_HEIGHT if body_height is None else int(body_height)
        shoulder = SDK_SHOULDER_YAW if shoulder_yaw is None else int(shoulder_yaw)
        if not 76 <= height <= 110:
            raise ValueError("body_height must be in vendor-app range 76..110")
        if not -10 <= shoulder <= 10:
            raise ValueError("shoulder_yaw must be in vendor-app range -10..10")
        imu_value = SDK_IMU if imu is None else (1 if strict_bool(imu, "imu") else 0)
        apply_value = strict_bool(apply, "apply")
        previous = (SDK_BODY_HEIGHT, SDK_SHOULDER_YAW, SDK_IMU)
        SDK_BODY_HEIGHT, SDK_SHOULDER_YAW, SDK_IMU = height, shoulder, imu_value
        sdk_mark_profile_dirty()
        if apply_value:
            try:
                sdk_apply_motion_profile(force=True)
            except Exception as error:
                SDK_BODY_HEIGHT, SDK_SHOULDER_YAW, SDK_IMU = previous
                sdk_mark_profile_dirty()
                rollback_error = None
                try:
                    sdk_apply_motion_profile(force=True)
                except Exception as rollback:
                    rollback_error = repr(rollback)
                    sdk_mark_profile_dirty()
                message = f"posture apply failed: {error!r}"
                if rollback_error:
                    message += f"; rollback failed: {rollback_error}"
                raise RuntimeError(message) from error
        result = motion_profile_snapshot()
    remember("stationary_posture_configured", **result)
    return {"ok": True, "profile": result}


def change_posture(posture):
    """Exclusive, stationary SDK gesture; conservatively latch sitting on failure."""
    if type(posture) is not str or posture not in ("sit", "stand"):
        raise ValueError("posture must be 'sit' or 'stand'")
    with mission_lock, motion_owner_lock:
        with state_lock:
            if _active_mission is not None or _active_motion_lease is not None or state["moving"]:
                raise MotionBusy("posture requires stationary, unowned robot with no active mission")
            if state["posture_uncertain"] and posture != "stand":
                raise MotionBusy("posture uncertain; stand before another pose")
            previous = state["posture"]
            if posture == "sit" and previous == "sitting" and not state["posture_action_acknowledged"]:
                raise MotionBusy("posture uncertain after failed action; stand first")
            if state["posture_action_acknowledged"] and not state["posture_uncertain"] and ((posture == "sit" and previous == "sitting") or
                                                          (posture == "stand" and previous == "standing")):
                return {"ok": True, "posture": previous, "unchanged": True, "status": snapshot()}
        duration = float(os.environ.get("BEEP_SIT_SETTLE_S" if posture == "sit" else
                                        "BEEP_STAND_SETTLE_S", "4.0" if posture == "sit" else "2.0"))
        if not math.isfinite(duration) or not 0.5 <= duration <= 8.0:
            raise ValueError("posture settle duration must be 0.5..8 seconds")
        lease = begin_motion("posture", max_duration=duration + 2.0, allow_posture=True)
    try:
        gesture = sdk_trick(action_id=POSTURE_ACTIONS[posture], settle_s=duration)
        completed = gesture.get("ok") is True and not lease.cancel_event.is_set()
        with state_lock:
            state["posture"] = "standing" if completed and posture == "stand" else "sitting"
            state["posture_action_acknowledged"] = completed
            state["posture_uncertain"] = not completed
    except Exception:
        with state_lock:
            state["posture"] = "sitting"  # Partial SDK action may have moved the body.
            state["posture_action_acknowledged"] = False
            state["posture_uncertain"] = True
        raise
    finally:
        end_motion(lease)
    remember("posture_changed", requested=posture, completed=completed,
             sdk_action_id=POSTURE_ACTIONS[posture])
    return {"ok": completed, "posture": state["posture"], "gesture": gesture,
            "status": snapshot()}


def sdk_mark_profile_dirty():
    global sdk_profile_key
    sdk_profile_key = None


def sdk_apply_motion_profile(g=None, force=False):
    """Apply the vendor-derived posture baseline without per-command rewrites."""
    global sdk_profile_key
    if SDK_GAIT not in ("firmware", "trot", "walk", "high_walk"):
        raise ValueError(f"unsupported SDK gait {SDK_GAIT!r}")
    if SDK_PACE not in ("normal", "slow", "high"):
        raise ValueError(f"unsupported SDK pace {SDK_PACE!r}")
    g = sdk_init() if g is None else g
    profile = sdk_motion_profile_key()
    with sdk_io_lock:
        if not force and sdk_profile_key == profile:
            return g
        # App V2.0.7: firmware gait, normal pace, z=108, shoulder yaw=0,
        # stabilization off.  A gait command is opt-in because the app sends none.
        if SDK_GAIT != "firmware":
            g.gait_type(SDK_GAIT)
        g.pace(SDK_PACE)
        g.translation('z', SDK_BODY_HEIGHT)
        g.attitude('y', SDK_SHOULDER_YAW)
        g.imu(SDK_IMU)
        sdk_profile_key = profile
    remember("sdk_motion_profile", gait=SDK_GAIT, pace=SDK_PACE,
             body_height=SDK_BODY_HEIGHT, shoulder_yaw=SDK_SHOULDER_YAW, imu=SDK_IMU)
    return g


def sdk_init():
    global sdk_dog, sdk_error
    with sdk_io_lock:
        if sdk_dog is not None:
            return sdk_dog
        try:
            import DOGZILLALib as dog
            candidate = dog.DOGZILLA()
            sdk_apply_motion_profile(candidate, force=True)
            sdk_dog = candidate
            sdk_error = None
            remember("sdk_init", gait=SDK_GAIT, pace=SDK_PACE)
            return sdk_dog
        except Exception as e:
            sdk_dog = None
            sdk_mark_profile_dirty()
            sdk_error = repr(e)
            with state_lock:
                state["last_error"] = "sdk init failed: " + sdk_error
            raise


def sdk_dispatch_start(action):
    lease = getattr(motion_context, "lease", None)
    if lease is None or action == "stop":
        return None
    at = time.monotonic()
    lease.dispatch = {"command": action, "backend": "sdk", "pre_gate_s": at, "last_gate_s": at,
                      "bytes_possibly_written": False}
    return lease.dispatch


def sdk_dispatch_write(dispatch):
    if dispatch is not None:
        # The SDK call is opaque; this is the last observable point before it.
        dispatch.update(pre_write_s=time.monotonic(), bytes_possibly_written=True)


def sdk_send(action: str, step=None):
    action = str(action).lower()
    if action != "stop" and state["posture"] != "standing":
        raise MotionBusy("locomotion refused while sitting")
    step = SDK_STEP_DEFAULT if step is None else int(step)
    g = sdk_init()
    aliases = {"backward": "back", "turn_left": "turnleft", "turn_right": "turnright", "rotate_left": "turnleft", "rotate_right": "turnright"}
    action = aliases.get(action, action)
    with sdk_io_lock:
        dispatch = sdk_dispatch_start(action)
        if action != "stop" and motion_is_cancelled():
            raise MotionCancelled("motion cancelled before SDK command")
        if action == "stop":
            errors = []
            for method, value in ((g.stop, None), (g.move_x, 0), (g.move_y, 0), (g.turn, 0)):
                try:
                    method() if value is None else method(value)
                except Exception as exc:
                    errors.append(repr(exc))
            if errors:
                raise RuntimeError("SDK stop/axis neutralization failed: " + "; ".join(errors))
        elif action in ("forward", "back"):
            sdk_dispatch_write(dispatch)
            sdk_apply_motion_profile(g)
            g.move_y(0)
            g.turn(0)
            getattr(g, action)(step)
        elif action in ("left", "right"):
            sdk_dispatch_write(dispatch)
            sdk_apply_motion_profile(g)
            g.move_x(0)
            g.turn(0)
            getattr(g, action)(step)
        elif action in ("turnleft", "turnright"):
            sdk_dispatch_write(dispatch)
            sdk_apply_motion_profile(g)
            g.move_x(0)
            g.move_y(0)
            getattr(g, action)(step)
        else:
            raise ValueError(f"unknown sdk action {action!r}")
        with state_lock:
            was_moving = bool(state.get("moving"))
            now = time.time()
            state["last_command"] = "sdk:" + action
            state["last_command_at"] = now
            state["moving"] = action != "stop"
            if action != "stop" or was_moving:
                state["last_motion_at"] = now
    remember("sdk_send", action=action, step=step)


def sdk_curve(direction, forward_step=20, yaw_step=30):
    """Combine independent VX and VYAW registers for a fluent walking arc."""
    if state["posture"] != "standing":
        raise MotionBusy("locomotion refused while sitting")
    direction = str(direction).lower()
    if direction not in ("left", "right"):
        raise ValueError("curve direction must be left or right")
    g = sdk_init()
    with sdk_io_lock:
        dispatch = sdk_dispatch_start("curve" + direction)
        if motion_is_cancelled():
            raise MotionCancelled("motion cancelled before SDK curve")
        sdk_dispatch_write(dispatch)
        sdk_apply_motion_profile(g)
        g.move_x(abs(int(forward_step)))
        signed_yaw = abs(int(yaw_step)) if direction == "left" else -abs(int(yaw_step))
        g.turn(signed_yaw)
        now = time.time()
        with state_lock:
            state["last_command"] = "sdk:curve_" + direction
            state["last_command_at"] = now
            state["last_motion_at"] = now
            state["moving"] = True
    remember("sdk_curve", direction=direction, forward_step=forward_step, yaw_step=signed_yaw)


def sdk_straighten():
    """Clear yaw velocity while preserving the active forward gait."""
    if state["posture"] != "standing":
        raise MotionBusy("locomotion refused while sitting")
    g = sdk_init()
    with sdk_io_lock:
        dispatch = sdk_dispatch_start("forward")
        if motion_is_cancelled():
            raise MotionCancelled("motion cancelled before SDK straighten")
        sdk_dispatch_write(dispatch)
        g.turn(0)
        now = time.time()
        with state_lock:
            state["last_command"] = "sdk:forward"
            state["last_command_at"] = now
            state["last_motion_at"] = now
            state["moving"] = True
    remember("sdk_straighten")


def resolve_trick(name=None, action_id=None):
    key = None
    if action_id is not None:
        key = str(int(action_id))
    elif name is not None:
        key = str(name).strip().lower().replace("-", "_").replace(" ", "_")
    if not key:
        raise ValueError("provide trick name or action id")
    mapped = TRICK_ALIASES.get(key)
    if mapped:
        meta = dict(TRICK_ACTIONS[mapped])
        meta["name"] = mapped
        return meta
    if key.isdigit():
        raw_id = int(key)
        if raw_id <= 0 or raw_id > 255:
            raise ValueError("raw action id must be in 1..255")
        return {"name": f"raw_{raw_id}", "id": raw_id, "label": f"Raw SDK action {raw_id}", "duration_s": TRICK_SETTLE_S, "safe_for_fair": False, "aliases": []}
    raise ValueError(f"unknown trick {key!r}; use /actions")


def truthy(value):
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def strict_bool(value, field="value"):
    if isinstance(value, bool):
        return value
    if isinstance(value, int) and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in ("1", "true", "yes", "on"):
            return True
        if normalized in ("0", "false", "no", "off"):
            return False
    raise ValueError(f"{field} must be a boolean")


def tricks_payload():
    items = []
    for name, meta in sorted(TRICK_ACTIONS.items(), key=lambda kv: kv[1]["id"]):
        item = dict(meta)
        item["name"] = name
        items.append(item)
    return {"actions": items, "aliases": dict(sorted(TRICK_ALIASES.items())), "raw_action_ids_supported": True}


def sdk_trick(name=None, action_id=None, dry_run=False, settle_s=None):
    trick = resolve_trick(name=name, action_id=action_id)
    settle_s = trick.get("duration_s", TRICK_SETTLE_S) if settle_s is None else float(settle_s)
    settle_s = max(0.0, min(settle_s, 8.0))
    if dry_run:
        remember("sdk_trick_dry_run", trick=trick)
        return {"ok": True, "dry_run": True, "trick": trick}
    if state["posture"] != "standing" and getattr(motion_context, "lease", None) is not _active_motion_lease:
        raise MotionBusy("gesture refused while sitting; use /posture stand")
    if state["posture"] != "standing" and getattr(_active_motion_lease, "source", None) != "posture":
        raise MotionBusy("gesture refused while sitting; use /posture stand")
    with motion_lock:
        g = sdk_init()
        completed = False
        error = None
        try:
            with sdk_io_lock:
                if motion_is_cancelled():
                    return {"ok": False, "dry_run": False, "reason": "motion_cancelled", "trick": trick}
                with state_lock:
                    state["last_command"] = "sdk_action:" + trick["name"]
                    state["last_command_at"] = time.time()
                    state["moving"] = True
                    state["last_error"] = None
                remember("sdk_trick_start", trick=trick)
                g.action(int(trick["id"]))
            completed = wait_motion(settle_s) if settle_s else not motion_is_cancelled()
        except Exception as exc:
            error = repr(exc)
            with state_lock:
                state["last_error"] = error
        finally:
            if not completed:
                stop_burst(3)
            # Vendor actions can alter persistent gait and posture registers.
            # The next locomotion command must restore the known profile.
            sdk_mark_profile_dirty()
            with state_lock:
                state["moving"] = False
            remember("sdk_trick_done", trick=trick, settle_s=settle_s, cancelled=not completed, error=error)
    reason = None if completed else ("gesture_exception" if error else "motion_cancelled")
    return {"ok": completed, "dry_run": False, "reason": reason, "error": error, "trick": trick, "settle_s": settle_s}


def app_curve(direction, forward_step=10):
    if state["posture"] != "standing":
        raise MotionBusy("locomotion refused while sitting")
    direction = str(direction).lower()
    if direction not in ("left", "right"):
        raise ValueError("curve direction must be left or right")
    magnitude = app_joystick_percent(forward_step)
    with app_transition_lock:
        app_transaction("curve" + direction, [
            (pkt(0x0F, [0x01]), 0.025),
            (pkt(0x11, [0x00, magnitude]), 0.025),
            (pkt(0x12, [0x05 if direction == "left" else 0x06]), 0),
        ])


def app_straighten(forward_step=10):
    """Release retained app registers, then restart straight translation."""
    if state["posture"] != "standing":
        raise MotionBusy("locomotion refused while sitting")
    with app_transition_lock:
        app_send("stop")
        if motion_is_cancelled():
            remember("app_straighten_cancelled", forward_step=int(forward_step))
            return False
        app_send("forward", step=forward_step)
    remember("app_straighten", forward_step=int(forward_step))
    return True


def motor_send(action: str, step=None):
    if MOTOR_BACKEND == "sdk":
        return sdk_send(action, step=step)
    return app_send(action, step=step)


def _bump_stop_seq():
    global _last_stop_seq
    with state_lock:
        _last_stop_seq += 1


def observed_stop_burst(n, *, extra=(), owner=None):
    """Associate observations with the existing STOP, without borrowing authority."""
    previous = getattr(motion_context, "stop_observation", ())
    motion_context.stop_observation = (*owned_stop_provenance(owner), *extra)
    try:
        return stop_burst(n)
    finally:
        motion_context.stop_observation = previous


def stop_burst(n=3, *, app_startup_only=False):
    if app_startup_only and MOTOR_BACKEND != "app":
        raise ValueError("app startup STOP requires the app backend")
    lease = getattr(motion_context, "lease", None)
    if lease is not None and active_motion_lease() is not lease:
        return "stop_ownership_lost"
    _bump_stop_seq()  # Includes direct watchdog/cleanup stop paths.
    started = time.monotonic()
    pending = []
    for record in (*owned_stop_provenance(lease), *getattr(motion_context, "stop_observation", ())):
        timing = record["timing"]
        if timing["stop_started_s"] is None and timing["stop_decision_s"] <= started:
            timing["stop_started_s"] = started
            pending.append(record)

    def mark_first_attempt():
        if pending and pending[0]["timing"]["stop_first_attempt_s"] is None:
            at = time.monotonic()
            for record in pending:
                record["timing"]["stop_first_attempt_s"] = at

    sdk_errors = []
    sdk_ok = False
    app_errors = []
    app_ok = False
    primary = MOTOR_BACKEND
    if primary == "app":
        for _ in range(n):
            try:
                mark_first_attempt()
                app_send("stop")
                app_ok = True
            except Exception as e:
                app_errors.append(repr(e))
            time.sleep(0.06)
        # Explicit emergency fallback only after the active backend fails.
        if not app_ok and not app_startup_only and (lease is None or active_motion_lease() is lease):
            with sdk_io_lock:
                for _ in range(n):
                    try:
                        sdk_send("stop")
                        sdk_ok = True
                    except Exception as e:
                        sdk_errors.append(repr(e))
                    time.sleep(0.06)
    else:
        with sdk_io_lock:
            for _ in range(n):
                try:
                    mark_first_attempt()
                    sdk_send("stop")
                    sdk_ok = True
                except Exception as e:
                    sdk_errors.append(repr(e))
                time.sleep(0.06)
        # Explicit emergency fallback only after the active backend fails.
        if not sdk_ok:
            for _ in range(n):
                try:
                    app_send("stop")
                    app_ok = True
                except Exception as e:
                    app_errors.append(repr(e))
                time.sleep(0.06)

    stopped = (app_ok or sdk_ok)
    errors = (app_errors + sdk_errors) if primary == "app" else (sdk_errors + app_errors)
    err = None if stopped else (errors[-1] if errors else f"{primary}_stop_not_confirmed")
    with state_lock:
        state["moving"] = False
        if primary == "app" and app_ok and state.get("startup_app_stop_confirmed") is False:
            state["startup_app_stop_confirmed"] = True
        if err:
            state["last_error"] = err
    completed = time.monotonic()
    for record in pending:
        record["timing"]["stop_completed_s"] = completed
        record["stop_error"] = err
        remember("stop_provenance", provenance=record)
    remember("stop_burst", n=n, error=err, primary_backend=primary,
             app_error=app_errors[-1] if app_errors else None,
             app_ok=app_ok, sdk_ok=sdk_ok)
    return err


def request_stop(source="api", n=3):
    """Cancel the active lease and fence admission until this STOP's I/O finishes."""
    global _last_stop_seq, _idle_gesture_preflight, _stop_in_progress
    with motion_owner_lock:
        _stop_in_progress += 1
        _idle_gesture_preflight = None
        lease = _active_motion_lease
        if lease is not None:
            if lease.stop_source is None:
                lease.stop_source = source
            lease.cancel_event.set()
    try:
        with state_lock:
            state["motion_cancelled"] = True
            _last_stop_seq += 1  # Latch before any stop I/O; never revive old handshakes.
        if lease is not None:
            capture_stop_decision(str(source), None, lease=lease, kind="cancel")
        remember("motion_cancel_requested", source=str(source), lease_id=None if lease is None else lease.lease_id)
        return observed_stop_burst(n, owner=lease)
    finally:
        with motion_owner_lock:
            _stop_in_progress -= 1
            _idle_gesture_preflight = None  # No pre-STOP token survives I/O or overlap.


def sector_min_beam(msg, deg_a, deg_b):
    nearest = None
    angle = msg.angle_min
    inc = msg.angle_increment
    for i, r in enumerate(msg.ranges):
        d = math.degrees(angle)
        while d <= -180:
            d += 360
        while d > 180:
            d -= 360
        inside = (deg_a <= d <= deg_b) if deg_a <= deg_b else (d >= deg_a or d <= deg_b)
        if inside:
            r = float(r)
            if math.isfinite(r) and r > 0.03 and (nearest is None or r < nearest):
                nearest, index, bearing = r, i, d
        angle += inc
    return None if nearest is None else {"index": index, "angle_deg": bearing, "range_m": nearest}


def header_stamp_ns(header):
    stamp = getattr(header, "stamp", None)
    sec, ns = getattr(stamp, "sec", None), getattr(stamp, "nanosec", None)
    if isinstance(sec, int) and isinstance(ns, int) and sec >= 0 and 0 <= ns < 10**9:
        return sec * 10**9 + ns or None
    return None


def scan_callback(msg):
    received_at = time.monotonic()
    header = getattr(msg, "header", None)
    beams = {
        "front": sector_min_beam(msg, -20, 20),
        "front_left": sector_min_beam(msg, 20, 65),
        "front_right": sector_min_beam(msg, -65, -20),
        "left": sector_min_beam(msg, 65, 115),
        "right": sector_min_beam(msg, -115, -65),
        "rear": sector_min_beam(msg, 150, -150),
    }
    sectors = {name: None if beam is None else beam["range_m"] for name, beam in beams.items()}
    scan = {"stamp_ros_ns": header_stamp_ns(header), "received_monotonic_s": received_at,
            "frame_id": getattr(header, "frame_id", None), "sector_min_beams": beams}
    with state_lock:
        state["scan_seen"] = True
        state["scan_at"] = time.time()
        state["scan_count"] += 1
        state["sectors"] = sectors
        state["scan_provenance"] = {**scan, "scan_id": state["scan_count"]}
        # Store a compact downsampled scan for occupancy mapping. Angles are robot-frame radians.
        ranges = []
        angle = float(msg.angle_min)
        inc = float(msg.angle_increment)
        step = max(1, int(len(msg.ranges) / 720))
        for i in range(0, len(msg.ranges), step):
            r = float(msg.ranges[i])
            if math.isfinite(r) and 0.04 <= r <= float(msg.range_max):
                ranges.append([round(angle + inc * i, 5), round(r, 3)])
        global last_scan
        last_scan = {"at": state["scan_at"], "ranges": ranges, "range_max": float(msg.range_max)}


def quaternion_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def guard_slam_pose(accepted, stationary_anchor, raw, moving):
    """Reject physically impossible Cartographer drift without hiding raw TF."""
    raw = tuple(map(float, raw))
    if accepted is None:
        return raw, raw, True, "initialized"
    accepted = tuple(map(float, accepted))
    if moving:
        distance = math.hypot(raw[0] - accepted[0], raw[1] - accepted[1])
        yaw_delta = abs(norm_angle(raw[2] - accepted[2]))
        if distance > 0.50 or yaw_delta > 0.90:
            return accepted, None, False, "impossible_moving_jump"
        return raw, None, True, "moving_update"
    anchor = accepted if stationary_anchor is None else tuple(map(float, stationary_anchor))
    distance = math.hypot(raw[0] - anchor[0], raw[1] - anchor[1])
    yaw_delta = abs(norm_angle(raw[2] - anchor[2]))
    if distance > 0.12 or yaw_delta > 0.18:
        return accepted, anchor, False, "stationary_drift"
    return raw, anchor, True, "stationary_jitter"


MAX_SLAM_MAP_CELLS = 1_000_000  # Bound map work on the safety-scan ROS executor.

def submap_callback(msg):
    """Observe real Cartographer placements; never infer revision from /map ticks."""
    global _map_epoch, _trajectory_ids, _submap_versions
    try:
        submaps = {}
        versions = {}
        trajectories = set()
        for item in msg.submap:
            trajectory = int(item.trajectory_id)
            index = int(item.submap_index)
            if trajectory < 0 or index < 0:
                raise ValueError("negative submap identity")
            trajectories.add(trajectory)
            p, q = item.pose.position, item.pose.orientation
            key = f"{trajectory}:{index}"
            if key in submaps:
                raise ValueError("duplicate submap")
            versions[key] = int(item.submap_version)
            submaps[key] = (float(p.x), float(p.y),
                            quaternion_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w)),
                            int(item.submap_version))
        if not submaps:
            raise ValueError("empty submap list")
        with state_lock:
            if ((_trajectory_ids and not trajectories <= _trajectory_ids)
                    or any(key in _submap_versions and version < _submap_versions[key]
                           for key, version in versions.items())):
                _map_epoch += 1
            _trajectory_ids = frozenset(trajectories)
            _submap_versions = versions
            revision, status = map_revisions.observe(submaps, boot_id=BOOT_ID,
                                                      map_epoch=_map_epoch, healthy=True)
            slam = dict(state.get("slam") or {})
            slam.update(map_epoch=_map_epoch, map_revision=revision,
                        map_revision_status=status, submap_error=None)
            state["slam"] = slam
        return True
    except Exception as exc:
        with state_lock:
            map_revisions.observe({}, boot_id=BOOT_ID, map_epoch=_map_epoch, healthy=False)
            slam = dict(state.get("slam") or {})
            slam.update(map_epoch=_map_epoch, map_revision=None,
                        map_revision_status="unknown", submap_error=repr(exc))
            state["slam"] = slam
        return False


def occupancy_callback(msg):
    """Publish a validated map atomically; False permanently sheds a bad feed.

    An expanding map can have tens of millions of cells. Even a malformed small
    header must never leave a previously valid map authoritative or kill the
    shared ROS executor. A bridge restart is required to rearm a shed feed.
    """
    global slam_grid, _map_snapshot_sequence
    width = height = 0
    reason = None
    frame_id = "map"
    try:
        width, height = int(msg.info.width), int(msg.info.height)
        cells = width * height
        if width <= 0 or height <= 0 or cells > MAX_SLAM_MAP_CELLS or len(msg.data) != cells:
            reason = "invalid_dimensions_or_data_length"
        else:
            origin = msg.info.origin
            q = origin.orientation
            resolution = float(msg.info.resolution)
            ox, oy = float(origin.position.x), float(origin.position.y)
            quaternion = tuple(float(v) for v in (q.x, q.y, q.z, q.w))
            if not all(math.isfinite(v) for v in (resolution, ox, oy, *quaternion)) or resolution <= 0:
                reason = "invalid_map_geometry"
            else:
                data = list(msg.data)
                grid = FrontierGrid(width, height, resolution, ox, oy, data,
                                    origin_yaw=quaternion_to_yaw(*quaternion))
                known = sum(1 for value in data if int(value) >= 0)
                occupied = sum(1 for value in data if int(value) >= 50)
                frame_id = str(getattr(msg.header, "frame_id", "") or "map")
    except Exception as exc:  # A malformed ROS payload must not kill the scan executor.
        reason = "invalid_map_payload:" + type(exc).__name__
    if reason is not None:
        with state_lock:
            slam_grid = None
            slam = dict(state.get("slam") or {})
            slam.update({"map_at": None, "map_age_s": None, "map_width": width,
                         "map_height": height, "known_cells": 0, "occupied_cells": 0,
                         "map_snapshot_id": None,
                         "map_rejected": reason})
            state["slam"] = slam
        return False
    now = time.time()
    with state_lock:
        slam_grid = grid
        _map_snapshot_sequence += 1
        slam = dict(state.get("slam") or {})
        slam.update({"map_at": now, "map_age_s": 0.0,
                     "map_snapshot_id": f"grid-{_map_snapshot_sequence}",
                     "frame_id": frame_id,
                     "map_width": width, "map_height": height,
                     "resolution_m": resolution, "known_cells": known,
                     "occupied_cells": occupied, "map_rejected": None})
        state["slam"] = slam
    return True


def receive_ros_map(node, msg):
    if getattr(node, "map_feed_shed", False):
        return
    if not occupancy_callback(msg) and node.map_subscription is not None:
        node.map_feed_shed = True
        subscription = node.map_subscription
        node.map_subscription = None
        try:
            node.destroy_subscription(subscription)
            node.get_logger().error("Invalid/oversized map; unsubscribed to protect safety scan callbacks")
        except Exception as exc:
            with state_lock:
                state["last_error"] = "map unsubscribe failed: " + repr(exc)
            node.get_logger().error("Invalid map and unsubscribe failed; motion remains gated")


def ros_thread():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import OccupancyGrid
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
    except Exception as e:
        with state_lock:
            state["last_error"] = "rclpy import failed: " + repr(e)
        return

    try:
        from cartographer_ros_msgs.msg import SubmapList
    except Exception as exc:
        SubmapList = None
        with state_lock:
            slam = dict(state.get("slam") or {})
            slam["submap_error"] = repr(exc)
            state["slam"] = slam

    class ScanNode(Node):
        def __init__(self):
            super().__init__("beep_bridge_scan")
            self.create_subscription(LaserScan, "/scan", scan_callback, 10)
            self.map_feed_shed = False
            self.map_subscription = self.create_subscription(OccupancyGrid, "/map", self.receive_map, 1)
            if SubmapList is not None:
                self.create_subscription(SubmapList, "/submap_list", submap_callback, 10)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.accepted_slam_pose = None
            self.stationary_anchor = None
            self.create_timer(0.20, self.update_slam_pose)

        def receive_map(self, msg):
            receive_ros_map(self, msg)

        def update_slam_pose(self):
            now = time.time()
            try:
                transform = self.tf_buffer.lookup_transform("map", "base_link", Time())
                t = transform.transform.translation
                q = transform.transform.rotation
                yaw = quaternion_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
                raw_pose = (float(t.x), float(t.y), yaw)
                pose_stamp_ns = header_stamp_ns(getattr(transform, "header", None))
                with state_lock:
                    last_motion_at = state.get("last_motion_at")
                    moving_or_settling = bool(state.get("moving")) or bool(
                        last_motion_at and now - float(last_motion_at) <= 2.0
                    )
                    accepted, anchor, pose_valid, guard_reason = guard_slam_pose(
                        self.accepted_slam_pose,
                        self.stationary_anchor,
                        raw_pose,
                        moving_or_settling,
                    )
                    self.accepted_slam_pose = accepted
                    self.stationary_anchor = anchor
                    if pose_valid:
                        state["pose"] = {
                            "x": round(accepted[0], 4),
                            "y": round(accepted[1], 4),
                            "yaw": round(accepted[2], 4),
                            "source": "guarded_cartographer_slam",
                            "stamp_ros_ns": pose_stamp_ns,
                            "accepted_monotonic_s": time.monotonic(),
                            "timestamp_quality": "ros_tf_header" if pose_stamp_ns is not None else "local_acceptance_only",
                            "confidence": 0.90,
                            "scan_match_score": None,
                        }
                    slam = dict(state.get("slam") or {})
                    slam.pop("tf_error", None)
                    rejected = int(slam.get("pose_guard_rejections") or 0) + (0 if pose_valid else 1)
                    slam.update({
                        "active": True,
                        "pose_at": now,
                        "pose_age_s": 0.0,
                        "pose_valid": pose_valid,
                        "pose_guard_reason": guard_reason,
                        "pose_guard_rejections": rejected,
                        "raw_pose": {"x": round(raw_pose[0], 4), "y": round(raw_pose[1], 4), "yaw": round(raw_pose[2], 4)},
                    })
                    state["slam"] = slam
            except Exception as exc:
                with state_lock:
                    slam = dict(state.get("slam") or {})
                    pose_at = slam.get("pose_at")
                    slam["pose_age_s"] = None if not pose_at else round(now - float(pose_at), 3)
                    slam["active"] = bool(pose_at and now - float(pose_at) <= 1.0)
                    slam["tf_error"] = repr(exc)
                    state["slam"] = slam

    try:
        rclpy.init(args=None)
        node = ScanNode()
        rclpy.spin(node)
    except Exception as e:
        with state_lock:
            state["last_error"] = "ros thread failed: " + repr(e)
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass


def _fall_suspected(sectors):
    front, rear = sectors.get("front"), sectors.get("rear")
    missing = any(sectors.get(name) is None for name in
                  ("front", "front_left", "front_right", "left", "right", "rear"))
    return bool(missing and isinstance(front, (int, float)) and
                isinstance(rear, (int, float)) and front < 0.10 and rear < 0.10)


def snapshot(full=False):
    with state_lock:
        out = dict(state)
        out["boot_id"] = BOOT_ID
        out["robot_monotonic_s"] = time.monotonic()
        # Explicit live readback of the existing hard-disabled semantic path.
        # This field does not grant or change execution authority.
        out["semantic_execution_enabled"] = False
        out["uptime_s"] = round(time.time() - state["started_at"], 2)
        out["scan_age_s"] = None if not state.get("scan_at") else round(time.time() - state["scan_at"], 3)
        slam = dict(out.get("slam") or {})
        revision = map_revisions.status()
        slam.update(map_epoch=_map_epoch, map_revision=revision["map_revision"],
                    map_revision_status=revision["status"])
        slam["pose_age_s"] = None if not slam.get("pose_at") else round(time.time() - float(slam["pose_at"]), 3)
        slam["map_age_s"] = None if not slam.get("map_at") else round(time.time() - float(slam["map_at"]), 3)
        pose_age = slam.get("pose_age_s")
        slam["active"] = bool(slam.get("pose_at") and pose_age is not None and float(pose_age) <= 1.0)
        map_age = slam.get("map_age_s")
        map_valid = bool(slam.get("map_at") and map_age is not None and float(map_age) <= 2.5 and
                         int(slam.get("map_width") or 0) > 0 and int(slam.get("map_height") or 0) > 0 and
                         float(slam.get("resolution_m") or 0.0) > 0.0)
        slam["usable"] = bool(slam["active"] and slam.get("pose_valid") is True and map_valid)
        if not slam["active"]:
            slam["usable_reason"] = "pose_missing_or_stale"
        elif slam.get("pose_valid") is not True:
            slam["usable_reason"] = "pose_guard_invalid"
        elif not map_valid:
            slam["usable_reason"] = "map_missing_stale_or_empty"
        else:
            slam["usable_reason"] = "ok"
        out["slam"] = slam
        out["fall_suspected"] = _fall_suspected(out.get("sectors") or {})
        if out["fall_suspected"]:
            out["posture_uncertain"] = True
        if full:
            out["last_run"] = last_run
        elif last_run:
            out["last_run_summary"] = {
                "mode": last_run.get("mode"),
                "reason": last_run.get("reason"),
                "commanded_s": last_run.get("commanded_s"),
                "final_front": (last_run.get("status") or {}).get("sectors", {}).get("front"),
            }
        return out


def front_distance(s=None):
    s = s or snapshot()
    v = s.get("sectors", {}).get("front")
    return None if v is None else float(v)


def scan_ok(s=None):
    s = s or snapshot()
    return bool(s.get("scan_seen")) and (s.get("scan_age_s") is not None) and float(s.get("scan_age_s")) <= SCAN_STALE_S


def sector_values(s, names):
    sectors = (s or {}).get("sectors") or {}
    values = {}
    for name in names:
        value = sectors.get(name)
        if value is None:
            return None
        try:
            value = float(value)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(value) or value <= 0.0:
            return None
        values[name] = value
    return values


def slam_ok(s=None):
    s = s or snapshot()
    return bool((s.get("slam") or {}).get("usable"))


def run_action(action: str, duration: float, step=None):
    if str(action).lower() == "stop":
        err = request_stop("run_action_stop")
        return {"ok": err is None, "reason": "motion_cancelled", "error": err, "action": "stop", "duration": 0.0, "status": snapshot()}
    duration = min(max(float(duration), 0.0), MAX_MOVE_S)
    if str(action).lower() != "stop" and duration <= 0.0:
        raise ValueError("non-stop movement requires a positive bounded duration")
    with motion_lock:
        if str(action).lower() != "stop" and motion_is_cancelled():
            return {"ok": False, "reason": "motion_cancelled", "action": action, "duration": duration, "status": snapshot()}
        motor_send(action, step=step)
        if duration > 0 and str(action).lower() != "stop":
            completed = wait_motion(duration)
            stop_burst()
            if not completed:
                return {"ok": False, "reason": "motion_cancelled", "action": action, "duration": duration, "status": snapshot()}
            update_pose_for_action(action, duration)
            update_map_from_scan(room_map) if room_map is not None else None
        return {"ok": True, "backend": MOTOR_BACKEND, "action": action, "step": SDK_STEP_DEFAULT if step is None else int(step), "duration": duration, "pose": pose_copy(), "map": map_summary(room_map) if room_map is not None else None, "status": snapshot()}


def run_supervised_calibration(action: str, duration: float):
    """Run one bounded translation while the normal full-envelope supervisor remains authoritative."""
    action = str(action).lower()
    aliases = {"back": "backward", "turn_left": "turnleft", "turn_right": "turnright"}
    action = aliases.get(action, action)
    if action not in ("forward", "backward", "left", "right", "turnleft", "turnright", "arcbackleft", "arcbackright"):
        raise ValueError("unsupported supervised calibration action")
    duration = min(max(float(duration), 0.05), 1.2)
    before = snapshot()
    sectors = validated_sector_values(before.get("sectors"))
    if sectors is None:
        return {"ok": False, "reason": "lidar_sector_missing_or_invalid", "action": action, "status": before}
    if action == "forward" and (sectors["front"] < FORWARD_CORRIDOR_M or
                                min(sectors["front_left"], sectors["front_right"]) < FOOTPRINT_DIAGONAL_M or
                                min(sectors["left"], sectors["right"]) < FOOTPRINT_SIDE_M):
        return {"ok": False, "reason": "forward_corridor_blocked", "action": action, "status": before}
    if action == "backward" and (sectors["rear"] < FOOTPRINT_REAR_M or min(sectors["left"], sectors["right"]) < FOOTPRINT_SIDE_M):
        return {"ok": False, "reason": "reverse_envelope_blocked", "action": action, "status": before}
    if action in ("left", "right") and not motion_clearance_ok(action, sectors):
        return {"ok": False, "reason": "lateral_envelope_blocked", "action": action, "status": before}
    if action in ("turnleft", "turnright") and not motion_clearance_ok(action, sectors):
        return {"ok": False, "reason": "turn_envelope_blocked", "action": action, "status": before}
    if action in ("arcbackleft", "arcbackright") and (
            min(sectors.values()) < TURN_SWEEP_M or sectors["rear"] < FOOTPRINT_REAR_M or
            min(sectors["left"], sectors["right"]) < FOOTPRINT_SIDE_M):
        return {"ok": False, "reason": "reverse_arc_envelope_blocked", "action": action, "status": before}
    start_pose = dict(before.get("pose") or {})
    motor_send(action, step=REVERSE_ESCAPE_STEP if action == "backward" else None)
    try:
        supervised = supervise_lidar_motion(action, duration, baseline_sectors=sectors, baseline_pose=start_pose)
    finally:
        stop_burst(3)
    after = snapshot()
    return {"ok": bool(supervised.get("ok")), "reason": supervised.get("reason"), "action": action,
            "duration": duration, "supervision": supervised, "before": before, "status": after}


def setup_camera_mode(*, force=False):
    """One bridge-lifecycle app handshake, retried only after stream failure."""
    global _camera_mode_ready
    with app_io_lock:
        if _camera_mode_ready and not force:
            return True
        try:
            with socket.create_connection((HOST, APP_PORT), timeout=1.2) as ctrl:
                ctrl.settimeout(0.25)
                try:
                    ctrl.recv(256)
                except Exception:
                    pass
                ctrl.sendall(pkt(0x0F, [0x01]))
            _camera_mode_ready = True
            return True
        except Exception as exc:
            _camera_mode_ready = False
            remember("camera_mode_setup_failed", error=repr(exc))
            return False


def _read_camera_stream(timeout, max_bytes):
    deadline = time.time() + timeout
    req = urllib.request.Request(CAMERA_URL, headers={"User-Agent": "beep-bridge/0.3"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        buf = bytearray()
        while time.time() < deadline and len(buf) < max_bytes:
            chunk = r.read(4096)
            if not chunk:
                break
            buf.extend(chunk)
            start = buf.find(b"\xff\xd8")
            end = buf.find(b"\xff\xd9", start + 2) if start >= 0 else -1
            if start >= 0 and end >= 0:
                jpg = bytes(buf[start:end + 2])
                with state_lock:
                    state["last_frame_at"] = time.time()
                    state["last_frame_bytes"] = len(jpg)
                remember("frame", bytes=len(jpg), moving_capture=active_motion_lease() is not None)
                return jpg
    raise TimeoutError("no JPEG frame from MJPEG stream")


def capture_frame(timeout=4.0, max_bytes=1_500_000):
    """Read port 6500 only on the normal path; never send a motor packet."""
    timeout = float(timeout)
    try:
        return _read_camera_stream(timeout, max_bytes)
    except (OSError, TimeoutError):
        # An actual stream failure can mean the vendor server lost camera mode.
        if not setup_camera_mode(force=True):
            raise
        return _read_camera_stream(timeout, max_bytes)



def norm_angle(a):
    while a <= -math.pi:
        a += 2 * math.pi
    while a > math.pi:
        a -= 2 * math.pi
    return a


def pose_copy():
    with state_lock:
        p = dict(state.get("pose") or {})
    return {"x": float(p.get("x", 0.0)), "y": float(p.get("y", 0.0)), "yaw": float(p.get("yaw", 0.0)), "source": p.get("source", "dead_reckoning"), "confidence": float(p.get("confidence", 0.25) or 0.25), "scan_match_score": p.get("scan_match_score")}


def reset_pose(x=0.0, y=0.0, yaw=0.0):
    global scan_match_ref
    with state_lock:
        state["pose"] = {"x": float(x), "y": float(y), "yaw": float(yaw), "source": "dead_reckoning", "confidence": 0.25, "scan_match_score": None}
    scan_match_ref = None
    remember("pose_reset", x=float(x), y=float(y), yaw=float(yaw))


def update_pose_for_action(action, duration):
    """Crude dead reckoning. This is deliberately humble, unlike most robot demos."""
    action = str(action).lower()
    duration = float(duration or 0.0)
    with state_lock:
        slam = dict(state.get("slam") or {})
        slam_at = slam.get("pose_at")
        if state.get("pose", {}).get("source") in ("cartographer_slam", "guarded_cartographer_slam") and slam_at and time.time() - float(slam_at) <= 1.0:
            return
        p = dict(state.get("pose") or {"x": 0.0, "y": 0.0, "yaw": 0.0, "source": "dead_reckoning"})
        x, y, yaw = float(p.get("x", 0.0)), float(p.get("y", 0.0)), float(p.get("yaw", 0.0))
        if action == "forward":
            d = SDK_FORWARD_M_PER_S * duration
            x += math.cos(yaw) * d
            y += math.sin(yaw) * d
        elif action in ("back", "backward"):
            d = SDK_FORWARD_M_PER_S * duration
            x -= math.cos(yaw) * d
            y -= math.sin(yaw) * d
        elif action == "right":
            d = SDK_STRAFE_M_PER_S * duration
            x += math.cos(yaw - math.pi / 2) * d
            y += math.sin(yaw - math.pi / 2) * d
        elif action == "left":
            d = SDK_STRAFE_M_PER_S * duration
            x += math.cos(yaw + math.pi / 2) * d
            y += math.sin(yaw + math.pi / 2) * d
        elif action in ("turnleft", "turn_left", "rotate_left"):
            yaw = norm_angle(yaw + SDK_TURN_RAD_PER_S * duration)
        elif action in ("turnright", "turn_right", "rotate_right"):
            yaw = norm_angle(yaw - SDK_TURN_RAD_PER_S * duration)
        prev_conf = float(p.get("confidence", 0.25) or 0.25)
        state["pose"] = {"x": round(x, 4), "y": round(y, 4), "yaw": round(yaw, 4), "source": "dead_reckoning", "confidence": max(0.10, prev_conf * 0.82), "scan_match_score": p.get("scan_match_score")}


def new_room_map(name="room"):
    n = int(MAP_SIZE_M / MAP_RES_M)
    if n % 2:
        n += 1
    return {
        "version": 1,
        "name": str(name),
        "created_at": time.time(),
        "updated_at": time.time(),
        "resolution_m": MAP_RES_M,
        "size_m": MAP_SIZE_M,
        "width": n,
        "height": n,
        "origin": [-MAP_SIZE_M / 2.0, -MAP_SIZE_M / 2.0],
        "pose_start": pose_copy(),
        "pose": pose_copy(),
        "log_odds": {},
        "path": [],
        "scan_updates": 0,
        "notes": "LiDAR occupancy trace placed with Cartographer pose when SLAM is active; ROS /map remains the authoritative loop-closed map.",
    }


def ensure_room_map(name="room", reset=False):
    global room_map
    if reset or room_map is None:
        MAP_DIR.mkdir(parents=True, exist_ok=True)
        room_map = new_room_map(name)
        with state_lock:
            state["map"] = {"active": True, "updated_at": room_map["updated_at"], "scan_updates": 0, "occupied_cells": 0, "free_cells": 0}
        remember("map_new", name=name)
    return room_map


def world_to_cell(m, x, y):
    ox, oy = m["origin"]
    ix = int((x - ox) / m["resolution_m"])
    iy = int((y - oy) / m["resolution_m"])
    if 0 <= ix < m["width"] and 0 <= iy < m["height"]:
        return ix, iy
    return None


def bresenham(x0, y0, x1, y1):
    dx = abs(x1 - x0); dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    x, y = x0, y0
    while True:
        yield x, y
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy; x += sx
        if e2 <= dx:
            err += dx; y += sy


def add_logodds(m, cell, delta):
    if cell is None:
        return
    key = f"{cell[0]},{cell[1]}"
    m["log_odds"][key] = max(-5.0, min(5.0, float(m["log_odds"].get(key, 0.0)) + float(delta)))



def scan_points(scan=None, max_points=220, max_range=2.5, min_range=0.08):
    scan = scan or last_scan
    if not scan or not scan.get("ranges"):
        return []
    raw = scan.get("ranges") or []
    step = max(1, int(len(raw) / max_points))
    pts = []
    for angle, dist in raw[::step]:
        d = float(dist)
        if min_range <= d <= max_range:
            a = float(angle)
            pts.append((math.cos(a) * d, math.sin(a) * d))
    return pts


def transform_point(pt, pose):
    x, y = pt
    c = math.cos(float(pose.get("yaw", 0.0)))
    ss = math.sin(float(pose.get("yaw", 0.0)))
    return (float(pose.get("x", 0.0)) + c * x - ss * y, float(pose.get("y", 0.0)) + ss * x + c * y)


def transform_points(pts, pose):
    return [transform_point(p, pose) for p in pts]


def nn_score(candidate_world, ref_world, max_pairs=90):
    if not candidate_world or not ref_world:
        return 999.0
    step = max(1, int(len(candidate_world) / max_pairs))
    total = 0.0
    n = 0
    # Brute force is fine here: tiny point clouds, tiny robot, tiny dignity.
    for x, y in candidate_world[::step]:
        best = 0.35
        for rx, ry in ref_world:
            d = (x - rx) * (x - rx) + (y - ry) * (y - ry)
            if d < best * best:
                best = math.sqrt(d)
        total += best
        n += 1
    return total / max(1, n)


def maybe_scan_match_pose():
    """Correct dead-reckoned pose by matching the latest scan to the previous scan.

    This is not Cartographer. It is a small local scan matcher. Its purpose is to
    reduce command/foot-slip drift enough that maps stop looking like modern art.
    """
    global scan_match_ref
    pts = scan_points(max_points=200, max_range=2.2)
    if len(pts) < 35:
        return {"ok": False, "reason": "not_enough_points", "points": len(pts)}
    prior = pose_copy()
    if scan_match_ref is None or len(scan_match_ref.get("world_points", [])) < 35:
        scan_match_ref = {"pose": prior, "robot_points": pts, "world_points": transform_points(pts, prior), "at": time.time()}
        with state_lock:
            state["pose"]["source"] = "dead_reckoning+scan_ref"
            state["pose"]["confidence"] = max(float(state["pose"].get("confidence", 0.25) or 0.25), 0.35)
        return {"ok": True, "reason": "reference_initialized", "points": len(pts), "pose": prior}

    ref = scan_match_ref["world_points"]
    best = None
    # Search around the dead-reckoned prior. Small range by design: avoids snapping
    # to a wrong wall when the room is repetitive.
    yaw_offsets = [-0.24, -0.16, -0.08, 0.0, 0.08, 0.16, 0.24]
    xy_offsets = [-0.08, -0.04, 0.0, 0.04, 0.08]
    for dyaw in yaw_offsets:
        for dx in xy_offsets:
            for dy in xy_offsets:
                cand = {"x": prior["x"] + dx, "y": prior["y"] + dy, "yaw": norm_angle(prior["yaw"] + dyaw)}
                score = nn_score(transform_points(pts, cand), ref)
                if best is None or score < best[0]:
                    best = (score, cand)
    if best is None:
        return {"ok": False, "reason": "no_candidate"}
    score, cand = best
    # Conservative acceptance. If poor, keep odometry but lower confidence.
    if score > 0.22:
        conf = 0.18
        with state_lock:
            state["pose"]["confidence"] = conf
            state["pose"]["scan_match_score"] = round(score, 4)
        scan_match_ref = {"pose": prior, "robot_points": pts, "world_points": transform_points(pts, prior), "at": time.time()}
        return {"ok": False, "reason": "poor_match", "score": round(score, 4), "pose": prior}
    alpha = 0.75 if score < 0.09 else (0.55 if score < 0.14 else 0.35)
    corrected = {
        "x": round(prior["x"] * (1 - alpha) + cand["x"] * alpha, 4),
        "y": round(prior["y"] * (1 - alpha) + cand["y"] * alpha, 4),
        "yaw": round(norm_angle(prior["yaw"] * (1 - alpha) + cand["yaw"] * alpha), 4),
        "source": "dead_reckoning+scan_match",
        "confidence": round(max(0.25, min(0.90, 1.0 - score / 0.24)), 3),
        "scan_match_score": round(score, 4),
    }
    with state_lock:
        state["pose"] = corrected
    scan_match_ref = {"pose": corrected, "robot_points": pts, "world_points": transform_points(pts, corrected), "at": time.time()}
    remember("scan_match", score=round(score, 4), confidence=corrected["confidence"], pose=corrected)
    return {"ok": True, "reason": "corrected", "score": round(score, 4), "pose": corrected}


def local_map_summary():
    pts = scan_points(max_points=360, max_range=2.5)
    if not pts:
        return {"ok": False, "reason": "no_scan"}
    front_clear = min([math.hypot(x, y) for x, y in pts if x > 0 and abs(math.atan2(y, x)) < math.radians(20)] or [None])
    left_clear = min([math.hypot(x, y) for x, y in pts if y > 0 and abs(math.atan2(y, x) - math.pi/2) < math.radians(35)] or [None])
    right_clear = min([math.hypot(x, y) for x, y in pts if y < 0 and abs(math.atan2(y, x) + math.pi/2) < math.radians(35)] or [None])
    return {"ok": True, "points": len(pts), "radius_m": 2.5, "front_clear_m": front_clear, "left_clear_m": left_clear, "right_clear_m": right_clear, "pose": pose_copy()}


def local_map_svg():
    pts = scan_points(max_points=500, max_range=2.5)
    size = 700
    scale = size / 5.0
    cx = cy = size / 2
    dots = []
    # draw robot, heading, safety rings
    rings = []
    for r in [0.25, 0.5, 1.0, 1.5, 2.0]:
        rings.append(f"<circle cx='{cx}' cy='{cy}' r='{r*scale}' fill='none' stroke='#ddd' stroke-width='1'/>")
    for x, y in pts:
        sx = cx + x * scale
        sy = cy - y * scale
        color = '#111' if math.hypot(x, y) < 0.5 else '#444'
        dots.append(f"<circle cx='{sx:.1f}' cy='{sy:.1f}' r='2.2' fill='{color}'/>")
    robot = f"<circle cx='{cx}' cy='{cy}' r='8' fill='red'/><line x1='{cx}' y1='{cy}' x2='{cx+40}' y2='{cy}' stroke='red' stroke-width='3'/>"
    svg = f"<svg xmlns='http://www.w3.org/2000/svg' width='{size}' height='{size}' viewBox='0 0 {size} {size}'><rect width='100%' height='100%' fill='white'/>{''.join(rings)}{''.join(dots)}{robot}<text x='10' y='20' font-size='16'>BEEP local LiDAR map (robot frame)</text></svg>"
    return svg.encode('utf-8')

def update_map_from_scan(m=None, scan_match=True):
    global room_map
    if m is None:
        m = ensure_room_map()
    with state_lock:
        scan = dict(last_scan) if last_scan else None
        pose = dict(state.get("pose") or {})
    if not scan or not scan.get("ranges"):
        return {"ok": False, "reason": "no_scan"}
    match = maybe_scan_match_pose() if scan_match else {"ok": False, "reason": "disabled_for_fast_explore"}
    with state_lock:
        pose = dict(state.get("pose") or {})
    px, py, yaw = float(pose.get("x", 0.0)), float(pose.get("y", 0.0)), float(pose.get("yaw", 0.0))
    start = world_to_cell(m, px, py)
    if start is None:
        return {"ok": False, "reason": "pose_outside_map"}
    updates = 0
    max_use = min(float(scan.get("range_max") or 3.5), MAP_SIZE_M / 2.0)
    for angle, dist in scan["ranges"]:
        dist = min(float(dist), max_use)
        wx = px + math.cos(yaw + float(angle)) * dist
        wy = py + math.sin(yaw + float(angle)) * dist
        end = world_to_cell(m, wx, wy)
        if end is None:
            continue
        cells = list(bresenham(start[0], start[1], end[0], end[1]))
        # Mark free space along the ray, obstacle at endpoint.
        for c in cells[:-1:2]:
            add_logodds(m, c, -0.25)
        add_logodds(m, cells[-1], 0.85)
        updates += 1
    m["updated_at"] = time.time()
    m["pose"] = pose_copy()
    m["path"].append([round(px, 3), round(py, 3), round(yaw, 3), round(time.time(), 3)])
    m["path"] = m["path"][-2000:]
    m["scan_updates"] += 1
    occ = sum(1 for v in m["log_odds"].values() if v > 0.8)
    free = sum(1 for v in m["log_odds"].values() if v < -0.8)
    quality = "high" if float(pose.get("confidence", 0.0) or 0.0) >= 0.65 else ("medium" if float(pose.get("confidence", 0.0) or 0.0) >= 0.35 else "low")
    with state_lock:
        state["map"] = {"active": True, "updated_at": m["updated_at"], "scan_updates": m["scan_updates"], "occupied_cells": occ, "free_cells": free, "quality": quality}
    return {"ok": True, "rays": updates, "occupied_cells": occ, "free_cells": free, "pose": pose_copy(), "scan_match": match, "quality": quality}


def map_summary(m=None):
    m = m or room_map
    if not m:
        return {"active": False, "reason": "no_map"}
    occ = sum(1 for v in m["log_odds"].values() if v > 0.8)
    free = sum(1 for v in m["log_odds"].values() if v < -0.8)
    pose = pose_copy()
    quality = "high" if float(pose.get("confidence", 0.0) or 0.0) >= 0.65 else ("medium" if float(pose.get("confidence", 0.0) or 0.0) >= 0.35 else "low")
    return {"active": True, "name": m.get("name"), "resolution_m": m.get("resolution_m"), "size_m": m.get("size_m"), "width": m.get("width"), "height": m.get("height"), "scan_updates": m.get("scan_updates", 0), "occupied_cells": occ, "free_cells": free, "pose": pose, "quality": quality, "updated_at": m.get("updated_at")}


def save_room_map(name=None):
    m = room_map
    if not m:
        return None
    MAP_DIR.mkdir(parents=True, exist_ok=True)
    safe = ''.join(c if c.isalnum() or c in '-_' else '_' for c in str(name or m.get("name") or "room"))[:60]
    path = MAP_DIR / f"{safe}_{int(time.time())}.json"
    path.write_text(json.dumps(m, sort_keys=True, indent=2))
    remember("map_saved", path=str(path))
    return str(path)


def map_svg(m=None):
    m = m or room_map
    if not m:
        return b"<svg xmlns='http://www.w3.org/2000/svg' width='400' height='400'><text x='20' y='20'>no map</text></svg>"
    w, h = int(m["width"]), int(m["height"])
    scale = max(2, min(6, int(700 / max(w, h))))
    rects = []
    for key, v in m["log_odds"].items():
        if abs(v) < 0.8:
            continue
        ix, iy = map(int, key.split(','))
        color = "#111" if v > 0 else "#e8e8e8"
        rects.append(f"<rect x='{ix*scale}' y='{(h-1-iy)*scale}' width='{scale}' height='{scale}' fill='{color}'/>")
    # path in red
    pts = []
    for x, y, yaw, t in m.get("path", [])[-500:]:
        c = world_to_cell(m, x, y)
        if c:
            pts.append(f"{c[0]*scale},{(h-1-c[1])*scale}")
    path = f"<polyline points='{' '.join(pts)}' fill='none' stroke='red' stroke-width='2'/>" if pts else ""
    svg = f"<svg xmlns='http://www.w3.org/2000/svg' width='{w*scale}' height='{h*scale}' viewBox='0 0 {w*scale} {h*scale}'><rect width='100%' height='100%' fill='white'/>{''.join(rects)}{path}</svg>"
    return svg.encode('utf-8')


def validated_sector_values(sectors):
    required = ("front", "front_left", "front_right", "left", "right", "rear")
    if not isinstance(sectors, dict):
        return None
    values = {}
    for name in required:
        raw = sectors.get(name)
        if raw is None:
            return None
        try:
            value = float(raw)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(value) or value <= 0.0:
            return None
        values[name] = value
    return values


def choose_explore_action(sectors, *, allow_open_rear_backup=True):
    values = validated_sector_values(sectors)
    if values is None:
        return "stop", 0.0, "lidar_sector_missing_or_invalid"
    front, fl, fr = values["front"], values["front_left"], values["front_right"]
    left, right, rear = values["left"], values["right"], values["rear"]
    front_breach = front < FOOTPRINT_FRONT_M or min(fl, fr) < FOOTPRINT_DIAGONAL_M
    body_sides_clear = min(left, right) >= FOOTPRINT_SIDE_M
    rear_escape_clear = rear >= FOOTPRINT_REAR_M and body_sides_clear
    sweep_min = min(front, fl, fr, left, right, rear)

    # A roomy rear is a genuine escape route even before the front reaches its
    # collision floor. Require extra admission room; the packet and continuous
    # reverse guards still enforce the rear/side envelope and heading/progress.
    if (allow_open_rear_backup and
            (front < FORWARD_CORRIDOR_M or min(fl, fr) < EARLY_DIAGONAL_TURN_M) and
            rear >= max(0.90, FOOTPRINT_REAR_M) and
            min(left, right) >= max(SIDE_STEER_M, FOOTPRINT_SIDE_M) and
            motion_clearance_ok("back", values)):
        return "back", REVERSE_ESCAPE_MAX_S, "open_rear_backup_before_pivot"

    # An in-place pivot must precede a narrowing forward curve, not rescue it
    # at the hard floor. Require room on the destination side and the entire
    # measured sweep, including the side opposite the intended turn.
    if (front >= FORWARD_CORRIDOR_M and
            FOOTPRINT_DIAGONAL_M <= min(fl, fr) < EARLY_DIAGONAL_TURN_M and
            sweep_min >= RECOVERY_TURN_START_M):
        turn = "turnright" if fl < fr else "turnleft"
        destination = min(right, fr) if turn == "turnright" else min(left, fl)
        if destination >= SIDE_STEER_M and motion_clearance_ok(turn, values):
            return turn, 0.30, "early_diagonal_avoidance_" + ("right" if turn == "turnright" else "left")
        return "stop", 0.0, "early_diagonal_turn_space_missing"

    if front_breach:
        # Once a diagonal has crossed the ordinary forward floor, retain the
        # separate recovery-turn margin only if the escape side is open.
        if min(fl, fr) < FOOTPRINT_DIAGONAL_M and sweep_min >= RECOVERY_TURN_START_M:
            turn = "turnright" if fl < fr else "turnleft"
            destination = min(right, fr) if turn == "turnright" else min(left, fl)
            if destination >= SIDE_STEER_M and motion_clearance_ok(turn, values):
                return turn, 0.30, "front_diagonal_recovery_" + ("right" if turn == "turnright" else "left")
            return "stop", 0.0, "front_diagonal_recovery_space_missing"
        if sweep_min >= TURN_START_CLEARANCE_M:
            if max(left, fl) >= max(right, fr):
                return "turnleft", 0.30, "front_breach_sweep_left"
            return "turnright", 0.30, "front_breach_sweep_right"
        if sweep_min >= TURN_SWEEP_M:
            return "stop", 0.0, "turn_start_margin_not_met"
        if motion_clearance_ok("right", values):
            return "right", 0.35, "bounded_lateral_turn_setup"
        if rear_escape_clear:
            return "back", REVERSE_ESCAPE_MAX_S, "front_footprint_breach_backoff"
        return "stop", 0.0, "footprint_boxed_in_stop"
    if min(left, right) < FOOTPRINT_SIDE_M:
        return "stop", 0.0, "side_footprint_breach_stop"
    if (front >= FORWARD_CORRIDOR_M and fl >= FOOTPRINT_DIAGONAL_M and
            fr >= FOOTPRINT_DIAGONAL_M):
        return "forward", 0.50, "full_body_corridor_clear"

    sweep_clear = sweep_min >= TURN_START_CLEARANCE_M
    if sweep_clear:
        if max(left, fl) >= max(right, fr):
            return "turnleft", 0.30, "footprint_sweep_left"
        return "turnright", 0.30, "footprint_sweep_right"
    if sweep_min >= TURN_SWEEP_M:
        return "stop", 0.0, "turn_start_margin_not_met"
    if rear_escape_clear:
        return "back", REVERSE_ESCAPE_MAX_S, "turn_sweep_blocked_backoff"
    return "stop", 0.0, "footprint_boxed_in_stop"


def turn_after_stopped_backoff(supervised, status):
    """Permit one reassessed turn after selected backoff endings, never a blind retry."""
    if str(supervised.get("reason")) not in (
            "reverse_clearance_gain_not_reached", "heading_drift_during_backoff",
            "front_clearance_worsening_during_backoff"):
        return None
    if (motion_is_cancelled() or status.get("fall_suspected") or
            status.get("moving") is not False or not scan_ok(status) or not slam_ok(status)):
        return None
    sectors = validated_sector_values(status.get("sectors"))
    if sectors is None or min(sectors.values()) < TURN_START_CLEARANCE_M:
        return None
    return ("turnleft" if max(sectors["left"], sectors["front_left"]) >=
            max(sectors["right"], sectors["front_right"]) else "turnright")


def escape_made_progress(action, before, after, before_pose=None, after_pose=None):
    """Require measured geometric improvement before allowing another escape."""
    before_values = validated_sector_values(before)
    after_values = validated_sector_values(after)
    if before_values is None or after_values is None:
        return False
    if action in ("back", "backward"):
        if (after_values["rear"] < FOOTPRINT_REAR_M or
                min(after_values["left"], after_values["right"]) < FOOTPRINT_SIDE_M):
            return False
        before_front = sum(before_values[name] for name in ("front", "front_left", "front_right")) / 3.0
        after_front = sum(after_values[name] for name in ("front", "front_left", "front_right")) / 3.0
        return after_front - before_front >= ESCAPE_CLEARANCE_GAIN_M
    if action in ("turnleft", "turnright"):
        if not before_pose or not after_pose or before_pose.get("yaw") is None or after_pose.get("yaw") is None:
            return False
        yaw_change = abs(norm_angle(float(after_pose["yaw"]) - float(before_pose["yaw"])))
        sweep = min(after_values[name] for name in ("front", "front_left", "front_right", "left", "right", "rear"))
        return yaw_change >= math.radians(15.0) and sweep >= TURN_SWEEP_M
    if action == "right":
        before_front = sum(before_values[name] for name in ("front", "front_left", "front_right")) / 3.0
        after_front = sum(after_values[name] for name in ("front", "front_left", "front_right")) / 3.0
        return (after_values["left"] - before_values["left"] >= 0.008 and
                motion_clearance_ok("right", after_values) and after_front >= before_front - 0.02)
    return False


def turn_window_stalled(elapsed_s, progress_delta_rad):
    return (float(elapsed_s) >= TURN_PROGRESS_WINDOW_S and
            float(progress_delta_rad) < TURN_PROGRESS_MIN_RAD)


def turn_failure_reassessment(action, turn_result, status):
    """Offer an opposite turn only after a stopped, fresh, fully clear scan.

    Never reinterpret cancellation, sensor loss, fall, or clearance breach as
    ordinary gait slip. The caller owns the consecutive-recovery budget.
    """
    reason = str(turn_result.get("reason", ""))
    recoverable = (reason in ("max_duration", "turn_timeout", "turn_no_progress") or
                   reason.startswith(("wrong_direction:", "turn_no_progress_in_window:",
                                      "settled_turn_below_minimum:")))
    if not recoverable or action not in ("turnleft", "turnright"):
        return None
    if (motion_is_cancelled() or status.get("moving") is not False or
            status.get("fall_suspected") or not scan_ok(status) or not slam_ok(status)):
        return None
    sec = validated_sector_values(status.get("sectors") or {})
    if sec is None or min(sec.values()) < TURN_START_CLEARANCE_M:
        return None
    return "turnright" if action == "turnleft" else "turnleft"


def explore_step_for(action):
    if action == "forward":
        return 20
    if action in ("back", "backward"):
        return REVERSE_ESCAPE_STEP
    if action in ("left", "right"):
        return 5
    if action in ("turnleft", "turnright"):
        return 30
    return SDK_STEP_DEFAULT


def explore_room(name="room", max_duration=30.0, reset_map=False, save=True, rotate_scan=True):
    global active_explore, last_run
    max_duration = min(max(float(max_duration), 0.0), 180.0)
    started = time.time()
    trace = []
    last_escape_action = None
    consecutive_escape_actions = 0
    forced_turn_action = None
    consecutive_backoff_turn_handoffs = 0
    m = ensure_room_map(name=name, reset=reset_map)
    active_explore = {"active": True, "started_at": started, "name": name}
    reason = "max_duration"
    with motion_lock:
        try:
            s0 = snapshot()
            if not scan_ok(s0):
                reason = "scan_stale_or_missing_before_start"
                return {"ok": False, "mode": "explore_room", "reason": reason, "status": s0, "map": map_summary(m), "trace_tail": []}
            if not (s0.get("slam") or {}).get("active"):
                reason = "slam_pose_unavailable_before_start"
                return {"ok": False, "mode": "explore_room", "reason": reason, "status": s0, "map": map_summary(m), "trace_tail": []}
            update_map_from_scan(m, scan_match=False)
            if rotate_scan and not motion_is_cancelled() and time.time() - started < max_duration:
                before_state = snapshot()
                before_sectors = sector_values(
                    before_state, ("front", "front_left", "front_right", "left", "right", "rear"))
                if before_sectors is None or min(before_sectors.values()) < TURN_START_CLEARANCE_M:
                    reason = "rotation_sweep_clearance_rejected"
                else:
                    remaining = max_duration - (time.time() - started)
                    if remaining < 1.0:
                        reason = "max_duration"
                    else:
                        # One continuous 120-degree scan turn replaces six short
                        # pivot bursts; sensors remain live throughout the turn.
                        supervised = guarded_slam_turn(
                            turn="left", degrees=120.0, max_duration=min(8.0, remaining),
                            tolerance_degrees=5.0, step=30)
                        after_state = snapshot()
                        trace.append({"phase": "rotate_scan", "target_degrees": 120.0,
                                      "measured_degrees": supervised.get("measured_settled_degrees"),
                                      "supervisor_reason": supervised["reason"],
                                      "progress": bool(supervised.get("ok")),
                                      "sectors_before": before_sectors,
                                      "sectors_after": after_state.get("sectors") or {}})
                        if not supervised.get("ok"):
                            reason = str(supervised.get("reason"))
                        else:
                            update_map_from_scan(m, scan_match=False)
            while reason == "max_duration" and time.time() - started < max_duration:
                if motion_is_cancelled():
                    reason = "motion_cancelled"
                    break
                st = snapshot()
                if not scan_ok(st):
                    reason = "scan_stale_or_missing"
                    break
                sec = st.get("sectors", {})
                action, dur, why = choose_explore_action(sec)
                if forced_turn_action is not None:
                    action, dur, why = forced_turn_action, 2.0, "reassess_after_stopped_backoff"
                    forced_turn_action = None
                if action == "stop":
                    reason = why
                    trace.append({"action": "stop", "why": why, "sectors": sec})
                    break
                if action == "forward":
                    last_escape_action = None
                    consecutive_escape_actions = 0
                elif action == last_escape_action:
                    consecutive_escape_actions += 1
                else:
                    last_escape_action = action
                    consecutive_escape_actions = 1
                if action != "forward" and consecutive_escape_actions > 2:
                    reason = "repeated_escape_action_stop"
                    trace.append({"action": "stop", "why": reason,
                                  "attempted_action": action, "sectors": sec})
                    break
                step = explore_step_for(action)
                before_pose = pose_copy()
                if action in ("turnleft", "turnright"):
                    remaining = max_duration - (time.time() - started)
                    if remaining < 1.0:
                        reason = "max_duration"
                        break
                    supervised = guarded_slam_turn(
                        turn="left" if action == "turnleft" else "right",
                        degrees=20.0, max_duration=min(2.0, remaining), step=step)
                elif action in ("back", "backward"):
                    supervised = continuous_reverse_escape(sec, before_pose)
                else:
                    motor_send(action, step=step)
                    supervised = supervise_lidar_motion(
                        action, dur, baseline_sectors=sec, baseline_pose=before_pose,
                        stop_on_front_gain_m=ESCAPE_CLEARANCE_GAIN_M if action in ("back", "backward") else None)
                    stop_burst(2)
                after_state = snapshot()
                after_sectors = after_state.get("sectors") or {}
                after_pose = pose_copy()
                progress = (action == "forward" or
                            (action in ("turnleft", "turnright") and bool(supervised["ok"])) or
                            (bool(supervised["ok"]) and (
                                supervised.get("reason") == "reverse_clearance_gain_reached" or
                                supervised.get("recovery_action") == "turn" or
                                escape_made_progress(action, sec, after_sectors, before_pose, after_pose))))
                trace.append({"action": action, "step": step,
                              "duration": round(float(supervised.get("elapsed_s", 0.0)), 2), "why": why,
                              "sectors_before": sec, "sectors_after": after_sectors,
                              "progress": progress, "supervisor_reason": supervised["reason"],
                              "recovery_attempts": supervised.get("attempts")})
                if not supervised["ok"]:
                    if action in ("back", "backward") and consecutive_backoff_turn_handoffs < 2:
                        forced_turn_action = turn_after_stopped_backoff(supervised, snapshot())
                        if forced_turn_action is not None:
                            consecutive_backoff_turn_handoffs += 1
                            trace.append({"action": "stop_reassess", "why": supervised["reason"],
                                          "next_turn": forced_turn_action,
                                          "consecutive_handoffs": consecutive_backoff_turn_handoffs})
                            continue
                    reason = str(supervised["reason"])
                    break
                if not progress:
                    reason = "escape_no_progress"
                    break
                if action == "forward":
                    consecutive_backoff_turn_handoffs = 0
                time.sleep(0.05)
                update_map_from_scan(m, scan_match=False)
        except Exception as e:
            reason = "exception:" + repr(e)
            with state_lock:
                state["last_error"] = repr(e)
        finally:
            stop_burst(3)
            active_explore = None
    saved_path = save_room_map(name) if save else None
    result = {"ok": reason == "max_duration", "mode": "explore_room", "reason": reason, "elapsed_s": round(time.time() - started, 2), "map": map_summary(m), "saved_path": saved_path, "trace_tail": trace[-30:], "status": snapshot()}
    last_run = result
    remember("explore_done", reason=reason, elapsed_s=result["elapsed_s"], saved_path=saved_path)
    return result


def slam_grid_copy():
    # FrontierGrid is immutable after construction; capture the published pointer
    # under the same lock as the associated SLAM metadata.
    with state_lock:
        return slam_grid


def slam_map_snapshot():
    """Export a coherent, currently valid Cartographer grid for visual context."""
    with state_lock:
        grid = slam_grid
        slam = dict(state.get("slam") or {})
        revision = map_revisions.status()
        provenance = {"boot_id": BOOT_ID, "map_epoch": _map_epoch,
                      "map_revision": revision["map_revision"],
                      "map_revision_status": revision["status"],
                      "map_snapshot_id": slam.get("map_snapshot_id")}
    map_at = slam.get("map_at")
    if grid is None or map_at is None or time.time() - float(map_at) > 2.5:
        return {"ok": False, "reason": "slam_grid_unavailable_or_stale", **provenance}
    return {
        "ok": True,
        **provenance,
        "frame_id": slam.get("frame_id") or "map",
        "width": grid.width,
        "height": grid.height,
        "resolution_m": grid.resolution,
        "origin_x": grid.origin_x,
        "origin_y": grid.origin_y,
        "origin_yaw": grid.origin_yaw,
        "data": list(grid.data),
        "map_at": map_at,
        "map_age_s": round(max(0.0, time.time() - float(map_at)), 3),
        "known_cells": slam.get("known_cells"),
        "occupied_cells": slam.get("occupied_cells"),
    }


def save_frontier_trace(name, result):
    MAP_DIR.mkdir(parents=True, exist_ok=True)
    safe = ''.join(c if c.isalnum() or c in '-_' else '_' for c in str(name or "dog_frontier"))[:60]
    path = MAP_DIR / f"{safe}_frontiers_{int(time.time())}.json"
    path.write_text(json.dumps(result, sort_keys=True, indent=2))
    return str(path)


def supervised_guard_trip(reason, action, status, started, **details):
    capture_stop_decision(reason, action, status)
    return {"ok": False, "reason": reason, "elapsed_s": time.time() - started, **details}


def supervise_fluent_forward(duration, poll_s=0.08):
    """Keep an already-started gait active while independently polling safety."""
    started = time.time()
    deadline = started + max(0.0, float(duration))
    while time.time() < deadline:
        if motion_is_cancelled():
            return {"ok": False, "reason": "motion_cancelled", "elapsed_s": time.time() - started}
        st = snapshot()
        if not scan_ok(st):
            return supervised_guard_trip("scan_stale_during_fluent_forward", "forward", st, started)
        if not slam_ok(st):
            return supervised_guard_trip("slam_unusable_during_fluent_forward", "forward", st, started)
        sec = sector_values(st, ("front", "front_left", "front_right", "left", "right", "rear"))
        if sec is None:
            return supervised_guard_trip("lidar_sector_missing_during_fluent_forward", "forward", st, started)
        if (sec["front"] < FORWARD_CORRIDOR_M or sec["front_left"] < FOOTPRINT_DIAGONAL_M or
                sec["front_right"] < FOOTPRINT_DIAGONAL_M or
                min(sec["left"], sec["right"]) < FOOTPRINT_SIDE_M):
            return supervised_guard_trip("obstacle_during_fluent_forward", "forward", st, started)
        time.sleep(min(float(poll_s), max(0.0, deadline - time.time())))
    return {"ok": True, "reason": "window_complete", "elapsed_s": time.time() - started}


def supervise_lidar_motion(action, duration, poll_s=0.08, baseline_sectors=None,
                           baseline_pose=None, stop_on_front_gain_m=None):
    """Supervise one body-relative action against the full LiDAR footprint."""
    action = str(action).lower()
    started = time.time()
    deadline = started + max(0.0, float(duration))
    baseline_values = validated_sector_values(baseline_sectors) if baseline_sectors is not None else None
    baseline_front = None if baseline_values is None else sum(
        baseline_values[name] for name in ("front", "front_left", "front_right")) / 3.0
    baseline_yaw = None
    if baseline_pose is not None and baseline_pose.get("yaw") is not None:
        baseline_yaw = float(baseline_pose["yaw"])
    worsening_scans = 0
    last_front_scan_count = None
    while time.time() < deadline:
        if motion_is_cancelled():
            return {"ok": False, "reason": "motion_cancelled", "elapsed_s": time.time() - started}
        st = snapshot()
        if not scan_ok(st):
            return supervised_guard_trip("scan_stale_during_lidar_walk", action, st, started)
        sec = sector_values(st, ("front", "front_left", "front_right", "left", "right", "rear"))
        if sec is None:
            return supervised_guard_trip("lidar_sector_missing_during_lidar_walk", action, st, started)
        if action == "forward":
            if (sec["front"] < FORWARD_CORRIDOR_M or sec["front_left"] < FOOTPRINT_DIAGONAL_M or
                    sec["front_right"] < FOOTPRINT_DIAGONAL_M or min(sec["left"], sec["right"]) < FOOTPRINT_SIDE_M):
                return supervised_guard_trip("forward_footprint_breach", action, st, started)
        elif action in ("arcbackleft", "arcbackright"):
            if min(sec.values()) < TURN_SWEEP_M:
                return supervised_guard_trip("reverse_arc_sweep_breach", action, st, started)
            if sec["rear"] < FOOTPRINT_REAR_M or min(sec["left"], sec["right"]) < FOOTPRINT_SIDE_M:
                return supervised_guard_trip("reverse_arc_envelope_breach", action, st, started)
            current_front = sum(sec[name] for name in ("front", "front_left", "front_right")) / 3.0
            if baseline_front is None:
                baseline_front = current_front
            elif baseline_front - current_front > BACKOFF_MAX_FRONT_LOSS_M:
                return supervised_guard_trip("front_clearance_worsening_during_reverse_arc", action, st, started)
        elif action in ("back", "backward"):
            if not slam_ok(st):
                return supervised_guard_trip("slam_unusable_during_backoff", action, st, started)
            if sec["rear"] < FOOTPRINT_REAR_M:
                return supervised_guard_trip("rear_clearance_breach", action, st, started)
            if min(sec["left"], sec["right"]) < FOOTPRINT_SIDE_M:
                return supervised_guard_trip("side_clearance_breach_during_backoff", action, st, started)
            if min(sec[name] for name in ("front", "front_left", "front_right")) < FOOTPRINT_FRONT_M:
                return supervised_guard_trip("front_clearance_worsening_during_backoff", action, st, started)
            current_front = sum(sec[name] for name in ("front", "front_left", "front_right")) / 3.0
            if baseline_front is None:
                baseline_front = current_front
            else:
                count = st.get("scan_count")
                if not isinstance(count, int):
                    # Without scan identity, fail closed on a worsening sample.
                    if baseline_front - current_front > BACKOFF_MAX_FRONT_LOSS_M:
                        return supervised_guard_trip("front_clearance_worsening_during_backoff", action, st, started)
                elif count != last_front_scan_count:
                    last_front_scan_count = count
                    worsening_scans = (worsening_scans + 1 if
                                       baseline_front - current_front > BACKOFF_MAX_FRONT_LOSS_M else 0)
                    if worsening_scans >= 2:
                        return supervised_guard_trip("front_clearance_worsening_during_backoff", action, st, started)
            yaw = ((st.get("pose") or {}).get("yaw"))
            if yaw is None:
                return supervised_guard_trip("reverse_yaw_unavailable", action, st, started)
            if baseline_yaw is None:
                baseline_yaw = float(yaw)
            else:
                drift = abs(norm_angle(float(yaw) - baseline_yaw))
                if drift > BACKOFF_MAX_HEADING_DRIFT_RAD:
                    return supervised_guard_trip("heading_drift_during_backoff", action, st, started,
                                                 heading_drift_degrees=round(math.degrees(drift), 2))
            if (stop_on_front_gain_m is not None and
                    current_front - baseline_front >= float(stop_on_front_gain_m)):
                return {"ok": True, "reason": "reverse_clearance_gain_reached",
                        "elapsed_s": time.time() - started,
                        "front_clearance_gain_m": current_front - baseline_front}
        elif action in ("right", "left"):
            if not motion_clearance_ok(action, sec):
                return supervised_guard_trip("lateral_setup_clearance_breach", action, st, started)
            current_front = sum(sec[name] for name in ("front", "front_left", "front_right")) / 3.0
            if baseline_front is None:
                baseline_front = current_front
            elif baseline_front - current_front > 0.02:
                return supervised_guard_trip("front_clearance_worsening_during_lateral_setup", action, st, started)
            yaw = ((st.get("pose") or {}).get("yaw"))
            if baseline_yaw is None and yaw is not None:
                baseline_yaw = float(yaw)
            elif baseline_yaw is not None and yaw is not None:
                drift = abs(norm_angle(float(yaw) - baseline_yaw))
                if drift > BACKOFF_MAX_HEADING_DRIFT_RAD:
                    return supervised_guard_trip("heading_drift_during_lateral_setup", action, st, started)
        elif action in ("turnleft", "turnright"):
            if not motion_clearance_ok(action, sec):
                return supervised_guard_trip("turn_sweep_clearance_breach", action, st, started)
        elif action in ("curveleft", "curveright"):
            if not motion_clearance_ok(action, sec):
                return supervised_guard_trip("fluent_curve_envelope_breach", action, st, started)
        else:
            return {"ok": False, "reason": "unsupported_reactive_motion", "elapsed_s": time.time() - started}
        time.sleep(min(float(poll_s), max(0.0, deadline - time.time())))
    return {"ok": True, "reason": "window_complete", "elapsed_s": time.time() - started}


def supervise_lidar_forward(duration, poll_s=0.08):
    """Compatibility wrapper for the local-LiDAR forward supervisor."""
    result = supervise_lidar_motion("forward", duration, poll_s=poll_s)
    if result["reason"] == "forward_footprint_breach":
        result = dict(result, reason="obstacle_during_lidar_walk")
    return result


def continuous_reverse_escape(baseline_sectors, baseline_pose):
    """Run one uninterrupted, low-speed reverse until clearance gain or abort."""
    baseline_values = validated_sector_values(baseline_sectors)
    if baseline_values is None or not baseline_pose or baseline_pose.get("yaw") is None:
        return {"ok": False, "reason": "reverse_baseline_invalid", "elapsed_s": 0.0,
                "attempts": [], "status": snapshot()}

    before = snapshot()
    required = sector_values(before, ("front", "front_left", "front_right", "left", "right", "rear"))
    pose = before.get("pose") or {}
    if not scan_ok(before) or required is None:
        return {"ok": False, "reason": "reverse_guard_invalid_before_start",
                "elapsed_s": 0.0, "attempts": [], "status": before}
    if not slam_ok(before) or pose.get("yaw") is None:
        return {"ok": False, "reason": "reverse_slam_invalid_before_start",
                "elapsed_s": 0.0, "attempts": [], "status": before}
    if required["rear"] < FOOTPRINT_REAR_M or min(required["left"], required["right"]) < FOOTPRINT_SIDE_M:
        return {"ok": False, "reason": "reverse_envelope_rejected_before_start",
                "elapsed_s": 0.0, "attempts": [], "status": before}
    if motion_is_cancelled():
        return {"ok": False, "reason": "motion_cancelled", "elapsed_s": 0.0,
                "attempts": [], "status": before}

    started = time.monotonic()
    supervised = {"ok": False, "reason": "reverse_not_started", "elapsed_s": 0.0}
    error = None
    try:
        # A single persistent gait command avoids the unstable stop/start pattern.
        motor_send("back", step=REVERSE_ESCAPE_STEP)
        supervised = supervise_lidar_motion(
            "back", REVERSE_ESCAPE_MAX_S, poll_s=0.05,
            baseline_sectors=baseline_values,
            baseline_pose={"yaw": float(baseline_pose["yaw"])},
            stop_on_front_gain_m=ESCAPE_CLEARANCE_GAIN_M,
        )
        if supervised.get("reason") == "window_complete":
            supervised = dict(supervised, ok=False,
                              reason="reverse_clearance_gain_not_reached")
    except Exception as exc:
        error = repr(exc)
        supervised = {"ok": False, "error": error, "reason": (
            "app_packet_collision_veto" if isinstance(exc, AppPacketCollisionVeto) else "reverse_exception")}
        with state_lock:
            state["last_error"] = error
    finally:
        stop_burst(3)

    after = snapshot()
    after_pose = after.get("pose") or {}
    drift = None if after_pose.get("yaw") is None else norm_angle(
        float(after_pose["yaw"]) - float(baseline_pose["yaw"]))
    item = {
        "attempt": 1,
        "control": "single_continuous_reverse",
        "step": REVERSE_ESCAPE_STEP,
        "supervisor": supervised,
        "heading_drift_degrees": None if drift is None else round(math.degrees(drift), 2),
    }
    reason = str(supervised.get("reason", "reverse_failed"))
    ok = bool(supervised.get("ok")) and reason == "reverse_clearance_gain_reached"
    result = {"ok": ok, "reason": reason, "elapsed_s": round(time.monotonic() - started, 3),
              "attempts": [item], "control": "single_continuous_reverse",
              "status": after}
    if error:
        result["error"] = error
    return result


def coverage_has_plateaued(samples, now, window_s, min_growth_cells):
    recent = [(float(t), int(c)) for t, c in samples if float(t) >= float(now) - float(window_s)]
    if len(recent) < 2 or recent[-1][0] - recent[0][0] < float(window_s) * 0.90:
        return False
    return max(c for _, c in recent) - min(c for _, c in recent) < int(min_growth_cells)


def can_continue_in_gait_curve(action, current_action, sectors):
    """Never override a turn/back decision with forward below its own packet fence."""
    sec = validated_sector_values(sectors)
    return bool(sec is not None and action == "forward" and
                min(sec["front_left"], sec["front_right"]) >= EARLY_DIAGONAL_TURN_M and
                current_action in ("curveleft", "curveright") and
                motion_clearance_ok(current_action, sec))


def sudden_forward_blockage(previous, current):
    """Detect an abrupt new obstacle, not gradual approach to fixed furniture."""
    old = validated_sector_values(previous)
    new = validated_sector_values(current)
    return bool(old is not None and new is not None and
                old["front"] >= FORWARD_CORRIDOR_M and
                min(old["front_left"], old["front_right"]) >= EARLY_DIAGONAL_TURN_M and
                any(old[key] - new[key] >= 0.25 and new[key] < 0.80
                    for key in ("front", "front_left", "front_right")))


def clean_forward_progress(before_pose, after_pose, supervised):
    """Reset the stuck budget only for measured, forward-directed travel."""
    if not supervised.get("ok") or float(supervised.get("elapsed_s", 0.0)) < 0.30:
        return False
    try:
        x, y, yaw = (float(before_pose[k]) for k in ("x", "y", "yaw"))
        dx = float(after_pose["x"]) - x
        dy = float(after_pose["y"]) - y
        final_yaw = float(after_pose["yaw"])
    except (TypeError, ValueError, KeyError):
        return False
    if not all(math.isfinite(v) for v in (x, y, yaw, dx, dy, final_yaw)):
        return False
    along = dx * math.cos(yaw) + dy * math.sin(yaw)
    sideways = abs(-dx * math.sin(yaw) + dy * math.cos(yaw))
    return (0.025 <= along <= 0.50 and sideways <= 0.08 and
            abs(norm_angle(final_yaw - yaw)) <= math.radians(15))


def navigation_failure(primitive, reason):
    if primitive == "guarded_slam_turn" and reason == "max_duration":
        reason = "turn_timeout"  # Never promote a legacy primitive timeout.
    cause = {"app_packet_collision_veto": "clearance_veto",
             "motion_cancelled": "motion_cancelled"}.get(reason, "primitive_failed")
    return cause, primitive, reason


def navigation_terminal(reason, failure, decided_at, started_at, deadline):
    elapsed = decided_at - started_at
    coverage_reasons = ("coverage_plateau", "coverage_complete_or_no_reachable_frontiers")
    if failure is not None and (reason == "max_duration" or
                                (failure[0] == "clearance_veto" and reason in coverage_reasons)):
        reason = failure[2]
    reached = reason == "max_duration" and decided_at >= deadline
    if reason == "max_duration" and not reached:
        reason = "deadline_unverified"
    coverage_done = reason in coverage_reasons
    if reached:
        cause = "deadline_reached"
    elif reason == "dry_run_plan_ready":
        cause = "dry_run_plan_ready"
    elif coverage_done:
        cause = "coverage_complete"
    elif failure is not None:
        cause = failure[0]
    else:
        cause = "motion_cancelled" if reason == "motion_cancelled" else "navigation_failed"
    return {"ok": reached or coverage_done or reason == "dry_run_plan_ready",
            "reason": reason, "elapsed_s": round(elapsed, 2),
            "deadline_reached": reached, "cause": cause,
            "primitive": None if failure is None else failure[1],
            "primitive_reason": None if failure is None else failure[2]}


def lidar_walk(max_duration=60.0, save=True, coverage_goal=False, min_duration=60.0,
               coverage_window=45.0, min_growth_cells=150):
    """Fluent local walk, optionally stopped by guarded-SLAM coverage plateau."""
    global active_explore, last_run
    max_duration = min(max(float(max_duration), 0.0), 600.0 if coverage_goal else 180.0)
    min_duration = min(max(float(min_duration), 0.0), max_duration)
    coverage_window = min(max(float(coverage_window), 10.0), 180.0)
    min_growth_cells = max(1, int(min_growth_cells))
    started = time.time()
    started_mono = time.monotonic()
    deadline = started_mono + max_duration
    trace = []
    reason = "max_duration"
    failure = None
    current_action = None
    last_escape_action = None
    consecutive_escape_actions = 0
    total_escape_actions = 0
    packet_veto_retries = 0
    forced_turn_action = None
    committed_turn = None
    pivot_started = None
    pivot_degrees = 0.0
    backup_attempted = False
    last_forward_sectors = None
    consecutive_backoff_turn_handoffs = 0
    consecutive_turn_recoveries = 0
    coverage_samples = deque()
    initial_known_cells = None
    final_known_cells = None
    active_explore = {"active": True, "started_at": started, "name": "coverage_explore" if coverage_goal else "lidar_walk"}
    with motion_lock:
        try:
            initial = snapshot()
            if not scan_ok(initial):
                reason = "scan_stale_or_missing_before_start"
            while reason == "max_duration" and time.monotonic() < deadline:
                if motion_is_cancelled():
                    reason = "motion_cancelled"
                    break
                st = snapshot()
                if not scan_ok(st):
                    reason = "scan_stale_or_missing"
                    break
                if coverage_goal:
                    slam = st.get("slam") or {}
                    pose_age = slam.get("pose_age_s")
                    map_age = slam.get("map_age_s")
                    if (slam.get("pose_valid") is False or pose_age is None or float(pose_age) > 6.0 or
                            map_age is None or float(map_age) > 2.5):
                        reason = "slam_invalid_during_coverage"
                        break
                    known_cells = int(slam.get("known_cells") or 0)
                    if initial_known_cells is None:
                        initial_known_cells = known_cells
                    final_known_cells = known_cells
                    now = time.monotonic()
                    coverage_samples.append((now, known_cells))
                    while coverage_samples and coverage_samples[0][0] < now - coverage_window:
                        coverage_samples.popleft()
                    if (now < deadline and now - started_mono >= min_duration and
                            coverage_has_plateaued(coverage_samples, now, coverage_window, min_growth_cells)):
                        reason = "coverage_plateau"
                        break
                sec = st.get("sectors") or {}
                if last_forward_sectors is not None and sudden_forward_blockage(last_forward_sectors, sec):
                    # Yield to a possible person without consuming an escape
                    # action. Neutralize the translating gait before waiting.
                    capture_stop_decision("sudden_forward_blockage", current_action, st)
                    stop_burst(2)
                    current_action = None
                    last_forward_sectors = None
                    failure = failure or navigation_failure("forward", "sudden_forward_blockage")
                    yield_deadline = min(time.monotonic() + 2.5, deadline)
                    while time.monotonic() < yield_deadline:
                        if motion_is_cancelled():
                            reason = "motion_cancelled"
                            break
                        time.sleep(0.10)
                        st = snapshot()
                        if (not scan_ok(st) or st.get("fall_suspected") or
                                (coverage_goal and not slam_ok(st))):
                            reason = "sensor_invalid_during_yield"
                            break
                        sec = st.get("sectors") or {}
                        if (validated_sector_values(sec) is not None and
                                motion_clearance_ok("forward", sec) and
                                min(sec["front_left"], sec["front_right"]) >= EARLY_DIAGONAL_TURN_M):
                            break
                    trace.append({"action": "yield_wait", "why": "sudden_forward_blockage",
                                  "sectors": sec})
                    if reason != "max_duration":
                        break
                    if time.monotonic() >= deadline:
                        break
                action, duration, why = choose_explore_action(sec)
                if backup_attempted and action == "back" and why == "open_rear_backup_before_pivot":
                    action, duration, why = choose_explore_action(sec, allow_open_rear_backup=False)
                remaining = deadline - time.monotonic()
                if remaining <= 0 and action != "stop":
                    values = validated_sector_values(sec)
                    if (current_action is not None and
                            (values is None or not motion_clearance_ok(current_action, values))):
                        capture_stop_decision("clearance_at_deadline", current_action, st)
                        failure = failure or navigation_failure(current_action, "clearance_at_deadline")
                    break
                if (forced_turn_action and scan_ok(st) and slam_ok(st) and
                        validated_sector_values(sec) is not None and
                        min(sec.values()) >= TURN_START_CLEARANCE_M and
                        not st.get("fall_suspected") and st.get("moving") is False):
                    action, duration, why = forced_turn_action, 2.5, "turn_after_stopped_backoff"
                    forced_turn_action = None
                if action == "forward":
                    # Only an actual forward decision may retire a pending
                    # backoff-to-turn handoff, never a planner suggestion that
                    # is about to be overridden by the validated handoff.
                    forced_turn_action = None
                    committed_turn = None
                    pivot_started = None
                    pivot_degrees = 0.0
                if committed_turn and action in ('turnleft', 'turnright', 'back', 'backward'):
                    # An escape pivot must not become a newly available backup
                    # halfway through its bounded, already-validated yaw.
                    destination = (min(sec["left"], sec["front_left"]) if committed_turn == "turnleft"
                                   else min(sec["right"], sec["front_right"]))
                    if (destination < SIDE_STEER_M or
                            not motion_clearance_ok(committed_turn, sec) or
                            min(sec.values()) < RECOVERY_TURN_START_M):
                        reason = "committed_turn_space_missing"
                        capture_stop_decision(reason, committed_turn, st)
                        break
                    action, why = committed_turn, "committed_escape_pivot"
                elif action in ('turnleft', 'turnright') and why != 'turn_after_stopped_backoff':
                    committed_turn = action
                    pivot_started = time.monotonic()
                    pivot_degrees = 0.0
                if can_continue_in_gait_curve(action, current_action, sec):
                    action, why = "forward", "continue_in_gait_curve"
                if action == "stop":
                    capture_stop_decision(why, current_action, st)
                    stop_burst(3)
                    current_action = None
                    reason = why
                    trace.append({"action": "stop", "why": why, "sectors": sec})
                    break
                if action == "forward":
                    before_forward_pose = pose_copy()
                    desired_action = choose_fluent_steering(
                        sec, current_action=current_action, bias=active_mission_bias(),
                        yaw=(st.get("pose") or {}).get("yaw"))
                    try:
                        current_action, gait_started = apply_navigation_course(current_action, desired_action)
                    except AppPacketCollisionVeto as veto:
                        failure = navigation_failure("app_transaction", "app_packet_collision_veto")
                        stop_burst(2)
                        current_action = None
                        packet_veto_retries += 1
                        after_veto = snapshot()
                        trace.append({"action": "stop_reassess", "why": "app_packet_collision_veto",
                                      "veto_action": veto.action, "veto_scan_count": veto.scan_count,
                                      "veto_sectors": veto.sectors,
                                      "sectors": after_veto.get("sectors") or {}})
                        if motion_is_cancelled():
                            reason = "motion_cancelled"
                            break
                        if not scan_ok(after_veto) or (coverage_goal and not slam_ok(after_veto)):
                            reason = "sensor_invalid_after_packet_veto"
                            break
                        if packet_veto_retries > 3:
                            reason = "repeated_packet_collision_veto"
                            break
                        time.sleep(0.10)
                        continue
                    segment_s = min(0.50, remaining)
                    supervised = (supervise_lidar_motion(current_action, segment_s)
                                  if current_action in ("curveleft", "curveright")
                                  else supervise_lidar_forward(segment_s))
                    trace.append({"action": desired_action, "gait_started": gait_started,
                                  "duration": round(float(supervised.get("elapsed_s", 0.0)), 3),
                                  "why": why, "sectors": sec})
                    last_forward_sectors = sec
                    if not supervised["ok"]:
                        # Keep a guard trip attributable until a later window succeeds.
                        if supervised["reason"] != "motion_cancelled" or failure is None:
                            failure = navigation_failure(current_action, supervised["reason"])
                        stop_burst(2)
                        current_action = None
                        if supervised["reason"] in ("obstacle_during_lidar_walk", "fluent_curve_envelope_breach"):
                            trace.append({"action": "stop_reassess", "why": supervised["reason"],
                                          "sectors": snapshot().get("sectors") or {}})
                            time.sleep(0.10)
                            continue
                        reason = str(supervised["reason"])
                        break
                    failure = None
                    packet_veto_retries = 0
                    if clean_forward_progress(before_forward_pose, pose_copy(), supervised):
                        last_escape_action = None
                        consecutive_escape_actions = 0
                        consecutive_backoff_turn_handoffs = 0
                        consecutive_turn_recoveries = 0
                        total_escape_actions = 0
                        backup_attempted = False
                    continue
                total_escape_actions += 1
                if total_escape_actions > 4:
                    reason = "escape_attempt_limit"
                    break
                if current_action is not None:
                    stop_burst(2)
                    current_action = None
                if action == last_escape_action:
                    consecutive_escape_actions += 1
                else:
                    last_escape_action = action
                    consecutive_escape_actions = 1
                if consecutive_escape_actions > 3:
                    reason = "repeated_escape_action_stop"
                    trace.append({"action": "stop", "why": reason,
                                  "attempted_action": action, "sectors": sec})
                    break
                duration = min(duration, remaining)
                before_pose = pose_copy()
                if action in ("turnleft", "turnright"):
                    if remaining < 1.0:
                        reason = "insufficient_turn_budget"
                        break
                    if slam_ok(snapshot()):
                        supervised = guarded_slam_turn(
                            turn="left" if action == "turnleft" else "right",
                            degrees=20.0, max_duration=min(2.5, remaining),
                            step=explore_step_for(action))
                    else:
                        motor_send(action, step=explore_step_for(action))
                        supervised = supervise_lidar_motion(action, min(2.5, remaining))
                        stop_burst(2)
                elif action in ("back", "backward"):
                    supervised = continuous_reverse_escape(sec, before_pose)
                    current_action = None
                else:
                    motor_send(action, step=explore_step_for(action))
                    supervised = supervise_lidar_motion(
                        action, duration, baseline_sectors=sec, baseline_pose=before_pose,
                        stop_on_front_gain_m=ESCAPE_CLEARANCE_GAIN_M if action in ("back", "backward") else None)
                    stop_burst(2)
                after_state = snapshot()
                after_sectors = after_state.get("sectors") or {}
                after_pose = pose_copy()
                progress = (bool(supervised["ok"]) if action in ("turnleft", "turnright") else
                            bool(supervised["ok"]) and (
                                supervised.get("reason") == "reverse_clearance_gain_reached" or
                                supervised.get("recovery_action") == "turn" or
                                escape_made_progress(action, sec, after_sectors, before_pose, after_pose)))
                trace.append({
                    "action": action,
                    "duration": round(float(supervised.get("elapsed_s", 0.0)), 3),
                    "why": why,
                    "sectors_before": sec,
                    "sectors_after": after_sectors,
                    "progress": progress,
                    "supervisor_reason": supervised["reason"],
                    "recovery_attempts": supervised.get("attempts"),
                })
                if action in ("back", "backward"):
                    # A partially successful backoff that misses its required
                    # gain must not be repeated into the same pocket.
                    backup_attempted = True
                if not supervised["ok"]:
                    primitive = ("guarded_slam_turn" if action in ("turnleft", "turnright")
                                 else "continuous_reverse_escape" if action in ("back", "backward") else action)
                    if supervised["reason"] != "motion_cancelled" or failure is None:
                        failure = navigation_failure(primitive, supervised["reason"])
                    if action in ("turnleft", "turnright"):
                        # A weak or wrong-way yaw does not justify an opposite
                        # turn. Keep the commitment bounded and fail closed.
                        stop_burst(2)
                    if action in ("back", "backward") and consecutive_backoff_turn_handoffs < 2:
                        forced_turn_action = turn_after_stopped_backoff(supervised, snapshot())
                        if forced_turn_action is not None:
                            consecutive_backoff_turn_handoffs += 1
                            trace.append({"action": "stop_reassess", "why": supervised["reason"],
                                          "next_turn": forced_turn_action,
                                          "consecutive_handoffs": consecutive_backoff_turn_handoffs})
                            continue
                    reason = failure[2]
                    break
                failure = None
                if action in ("turnleft", "turnright"):
                    if before_pose and after_pose and before_pose.get("yaw") is not None and after_pose.get("yaw") is not None:
                        pivot_degrees += abs(math.degrees(norm_angle(
                            float(after_pose["yaw"]) - float(before_pose["yaw"]))))
                    if pivot_degrees >= 60.0 or (pivot_started is not None and time.monotonic() - pivot_started >= 7.5):
                        # Never start another turn series after a bounded pivot.
                        if (choose_explore_action(after_sectors, allow_open_rear_backup=False)[0] != 'forward' or
                                not motion_clearance_ok('forward', after_sectors)):
                            reason = 'pivot_cap_no_clearance'
                            break
                        committed_turn = None
                if not progress:
                    reason = "escape_no_progress"
                    break
        except AppPacketCollisionVeto:
            reason = "app_packet_collision_veto"
            failure = navigation_failure("app_transaction", reason)
        except Exception as exc:
            reason = "exception:" + repr(exc)
            with state_lock:
                state["last_error"] = repr(exc)
        finally:
            decided_at = time.monotonic()
            stop_burst(3)
            active_explore = None
    result = {
        **navigation_terminal(reason, failure, decided_at, started_mono, deadline),
        "mode": "coverage_explore" if coverage_goal else "lidar_walk",
        "localization": "guarded_slam_coverage_with_local_lidar_motion" if coverage_goal else "local_lidar_reactive_no_global_slam",
        "trace": trace,
        "coverage": {
            "initial_known_cells": initial_known_cells,
            "final_known_cells": final_known_cells,
            "growth_cells": None if initial_known_cells is None or final_known_cells is None else final_known_cells - initial_known_cells,
            "window_s": coverage_window,
            "minimum_growth_cells": min_growth_cells,
        },
        "status": snapshot(),
    }
    last_run = result
    remember("lidar_walk_done", reason=result["reason"], elapsed_s=result["elapsed_s"])
    return result


def apply_navigation_course(current_action, desired_action):
    """Start or update the fluent gait for one bounded local-navigation segment."""
    if MOTOR_BACKEND == "sdk":
        # The opaque SDK has no per-packet fence; keep admission serialized
        # against mission cancellation and lease replacement.
        with mission_lock, motion_owner_lock:
            return start_or_update_fluent_motion(current_action, desired_action, step=10, yaw_step=18)
    # The app transport fences every packet itself. Do not hold mission/owner
    # locks across vendor waits: admission and watchdog latching must proceed.
    return start_or_update_fluent_motion(current_action, desired_action, step=10, yaw_step=18)


def mission_snapshot():
    """Return the active mission, or the most recently completed mission."""
    with mission_lock:
        mission = _active_mission or _latest_mission
        if mission is None:
            return None
        value = {key: item for key, item in mission.items()
                 if key not in ("thread", "lease", "bias", "_started_monotonic")}
        if mission is _active_mission:
            value["stop_provenance"] = owned_stop_provenance(mission.get("lease"))
        started_mono = mission.get("_started_monotonic")
        # Backwards-compatible readback: no semantic execution path exists.
        value["semantic_execution_enabled"] = False
        value["motor_authority"] = False
        value["bias"] = _unexpired_mission_bias(mission) if mission is _active_mission else None
    if value.get("finished_at") is None and started_mono is not None:
        elapsed = time.monotonic() - started_mono
        value["elapsed_s"] = round(elapsed, 2)
        value["remaining_s"] = round(max(0.0, value["duration_s"] - elapsed), 2)
    else:
        value.setdefault("elapsed_s", None)
        value["remaining_s"] = None
    with state_lock:
        value["motion"] = {
            "moving": bool(state.get("moving")),
            "last_command": state.get("last_command"),
            "last_command_at": state.get("last_command_at"),
        }
    return value


def live_mission_owner(mission, lease, body):
    """Require the exact active mission, lease and boot for advisory writes."""
    return (isinstance(body, dict) and mission is not None and lease is not None
            and mission is _active_mission and mission.get("lease") is lease
            and lease is _active_motion_lease and not lease.cancel_event.is_set()
            and not lease.ended_event.is_set() and time.monotonic() < lease.deadline
            and mission.get("state") in ("starting", "running")
            and body.get("boot_id") == BOOT_ID
            and body.get("mission_id") == mission.get("id")
            and body.get("lease_id") == lease.lease_id)

def _unexpired_mission_bias(mission):
    bias = mission.get("bias")
    if bias is None or time.monotonic() >= bias["expires_at_monotonic"]:
        return None
    return {key: bias[key] for key in ("preferred_direction", "preferred_bearing_rad")}

def active_mission_bias():
    """Return only the live fenced mission's current, unexpired advice."""
    with mission_lock, motion_owner_lock:
        mission = _active_mission
        lease = None if mission is None else mission.get("lease")
        if (mission is None or lease is None or lease is not _active_motion_lease
                or lease.cancel_event.is_set() or lease.ended_event.is_set()
                or time.monotonic() >= lease.deadline):
            return None
        return _unexpired_mission_bias(mission)

def set_mission_bias(body):
    """Store a bounded hint; never acquire motion or send a motor packet."""
    with mission_lock, motion_owner_lock:
        mission = _active_mission
        lease = None if mission is None else mission.get("lease")
        if mission is None or lease is None or not live_mission_owner(mission, lease, body):
            return {"ok": False, "reason": "mission_or_lease_mismatch", "motor_authority": False}
        ttl = body.get("ttl_s")
        direction = body.get("preferred_direction")
        bearing = body.get("preferred_bearing_rad")
        if (type(ttl) not in (float, int) or not math.isfinite(ttl) or not 0 < ttl <= 8.0
                or direction not in (None, "left", "straight", "right")
                or (bearing is not None and (type(bearing) not in (float, int)
                                            or not math.isfinite(bearing)
                                            or abs(bearing) > math.pi))):
            return {"ok": False, "reason": "invalid_or_unbounded_bias", "motor_authority": False}
        mission["bias"] = (None if direction is None and bearing is None else
                           {"preferred_direction": direction, "preferred_bearing_rad": bearing,
                            "expires_at_monotonic": time.monotonic() + ttl})
        return {"ok": True, "accepted": True, "motor_authority": False,
                "semantic_execution_enabled": False, "ttl_s": ttl,
                "mission_id": mission["id"], "lease_id": lease.lease_id}

def _autonomous_mission_worker(mission, lease, options):
    global _active_mission, _latest_mission
    motion_context.lease = lease
    started_mono = time.monotonic()
    with mission_lock:
        mission["state"] = "running"
        mission["started_at"] = time.time()
        mission["_started_monotonic"] = started_mono
    remember("autonomous_mission_started", mission_id=mission["id"], mode=mission["mode"], lease_id=lease.lease_id)
    result = None
    error = None
    try:
        if mission["mode"] == "frontier":
            result = frontier_explore(max_duration=mission["duration_s"],
                                      save=bool(options.get("save", False)),
                                      chaos=float(options.get("chaos", 0.45)))
        else:
            result = lidar_walk(
                max_duration=mission["duration_s"],
                save=bool(options.get("save", False)),
                coverage_goal=mission["mode"] == "coverage",
                min_duration=float(options.get("min_duration", mission["duration_s"])),
                coverage_window=float(options.get("coverage_window", 45.0)),
                min_growth_cells=int(options.get("min_growth_cells", 150)),
            )
    except Exception as exc:
        error = repr(exc)
        remember("autonomous_mission_exception", mission_id=mission["id"], error=error)
    finally:
        elapsed = time.monotonic() - started_mono
        try:
            stop_error = stop_burst(3)
        except Exception as exc:
            stop_error = repr(exc)
        with state_lock:
            stopped = state["moving"] is False
        released = end_motion(lease)
        stop_confirmed = released and stopped and stop_error is None
        if not stop_confirmed and stop_error is None:
            stop_error = "stop_or_release_unverified"
        outcome = result or {}
        cause = outcome.get("cause") or "navigation_failed"
        requested = mission["duration_s"]
        deadline_reached = (cause == "deadline_reached" and outcome.get("deadline_reached") is True
                            and elapsed >= requested and outcome.get("elapsed_s", -1) >= requested)
        terminal_state = "failed"
        if not released:
            cause = "owner_replaced"
        elif cause in ("clearance_veto", "primitive_failed"):
            # A local terminal safety/primitive result survives a racing cancel.
            # A stop failure is still visible independently in stop_confirmed/error.
            pass
        elif not stop_confirmed:
            cause = "stop_io_failed"
        elif lease.stop_source == "handler_exception":
            cause = "control_handler_failed"
        elif lease.stop_source is not None:
            cause, terminal_state = "operator_cancel", "cancelled"
        elif lease.deadline_expired:
            cause = "lease_deadline_expired"
        elif lease.cancel_event.is_set() or outcome.get("reason") == "motion_cancelled":
            cause, terminal_state = "motion_cancelled", "cancelled"
        elif error is None and outcome.get("ok") is True:
            if deadline_reached or cause == "coverage_complete":
                terminal_state = "completed"
            elif outcome.get("reason") == "max_duration" or cause == "deadline_reached":
                cause = "deadline_unverified"
        with mission_lock:
            mission.update(finished_at=time.time(), result=result,
                           error=error or ("final_stop_failed:" + stop_error if stop_error else None),
                           state=terminal_state, mission_outcome=terminal_state, cause=cause,
                           primitive=outcome.get("primitive"), primitive_reason=outcome.get("primitive_reason"),
                           requested_s=requested, elapsed_s=outcome.get("elapsed_s", round(elapsed, 2)),
                           deadline_reached=deadline_reached, stop_confirmed=stop_confirmed,
                           stop_provenance=owned_stop_provenance(lease),
                           release_id=uuid.uuid4().hex if released else None)
            if _active_mission is mission:
                _active_mission = None
                _latest_mission = mission
        remember("autonomous_mission_finished", mission_id=mission["id"], state=mission["state"],
                 reason=outcome.get("reason"), error=mission["error"])


def start_autonomous_mission(mode="coverage", duration_s=180.0, **options):
    """Start one fluent navigation mission and return without blocking HTTP."""
    global _active_mission, _mission_sequence
    mode = str(mode).strip().lower()
    if mode not in ("coverage", "local", "frontier"):
        raise ValueError("mission mode must be coverage, local, or frontier")
    duration_s = min(max(float(duration_s), 5.0), 600.0 if mode == "coverage" else 180.0)
    with motion_owner_lock:
        if _active_motion_lease is not None and _active_motion_lease.source == "posture":
            return {"ok": False, "busy": True, "reason": "posture_transition_active"}
    initial = snapshot()
    if state["posture"] != "standing" or state["posture_uncertain"]:
        return {"ok": False, "busy": True, "reason": "posture_sitting", "status": initial}
    if not scan_ok(initial):
        return {"ok": False, "reason": "scan_stale_or_missing_before_start", "status": initial}
    if mode in ("coverage", "frontier") and not slam_ok(initial):
        return {"ok": False, "reason": "slam_unusable_before_start", "status": initial}
    initial_action, _, initial_reason = choose_explore_action(initial.get("sectors") or {})
    if initial_action == "stop":
        return {"ok": False, "reason": "footprint_clearance_rejected_before_start",
                "safety_reason": initial_reason, "status": initial}
    with mission_lock:
        if _active_mission is not None:
            return {"ok": False, "busy": True, "reason": "autonomous_mission_busy", "mission": mission_snapshot()}
        lease = begin_motion("autonomous_mission", max_duration=duration_s + 2.0)
        if getattr(motion_context, "lease", None) is lease:
            del motion_context.lease
        _mission_sequence += 1
        mission = {
            "id": f"mission-{BOOT_ID}-{_mission_sequence}",
            "mode": mode,
            "state": "starting",
            "duration_s": duration_s,
            "created_at": time.time(),
            "started_at": None,
            "finished_at": None,
            "lease_id": lease.lease_id,
            "result": None,
            "error": None,
            "options": dict(options),
        }
        thread = threading.Thread(target=_autonomous_mission_worker, args=(mission, lease, dict(options)),
                                  daemon=True, name=f"beep-{mission['id']}")
        mission["thread"] = thread
        mission["lease"] = lease
        _active_mission = mission
        thread.start()
    return {"ok": True, "accepted": True, "mission": mission_snapshot(), "status": snapshot()}


def cancel_autonomous_mission(mission_id=None, source="mission_cancel", lease_id=None):
    with mission_lock, motion_owner_lock:
        mission = _active_mission
        if mission is None:
            return {"ok": False, "cancelled": False, "reason": "no_active_mission", "mission": mission_snapshot()}
        if not mission_id or mission_id != mission["id"]:
            return {"ok": False, "cancelled": False, "reason": "mission_id_mismatch", "mission": mission_snapshot()}
        lease = active_motion_lease()
        if (lease is None or lease.lease_id != mission["lease_id"]
                or (lease_id is not None and lease_id != lease.lease_id)):
            return {"ok": False, "cancelled": False, "reason": "mission_finishing_or_lease_mismatch", "mission": mission_snapshot()}
        error = request_stop(source)
        return {"ok": error is None, "cancelled": True, "error": error, "mission": mission_snapshot(), "status": snapshot()}


def start_or_continue_fluent_forward(current_action, step):
    """Start the gait once; later planning windows leave it running uninterrupted."""
    if current_action == "forward":
        return "forward", False
    motor_send("forward", step=step)
    return "forward", True


def choose_fluent_steering(sectors, current_action=None, bias=None, yaw=None):
    """Choose a gentle in-gait heading correction from the current local envelope."""
    values = validated_sector_values(sectors)
    if values is None:
        return "forward"
    left_open = min(values["front_left"], values["left"])
    right_open = min(values["front_right"], values["right"])
    imbalance = left_open - right_open
    # Advice cannot relax the forward envelope or six-sector turning sweep.
    # The reactive stop/backoff check already ran before this function.
    if (bias and min(values.values()) >= TURN_SWEEP_M
            and values["front"] >= FORWARD_CORRIDOR_M
            and min(values["front_left"], values["front_right"]) >= FOOTPRINT_DIAGONAL_M
            and min(values["left"], values["right"]) >= FOOTPRINT_SIDE_M
            and motion_clearance_ok("curveleft", values)):
        direction = bias.get("preferred_direction")
        bearing = bias.get("preferred_bearing_rad")
        if bearing is not None and yaw is not None and math.isfinite(float(yaw)):
            delta = (float(bearing) - float(yaw) + math.pi) % (2 * math.pi) - math.pi
            direction = "left" if delta > 0.25 else "right" if delta < -0.25 else "straight"
        if direction in ("left", "right"):
            return "curveleft" if direction == "left" else "curveright"
        if direction == "straight":
            return "forward"
    # A clear forward corridor does not need a turn just because one side is
    # more open. A curve also needs a viable full sweep, including the rear.
    if (values["front"] >= 1.25 or not motion_clearance_ok("curveleft", values)):
        return "forward"
    # Forward is the default.  The previous thresholds reacted to ordinary
    # LiDAR asymmetry every 0.5 s and made exploration look like nervous
    # circling.  Curves now require a meaningful corridor imbalance or a
    # genuinely near frontal obstacle, and persist only while still justified.
    if current_action == "curveleft" and values["front"] < 0.95 and imbalance >= 0.12:
        return current_action
    if current_action == "curveright" and values["front"] < 0.95 and imbalance <= -0.12:
        return current_action
    correction_needed = values["front"] < 0.85 or abs(imbalance) >= 0.30
    if not correction_needed:
        return "forward"
    if imbalance >= 0.16:
        return "curveleft"
    if imbalance <= -0.16:
        return "curveright"
    return "forward"


def start_or_update_fluent_motion(current_action, desired_action, step=20, yaw_step=18):
    """Update heading registers without neutralizing an already active walking gait."""
    desired_action = str(desired_action).lower()
    if desired_action not in ("forward", "curveleft", "curveright"):
        raise ValueError("unsupported fluent motion action")
    if current_action == desired_action:
        return current_action, False
    if desired_action == "forward":
        if current_action is None:
            motor_send("forward", step=step)
        elif MOTOR_BACKEND == "app":
            app_straighten(forward_step=step)
        else:
            sdk_straighten()
    else:
        if MOTOR_BACKEND == "app":
            app_curve("left" if desired_action == "curveleft" else "right", forward_step=step)
        else:
            sdk_curve("left" if desired_action == "curveleft" else "right",
                      forward_step=step, yaw_step=yaw_step)
    return desired_action, True


def frontier_explore(name="dog_frontier", max_duration=60.0, chaos=0.45, seed=None, save=True, dry_run=False):
    """Explore reachable occupancy-grid frontiers with a bounded, dog-like motion policy."""
    global active_explore, last_run
    max_duration = min(max(float(max_duration), 0.0), 300.0)
    chaos = min(max(float(chaos), 0.0), 1.0)
    actual_seed = int(seed) if seed is not None else int(time.time_ns() & 0x7fffffff)
    rng = random.Random(actual_seed)
    started = time.time()
    started_mono = time.monotonic()
    deadline = started_mono + max_duration
    trace = []
    excluded_world = deque(maxlen=16)
    selected_target_world = None
    selected_meta = None
    stall_count = 0
    packet_veto_retries = 0
    consecutive_turn_recoveries = 0
    gait_action = None
    reason = "max_duration"
    failure = None
    active_explore = {"active": True, "mode": "frontier_explore", "started_at": started, "name": name, "chaos": chaos, "seed": actual_seed}

    with motion_lock:
        try:
            while time.monotonic() < deadline:
                if motion_is_cancelled():
                    reason = "motion_cancelled"
                    break
                st = snapshot()
                slam = st.get("slam") or {}
                if not scan_ok(st):
                    reason = "scan_stale_or_missing"
                    break
                if not slam_ok(st):
                    reason = "slam_unusable"
                    break
                if slam.get("map_age_s") is None or float(slam["map_age_s"]) > 2.5:
                    reason = "slam_map_unavailable_or_stale"
                    break
                grid = slam_grid_copy()
                if grid is None:
                    reason = "slam_grid_not_received"
                    break

                pose = pose_copy()
                pose_tuple = (float(pose["x"]), float(pose["y"]), float(pose["yaw"]))
                sec = sector_values(st, ("front", "front_left", "front_right", "left", "right", "rear"))
                if sec is None:
                    reason = "lidar_sector_missing"
                    break
                reactive_action, _, reactive_reason = choose_explore_action(sec)
                if reactive_action == "stop":
                    reason = "frontier_footprint_clearance_stop:" + reactive_reason
                    capture_stop_decision(reason, gait_action, st)
                    break
                if reactive_action in ("back", "backward"):
                    reverse = continuous_reverse_escape(sec, pose_copy())
                    trace.append({"event": "continuous_reverse_replan", "reason": reactive_reason,
                                  "result": reverse})
                    if not reverse.get("ok"):
                        failure = navigation_failure("continuous_reverse_escape", reverse.get("reason"))
                        reason = "frontier_reverse_failed:" + str(reverse.get("reason"))
                        break
                    failure = None
                    if selected_target_world is not None:
                        excluded_world.append(selected_target_world)
                    selected_target_world = None
                    selected_meta = None
                    stall_count = 0
                    continue

                path = None
                target_cell = None
                if selected_target_world is not None:
                    if math.hypot(selected_target_world[0] - pose_tuple[0], selected_target_world[1] - pose_tuple[1]) <= 0.28:
                        if gait_action is not None:
                            stop_burst(1)
                            gait_action = None
                        excluded_world.append(selected_target_world)
                        trace.append({"event": "frontier_reached", "target_world": selected_target_world, "pose": pose})
                        selected_target_world = None
                        selected_meta = None
                        stall_count = 0
                    else:
                        target_cell = grid.world_to_cell(*selected_target_world)
                        radius_cells = max(1, int(math.ceil(ROBOT_FOOTPRINT_RADIUS_M / grid.resolution)))
                        blocked = inflate_obstacles(grid, radius_cells)
                        start_cell = nearest_free_cell(grid, grid.world_to_cell(pose_tuple[0], pose_tuple[1]), blocked)
                        if start_cell is not None:
                            path = astar_path(grid, start_cell, target_cell, blocked)
                        if not path:
                            if gait_action is not None:
                                stop_burst(1)
                                gait_action = None
                            excluded_world.append(selected_target_world)
                            trace.append({"event": "frontier_path_lost", "target_world": selected_target_world, "pose": pose})
                            selected_target_world = None
                            selected_meta = None
                            stall_count = 0

                if selected_target_world is None:
                    excluded_cells = [grid.world_to_cell(x, y) for x, y in excluded_world]
                    plan = find_frontier_plan(grid, pose_tuple, rng, chaos=chaos,
                                              robot_radius_m=ROBOT_FOOTPRINT_RADIUS_M,
                                              excluded=excluded_cells, bias=active_mission_bias())
                    if plan is None:
                        reason = "coverage_complete_or_no_reachable_frontiers"
                        break
                    selected_target_world = tuple(plan["target_world"])
                    selected_meta = {
                        "cluster_size": plan["cluster_size"],
                        "frontier_clusters": plan["frontier_clusters"],
                        "reachable_frontiers": plan["reachable_frontiers"],
                        "score": round(float(plan["score"]), 4),
                    }
                    path = plan["path"]
                    target_cell = plan["target_cell"]
                    trace.append({"event": "frontier_selected", "target_world": selected_target_world, **selected_meta, "pose": pose})

                if not path:
                    continue
                lookahead_cells = max(2, int(round(0.32 / grid.resolution)))
                waypoint_cell = path[min(len(path) - 1, lookahead_cells)]
                waypoint_world = grid.cell_to_world(waypoint_cell)
                decision = choose_natural_motion(pose_tuple, waypoint_world, sec, rng, chaos=chaos)
                if reactive_action in ("turnleft", "turnright"):
                    decision = {"action": reactive_action, "duration": 0.30,
                                "why": "reactive_corridor_turn:" + reactive_reason}

                if dry_run:
                    trace.append({
                        "event": "dry_run_plan",
                        "decision": decision,
                        "target_world": selected_target_world,
                        "waypoint_world": [round(waypoint_world[0], 4), round(waypoint_world[1], 4)],
                        "path_cells": len(path),
                        "frontier": selected_meta,
                        "pose": pose,
                        "sectors": sec,
                    })
                    reason = "dry_run_plan_ready"
                    break

                before_pose = pose_tuple
                motion_window = {"ok": True, "reason": "bounded_turn", "elapsed_s": float(decision["duration"])}
                if decision["action"] == "forward":
                    try:
                        gait_action, gait_started = start_or_continue_fluent_forward(gait_action, decision["step"])
                    except AppPacketCollisionVeto as veto:
                        failure = navigation_failure("app_transaction", "app_packet_collision_veto")
                        stop_burst(2)
                        gait_action = None
                        packet_veto_retries += 1
                        after_veto = snapshot()
                        trace.append({"event": "packet_veto_reassess", "action": veto.action,
                                      "scan_count": veto.scan_count, "veto_sectors": veto.sectors,
                                      "sectors_after": after_veto.get("sectors") or {}})
                        if motion_is_cancelled():
                            reason = "motion_cancelled"
                            break
                        if not scan_ok(after_veto) or not slam_ok(after_veto):
                            reason = "sensor_invalid_after_packet_veto"
                            break
                        if packet_veto_retries > 3:
                            reason = "repeated_packet_collision_veto"
                            break
                        if selected_target_world is not None:
                            excluded_world.append(selected_target_world)
                        selected_target_world = None
                        selected_meta = None
                        continue
                    motion_window = supervise_fluent_forward(float(decision["duration"]))
                    packet_veto_retries = 0
                    motion_window["gait_started"] = gait_started
                    if not motion_window["ok"]:
                        stop_burst(2)
                        gait_action = None
                else:
                    if gait_action is not None:
                        stop_burst(1)
                        gait_action = None
                    remaining = deadline - time.monotonic()
                    if remaining < 1.0:
                        reason = "max_duration" if remaining <= 0.0 else "insufficient_turn_budget"
                        break
                    target_degrees = (20.0 if str(decision.get("reason", "")).startswith("reactive_")
                                      else max(10.0, min(45.0, abs(math.degrees(float(decision.get("heading_error", 0.0)))))))
                    motion_window = guarded_slam_turn(
                        turn="left" if decision["action"] == "turnleft" else "right",
                        degrees=target_degrees,
                        max_duration=min(2.5, remaining),
                        tolerance_degrees=3.0, step=30)
                    decision["duration"] = motion_window.get("elapsed_s", decision["duration"])
                after_pose_dict = pose_copy()
                after_pose = (float(after_pose_dict["x"]), float(after_pose_dict["y"]), float(after_pose_dict["yaw"]))
                after_sectors = (snapshot().get("sectors") or {})
                translated = math.hypot(after_pose[0] - before_pose[0], after_pose[1] - before_pose[1])
                if decision["action"] == "forward" and translated < 0.008:
                    stall_count += 1
                elif decision["action"] == "forward":
                    stall_count = 0

                trace.append({
                    "event": "motion",
                    "action": decision["action"],
                    "step": decision["step"],
                    "duration": decision["duration"],
                    "motion_window": motion_window,
                    "fluent_gait_active": gait_action == "forward",
                    "why": decision["reason"],
                    "heading_error": decision["heading_error"],
                    "translated_m": round(translated, 4),
                    "target_world": selected_target_world,
                    "waypoint_world": [round(waypoint_world[0], 4), round(waypoint_world[1], 4)],
                    "path_cells": len(path),
                    "frontier": selected_meta,
                    "pose": after_pose_dict,
                    "sectors_before": sec,
                    "sectors_after": after_sectors,
                })

                if decision["action"] in ("turnleft", "turnright"):
                    turn_progress = (bool(motion_window.get("ok")) and
                                     abs(norm_angle(after_pose[2] - before_pose[2])) >= math.radians(10.0))
                    trace[-1]["turn_progress"] = turn_progress
                    if not motion_window.get("ok") or not turn_progress:
                        stop_burst(2)
                        gait_action = None
                        turn_reason = (str(motion_window.get("reason", "turn_failed")) if
                                       not motion_window.get("ok") else "turn_no_progress")
                        if turn_reason != "motion_cancelled" or failure is None:
                            failure = navigation_failure("guarded_slam_turn", turn_reason)
                        after_stop = snapshot()
                        next_turn = turn_failure_reassessment(
                            decision["action"], {"reason": turn_reason}, after_stop)
                        if next_turn and consecutive_turn_recoveries < 2:
                            consecutive_turn_recoveries += 1
                            trace.append({"event": "turn_stop_reassess", "reason": turn_reason,
                                          "suggested_opposite": next_turn,
                                          "consecutive_turn_recoveries": consecutive_turn_recoveries,
                                          "sectors": after_stop.get("sectors") or {}})
                            if selected_target_world is not None:
                                excluded_world.append(selected_target_world)
                            selected_target_world = None
                            selected_meta = None
                            stall_count = 0
                            continue
                        reason = failure[2]
                        break

                if not motion_window["ok"]:
                    if motion_window["reason"] != "motion_cancelled" or failure is None:
                        failure = navigation_failure("forward", motion_window["reason"])
                    if motion_window["reason"] == "obstacle_during_fluent_forward":
                        continue
                    reason = motion_window["reason"]
                    break

                failure = None
                if decision["action"] == "forward" and translated >= 0.008:
                    consecutive_turn_recoveries = 0

                if stall_count >= 3 and selected_target_world is not None:
                    if gait_action is not None:
                        stop_burst(1)
                        gait_action = None
                    excluded_world.append(selected_target_world)
                    trace.append({"event": "frontier_blacklisted_after_stall", "target_world": selected_target_world})
                    selected_target_world = None
                    selected_meta = None
                    stall_count = 0
        except AppPacketCollisionVeto:
            reason = "app_packet_collision_veto"
            failure = navigation_failure("app_transaction", reason)
        except Exception as exc:
            reason = "exception:" + repr(exc)
            with state_lock:
                state["last_error"] = repr(exc)
        finally:
            decided_at = time.monotonic()
            stop_burst(3)
            active_explore = None

    result = {
        **navigation_terminal(reason, failure, decided_at, started_mono, deadline),
        "mode": "frontier_explore",
        "chaos": chaos,
        "seed": actual_seed,
        "dry_run": bool(dry_run),
        "excluded_frontiers": len(excluded_world),
        "trace_tail": trace[-80:],
        "status": snapshot(),
    }
    saved_path = None
    if save:
        saved_path = save_frontier_trace(name, result)
    result["saved_path"] = saved_path
    last_run = result
    remember("frontier_explore_done", reason=result["reason"], elapsed_s=result["elapsed_s"], saved_path=saved_path, chaos=chaos, seed=actual_seed)
    return result


def forward_until(target_front=FOOTPRINT_FRONT_M, max_duration=8.0, pulse=0.45, stall_window=5, stall_delta=0.03,
                  min_target=FOOTPRINT_FRONT_M, reorient=True):
    """Compatibility endpoint delegated to the full six-sector approach guard."""
    del pulse, stall_window, stall_delta, reorient
    result = forward_continuous_until(
        target_front=max(FOOTPRINT_FRONT_M, float(target_front)),
        max_duration=max_duration,
        min_target=max(FOOTPRINT_FRONT_M, float(min_target)),
    )
    result = dict(result)
    result["mode"] = "forward_until"
    result["controller"] = "forward_continuous_until"
    return result


def forward_continuous_until(target_front=FOOTPRINT_FRONT_M, max_duration=5.0, min_target=FOOTPRINT_FRONT_M,
                             poll_interval=0.05, step=None, max_heading_drift_degrees=15.0):
    """Walk forward continuously with live LiDAR, SLAM and heading guards."""
    global last_run
    min_target = max(FOOTPRINT_FRONT_M, float(min_target))
    target_front = max(float(target_front), min_target)
    max_duration = min(max(float(max_duration), 0.0), FORWARD_UNTIL_MAX_S)
    poll_interval = min(max(float(poll_interval), 0.02), 0.20)
    max_heading_drift = math.radians(max(5.0, min(float(max_heading_drift_degrees), 30.0)))
    started = time.time()
    reason = "max_duration"
    trace = []
    final_state = snapshot()

    with motion_lock:
        if not scan_ok(final_state):
            result = {"ok": False, "mode": "forward_continuous_until",
                      "reason": "scan_stale_or_missing_before_start", "status": final_state, "trace_tail": []}
            last_run = result
            return result
        if not slam_ok(final_state) or (final_state.get("pose") or {}).get("yaw") is None:
            result = {"ok": False, "mode": "forward_continuous_until",
                      "reason": "slam_invalid_before_start", "status": final_state, "trace_tail": []}
            last_run = result
            return result
        start_yaw = float(final_state["pose"]["yaw"])
        initial_sectors = sector_values(final_state, ("front", "front_left", "front_right", "left", "right", "rear"))
        if initial_sectors is None:
            result = {"ok": False, "mode": "forward_continuous_until",
                      "reason": "lidar_sector_missing_before_start", "status": final_state, "trace_tail": []}
            last_run = result
            return result
        initial_front = initial_sectors["front"]
        if (initial_front < FOOTPRINT_FRONT_M or
                min(initial_sectors["front_left"], initial_sectors["front_right"]) < FOOTPRINT_DIAGONAL_M or
                min(initial_sectors["left"], initial_sectors["right"]) < FOOTPRINT_SIDE_M):
            result = {"ok": False, "mode": "forward_continuous_until",
                      "reason": "footprint_clearance_rejected_before_start", "status": final_state, "trace_tail": []}
            last_run = result
            return result
        if initial_front is not None and initial_front <= target_front:
            result = {"ok": True, "mode": "forward_continuous_until",
                      "reason": f"already_at_target:{initial_front:.3f}", "status": final_state, "trace_tail": []}
            last_run = result
            return result

        try:
            motor_send("forward", step=step)
            while time.time() - started < max_duration:
                if motion_is_cancelled():
                    reason = "motion_cancelled"
                    break
                final_state = snapshot()
                elapsed = time.time() - started
                front = front_distance(final_state)
                sectors = final_state.get("sectors") or {}
                pose = final_state.get("pose") or {}
                yaw = pose.get("yaw")
                heading_drift = None if yaw is None else abs(norm_angle(float(yaw) - start_yaw))
                trace.append({"elapsed_s": round(elapsed, 3), "front": front,
                              "front_left": sectors.get("front_left"),
                              "front_right": sectors.get("front_right"),
                              "heading_drift_degrees": None if heading_drift is None else round(math.degrees(heading_drift), 2)})
                if not scan_ok(final_state):
                    reason = "scan_stale_or_missing"
                    break
                if not slam_ok(final_state) or heading_drift is None:
                    reason = "slam_invalid_during_straight_approach"
                    break
                if heading_drift > max_heading_drift:
                    reason = f"heading_drift:{math.degrees(heading_drift):.1f}deg"
                    break
                required = sector_values(final_state, ("front", "front_left", "front_right", "left", "right", "rear"))
                if required is None:
                    reason = "lidar_sector_missing"
                    break
                diagonal = min(required["front_left"], required["front_right"])
                side = min(required["left"], required["right"])
                if required["front"] < FOOTPRINT_FRONT_M or diagonal < FOOTPRINT_DIAGONAL_M or side < FOOTPRINT_SIDE_M:
                    reason = (f"footprint_clearance_breach:front={required['front']:.3f},"
                              f"diagonal={diagonal:.3f},side={side:.3f}")
                    capture_stop_decision(reason, "forward", final_state)
                    break
                if front is not None and front <= target_front:
                    reason = f"target_reached:{front:.3f}"
                    break
                time.sleep(poll_interval)
        except Exception as e:
            reason = "exception:" + repr(e)
            with state_lock:
                state["last_error"] = repr(e)
        finally:
            stop_burst(3)

    elapsed = time.time() - started
    reached = reason.startswith("target_reached") or reason.startswith("already_at_target")
    result = {"ok": reached, "mode": "forward_continuous_until", "target_front_m": target_front,
              "reason": reason, "commanded_s": round(elapsed, 2), "elapsed_s": round(elapsed, 2),
              "trace_tail": trace[-40:], "status": final_state}
    last_run = result
    remember("forward_continuous_done", reason=reason, commanded_s=round(elapsed, 2), target_front_m=target_front)
    return result


def guarded_slam_turn(turn="left", degrees=90.0, max_duration=MARK_TURN_TIMEOUT_S,
                      tolerance_degrees=5.0, poll_interval=0.05, step=None):
    """Hold one in-place yaw command through target angle; stop only on guard/target."""
    global last_run
    turn = str(turn).lower()
    if turn not in ("left", "right"):
        raise ValueError("turn must be 'left' or 'right'")
    degrees = max(10.0, min(float(degrees), 180.0))
    tolerance_degrees = max(2.0, min(float(tolerance_degrees), 15.0))
    max_duration = max(1.0, min(float(max_duration), 8.0))
    poll_interval = max(0.02, min(float(poll_interval), 0.20))
    required_progress = math.radians(max(10.0, degrees - tolerance_degrees))
    turn_step = max(30, min(50, int(step or 30)))
    started = time.monotonic()
    reason = "turn_timeout"
    trace = []
    guard = None
    action = "turnleft" if turn == "left" else "turnright"

    with motion_lock:
        initial = snapshot()
        final_state = initial
        pose = initial.get("pose") or {}
        if motion_is_cancelled():
            return {"ok": False, "mode": "guarded_slam_turn", "reason": "motion_cancelled",
                    "status": initial, "trace_tail": []}
        if not scan_ok(initial):
            return {"ok": False, "mode": "guarded_slam_turn", "reason": "scan_stale_or_missing_before_start",
                    "status": initial, "trace_tail": []}
        if not slam_ok(initial) or pose.get("yaw") is None:
            return {"ok": False, "mode": "guarded_slam_turn", "reason": "slam_invalid_before_start",
                    "status": initial, "trace_tail": []}
        required = sector_values(initial, ("front", "front_left", "front_right", "left", "right", "rear"))
        if required is None:
            return {"ok": False, "mode": "guarded_slam_turn", "reason": "lidar_sector_missing_before_start",
                    "status": initial, "trace_tail": []}
        if min(required.values()) < RECOVERY_TURN_START_M:
            nearest = min(required.values())
            reason = f"turn_start_clearance_rejected:{nearest:.3f}m<{RECOVERY_TURN_START_M:.3f}m"
            guard = capture_stop_decision(reason, action, initial)
            return {"ok": False, "mode": "guarded_slam_turn",
                    "reason": reason, "status": initial, "trace_tail": [], "stop_provenance": [guard]}

        start_yaw = float(pose["yaw"])
        window_started = started
        window_start_progress = 0.0
        try:
            # SDK turn is a persistent yaw register. Dispatch once and keep the
            # gait continuous while fresh LiDAR/SLAM are sampled independently.
            motor_send(action, step=turn_step)
            window_started = time.monotonic()
            while time.monotonic() - started < max_duration:
                if motion_is_cancelled():
                    reason = "motion_cancelled"
                    break
                final_state = snapshot()
                if not scan_ok(final_state):
                    reason = "scan_stale_during_turn"
                    guard = capture_stop_decision(reason, action, final_state)
                    break
                if not slam_ok(final_state):
                    reason = "slam_invalid_during_turn"
                    guard = capture_stop_decision(reason, action, final_state)
                    break
                required_sectors = sector_values(
                    final_state, ("front", "front_left", "front_right", "left", "right", "rear"))
                if required_sectors is None:
                    reason = "lidar_sector_missing_during_turn"
                    guard = capture_stop_decision(reason, action, final_state)
                    break
                nearest = min(required_sectors.values())
                if nearest < RECOVERY_TURN_SWEEP_M:
                    reason = f"clearance_too_close:{nearest:.3f}"
                    guard = capture_stop_decision(reason, action, final_state)
                    break
                pose = final_state.get("pose") or {}
                if pose.get("yaw") is None:
                    reason = "slam_pose_missing_during_turn"
                    guard = capture_stop_decision(reason, action, final_state)
                    break
                yaw = float(pose["yaw"])
                directed_delta = (yaw - start_yaw) if turn == "left" else (start_yaw - yaw)
                progress = directed_delta % math.tau
                if progress > math.pi:
                    progress -= math.tau
                elapsed = time.monotonic() - started
                trace.append({"elapsed_s": round(elapsed, 3), "yaw": round(yaw, 4),
                              "progress_degrees": round(math.degrees(progress), 2),
                              "nearest_m": round(nearest, 3)})
                if progress >= required_progress:
                    reason = f"target_reached:{math.degrees(progress):.1f}deg"
                    break
                if progress <= -TURN_WRONG_DIRECTION_ABORT_RAD:
                    reason = f"wrong_direction:{math.degrees(progress):.1f}deg"
                    guard = capture_stop_decision(reason, action, final_state)
                    break
                if elapsed - window_started >= TURN_PROGRESS_WINDOW_S:
                    window_delta = max(0.0, progress - window_start_progress)
                    if window_delta < TURN_PROGRESS_MIN_RAD:
                        reason = f"turn_no_progress_in_window:{math.degrees(window_delta):.1f}deg"
                        guard = capture_stop_decision(reason, action, final_state)
                        break
                    window_started = elapsed
                    window_start_progress = progress
                time.sleep(poll_interval)
        except AppPacketCollisionVeto as veto:
            reason = "app_packet_collision_veto"
            guard = veto.provenance
        except Exception as exc:
            reason = "exception:" + repr(exc)
            with state_lock:
                state["last_error"] = repr(exc)
        finally:
            if guard is None:
                stop_burst(3)
            else:
                observed_stop_burst(3, extra=(guard,))

    # Confirm the stopped pose over three fresh samples; a single snapshot can
    # catch gait sway or a delayed SLAM update and is not a settled measurement.
    final_state = snapshot()
    settled_yaws = []
    settle_error = None
    settle_deadline = time.monotonic() + TURN_SETTLE_MAX_S
    while len(settled_yaws) < TURN_SETTLE_SAMPLES and time.monotonic() <= settle_deadline:
        final_state = snapshot()
        if not scan_ok(final_state) or not slam_ok(final_state):
            settle_error = "settled_sensor_stale"
            break
        settled_sectors = sector_values(
            final_state, ("front", "front_left", "front_right", "left", "right", "rear"))
        if settled_sectors is None:
            settle_error = "settled_lidar_sector_missing"
            break
        if min(settled_sectors.values()) < RECOVERY_TURN_SWEEP_M:
            settle_error = "settled_clearance_below_turn_floor"
            break
        settled_pose = final_state.get("pose") or {}
        if settled_pose.get("yaw") is None:
            settle_error = "settled_pose_missing"
            break
        yaw = float(settled_pose["yaw"])
        if settled_yaws and abs(norm_angle(yaw - settled_yaws[-1])) > TURN_SETTLE_YAW_TOLERANCE_RAD:
            settled_yaws = [yaw]
        else:
            settled_yaws.append(yaw)
        if len(settled_yaws) < TURN_SETTLE_SAMPLES:
            time.sleep(min(poll_interval, max(0.0, settle_deadline - time.monotonic())))

    final_progress_degrees = None
    if len(settled_yaws) == TURN_SETTLE_SAMPLES:
        settled_yaw = settled_yaws[-1]
        if (guard is not None and final_state.get("moving") is not True and guard["stop_error"] is None
                and (guard["lease_id"] is None or final_state.get("motion_lease_id") == guard["lease_id"])):
            guard["settled_yaw"] = settled_yaw
            guard["settled_pose"] = pose_provenance(final_state)
        directed_settled_delta = (
            settled_yaw - start_yaw if turn == "left" else start_yaw - settled_yaw
        )
        final_progress_degrees = math.degrees(directed_settled_delta % math.tau)
        if final_progress_degrees > 180.0:
            final_progress_degrees -= 360.0
        trace.append({"elapsed_s": round(time.monotonic() - started, 3),
                      "progress_degrees": round(final_progress_degrees, 2),
                      "settled_samples": len(settled_yaws), "phase": "settled"})
    reached = (reason.startswith("target_reached") and
               final_progress_degrees is not None and
               final_progress_degrees >= math.degrees(required_progress))
    if reason.startswith("target_reached") and not reached:
        if settle_error:
            reason = "settled_verification_failed:" + settle_error
        elif final_progress_degrees is None:
            reason = "settled_pose_unstable"
        else:
            reason = f"settled_turn_below_minimum:{final_progress_degrees:.1f}deg"
    result = {"ok": reached, "mode": "guarded_slam_turn", "turn": turn,
              "target_degrees": degrees, "minimum_progress_degrees": math.degrees(required_progress),
              "measured_settled_degrees": final_progress_degrees,
              "settled_sample_count": len(settled_yaws), "settled_error": settle_error,
              "reason": reason, "elapsed_s": round(time.monotonic() - started, 2),
              "trace_tail": trace[-60:], "status": final_state,
              "stop_provenance": [] if guard is None else [guard],
              "control": "single_continuous_in_place_turn"}
    last_run = result
    remember("guarded_slam_turn_done", turn=turn, target_degrees=degrees,
             measured_settled_degrees=final_progress_degrees, reason=reason,
             elapsed_s=result["elapsed_s"])
    return result


def mark_object(target_front=MARK_TARGET_FRONT_M, max_duration=5.0, turn=MARK_TURN_DIRECTION,
                turn_duration=MARK_TURN_TIMEOUT_S, dry_run=False):
    """Approach a target, turn left 90 degrees, then lift the right leg."""
    target_front = max(MARK_MIN_FRONT_M, min(float(target_front), 1.0))
    max_duration = max(0.0, min(float(max_duration), 8.0))
    turn_timeout = max(1.0, min(float(turn_duration), 8.0))
    turn = str(turn).lower()
    if turn not in ("left", "right"):
        raise ValueError("turn must be 'left' or 'right'")
    plan = {"mode": "mark_object", "approach_mode": "continuous", "target_front_m": target_front, "max_duration_s": max_duration,
            "turn": turn, "turn_degrees": MARK_TURN_DEGREES, "turn_control": "guarded_slam_yaw", "turn_timeout_s": turn_timeout,
            "marking_side": "right", "trick": resolve_trick(name="pee")}
    if dry_run:
        remember("mark_object_dry_run", plan=plan)
        return {"ok": True, "dry_run": True, "plan": plan, "status": snapshot()}
    steps = []
    initial = snapshot()
    initial_slam = initial.get("slam") or {}
    if not slam_ok(initial):
        result = {"ok": False, "mode": "mark_object", "reason": "slam_invalid_before_approach", "steps": steps, "status": initial}
        remember("mark_object_abort", reason=result["reason"])
        return result
    approach = forward_continuous_until(target_front=target_front, max_duration=max_duration, min_target=MARK_MIN_FRONT_M)
    steps.append({"step": "approach", "result": approach})
    snap = snapshot()
    required = sector_values(snap, ("front", "front_left", "front_right", "left", "right", "rear"))
    if required is None:
        result = {"ok": False, "mode": "mark_object", "reason": "lidar_sector_missing_after_approach", "steps": steps, "status": snap}
        remember("mark_object_abort", reason=result["reason"])
        return result
    front = required["front"]
    diagonal_clearance = min(required[name] for name in ("front_left", "front_right"))
    side_clearance = min(required[name] for name in ("left", "right"))
    if motion_is_cancelled():
        stop_burst(3)
        result = {"ok": False, "mode": "mark_object", "reason": "motion_cancelled", "steps": steps, "status": snap}
        remember("mark_object_abort", reason=result["reason"], front=front)
        return result
    if (not approach.get("ok") or front is None or front < MARK_MIN_FRONT_M or
            diagonal_clearance < FOOTPRINT_DIAGONAL_M or side_clearance < FOOTPRINT_SIDE_M):
        stop_burst(3)
        if not approach.get("ok"):
            reason = "approach_failed:" + str(approach.get("reason"))
        elif diagonal_clearance < FOOTPRINT_DIAGONAL_M or side_clearance < FOOTPRINT_SIDE_M:
            reason = f"unsafe_footprint_clearance:diagonal={diagonal_clearance:.3f},side={side_clearance:.3f}"
        else:
            reason = "unsafe_after_approach"
        result = {"ok": False, "mode": "mark_object", "reason": reason, "steps": steps, "status": snap}
        remember("mark_object_abort", reason=result["reason"], front=front, side_clearance=side_clearance)
        return result
    turn_result = guarded_slam_turn(turn=turn, degrees=MARK_TURN_DEGREES, max_duration=turn_timeout)
    steps.append({"step": "turn", "result": turn_result})
    if not turn_result.get("ok") or motion_is_cancelled():
        stop_burst(3)
        result = {"ok": False, "mode": "mark_object", "reason": "motion_cancelled" if motion_is_cancelled() else "turn_failed:" + str(turn_result.get("reason")), "steps": steps, "status": snapshot()}
        remember("mark_object_abort", reason=result["reason"])
        return result
    pee_result = sdk_trick(name="pee")
    steps.append({"step": "pee", "result": pee_result})
    reset_result = sdk_trick(name="reset") if pee_result.get("ok") and not motion_is_cancelled() else {"ok": False, "reason": "skipped"}
    steps.append({"step": "reset", "result": reset_result})
    ok = bool(pee_result.get("ok") and reset_result.get("ok") and not motion_is_cancelled())
    result = {"ok": ok, "mode": "mark_object", "reason": None if ok else "gesture_failed_or_cancelled", "steps": steps, "status": snapshot()}
    remember("mark_object_done", ok=ok)
    return result


def handler_failure_requires_stop(path: str, error: BaseException) -> bool:
    """Keep observation and response-transport failures out of motor control."""
    if isinstance(error, (BrokenPipeError, ConnectionResetError)):
        return False
    return path not in {"/frame.jpg", "/camera.jpg", "/mission/bias", "/audio/play"}


MAX_AUDIO_BYTES = 2_000_000
DEFAULT_AUDIO_GAIN = 3.0


def play_bridge_audio(audio: bytes, gain: float) -> float:
    """No motor/SDK access. Fail unless both converter and ALSA confirm completion."""
    listing = subprocess.run(['aplay', '-l'], capture_output=True, text=True,
                             check=True, timeout=5).stdout
    cards = re.findall(r'^card (\d+): .*Headphones.*$', listing, re.I | re.M)
    if len(cards) != 1:
        raise RuntimeError('analog Headphones card unavailable or ambiguous')
    card = cards[0]
    subprocess.run(['amixer', '-c', card, 'set', 'Headphone', '100%', 'unmute'],
                   capture_output=True, check=True, timeout=5)
    filter_chain = f'highpass=f=300,volume={gain:.3f},alimiter=limit=0.95:level=0'
    wav = subprocess.run(['ffmpeg', '-hide_banner', '-loglevel', 'error',
                          '-i', 'pipe:0', '-filter:a', filter_chain, '-t', '30',
                          '-ar', '24000', '-ac', '1', '-f', 'wav', 'pipe:1'],
                         input=audio, capture_output=True, check=True, timeout=15).stdout
    if not 44 <= len(wav) <= 2_000_000:
        raise RuntimeError('converted audio missing or too large')
    play_start = time.time()  # Software launch timestamp, not acoustic onset.
    subprocess.run(['aplay', '-q', '-D', f'plughw:{card},0'], input=wav,
                   capture_output=True, check=True, timeout=36)
    return play_start


def admit_stationary_audio(expected):
    """Consume an idle token, not a lease; never hold a motor lock across audio I/O."""
    global _idle_gesture_preflight
    with mission_lock, motion_owner_lock:
        if (_stop_in_progress != 0 or _active_motion_lease is not None
                or _active_mission is not None or not _idle_preflight_matches(expected)):
            return None
        with state_lock:
            if not _stationary_audio_posture(state):
                return None
            stamp = (BOOT_ID, _motion_lease_sequence, _last_stop_seq)
        _idle_gesture_preflight = None
        return stamp


def audio_authority_unchanged(stamp):
    with motion_owner_lock, state_lock:
        return (_stop_in_progress == 0 and _active_motion_lease is None
                and _stationary_audio_posture(state)
                and stamp == (BOOT_ID, _motion_lease_sequence, _last_stop_seq))


class Handler(BaseHTTPRequestHandler):
    server_version = "BEEPBridge/0.5"

    def handle_audio_play(self, parsed):
        if not audio_playback_lock.acquire(blocking=False):
            self.send_json({"ok": False, "error": "audio playback busy"}, 409)
            return
        started = time.monotonic()
        try:
            mime = self.headers.get('Content-Type', '').split(';', 1)[0].strip().lower()
            if mime not in ('audio/wav', 'audio/mpeg') or self.headers.get('Transfer-Encoding'):
                self.send_json({"ok": False, "error": "expected fixed-length audio/wav or audio/mpeg"}, 415)
                return
            length = self.headers.get('Content-Length', '')
            if not length.isascii() or not length.isdecimal() or not int(length):
                self.send_json({"ok": False, "error": "positive Content-Length required"}, 400)
                return
            if int(length) > MAX_AUDIO_BYTES:
                self.send_json({"ok": False, "error": "audio body exceeds 2000000 bytes"}, 413)
                return
            values = parse_qs(parsed.query, keep_blank_values=True)
            if set(values) - {'gain'} or len(values.get('gain', [])) > 1:
                self.send_json({"ok": False, "error": "only one gain parameter is supported"}, 400)
                return
            try:
                gain = float(values['gain'][0]) if 'gain' in values else DEFAULT_AUDIO_GAIN
            except ValueError:
                gain = float('nan')
            if not math.isfinite(gain):
                self.send_json({"ok": False, "error": "gain must be finite"}, 400)
                return
            gain = max(0.5, min(6.0, gain))
            self.connection.settimeout(8)
            audio = self.rfile.read(int(length))
            if len(audio) != int(length):
                self.send_json({"ok": False, "error": "incomplete audio body"}, 400)
                return
            boot_id, token, turn_id = (self.headers.get_all(k, []) for k in
                                     ('X-BEEP-Boot-ID', 'X-BEEP-Idle-Token', 'X-BEEP-Audio-Turn-ID'))
            if len(boot_id) != 1 or len(token) != 1:
                self.send_json({"ok": False, "error": "stationary preflight required"}, 409)
                return
            if len(turn_id) != 1 or not re.fullmatch(r'[A-Za-z0-9._:-]{1,128}', turn_id[0]):
                self.send_json({"ok": False, "error": "one valid audio turn ID required"}, 400)
                return
            stamp = admit_stationary_audio({"boot_id": boot_id[0], "token": token[0]})
            if stamp is None:
                self.send_json({"ok": False, "error": "stationary preflight expired or owner changed"}, 409)
                return
            with state_lock:
                state['audio_playback_sequence'] += 1
                state['audio_playback_active'] = True
            try:
                play_start = play_bridge_audio(audio, gain)
            finally:
                with state_lock:
                    state['audio_playback_active'] = False

            self.send_json({"ok": True, "audio_confirmed": audio_authority_unchanged(stamp),
                            "boot_id": stamp[0], "turn_id": turn_id[0],
                            "bridge_play_start": play_start, "bridge_play_start_quality": "software_only",
                            "elapsed_s": round(time.monotonic() - started, 3)})
        except (BrokenPipeError, ConnectionResetError):
            pass  # Lost receipt; never attempt playback (or a second response) again.
        except (subprocess.TimeoutExpired, socket.timeout):
            self.send_json({"ok": False, "error": "audio playback timed out"}, 504)
        except (subprocess.CalledProcessError, OSError, RuntimeError):
            self.send_json({"ok": False, "error": "audio conversion or playback failed"}, 502)
        finally:
            audio_playback_lock.release()

    def log_message(self, fmt, *args):
        sys.stderr.write("%s - - [%s] %s\n" % (self.address_string(), self.log_date_time_string(), fmt % args))

    def read_json(self):
        n = int(self.headers.get("content-length", "0") or 0)
        if n <= 0:
            return {}
        return json.loads(self.rfile.read(n).decode("utf-8"))

    def send_json(self, obj, code=200):
        data = json.dumps(obj, sort_keys=True, indent=2).encode("utf-8")
        self.send_response(code)
        self.send_header("content-type", "application/json")
        self.send_header("content-length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def send_bytes(self, data: bytes, content_type="application/octet-stream", code=200):
        self.send_response(code)
        self.send_header("content-type", content_type)
        self.send_header("content-length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        p = urlparse(self.path)
        qs = parse_qs(p.query)
        try:
            if p.path == "/health":
                self.send_json({"ok": True, "name": "beep_bridge", "status": snapshot()})
            elif p.path == "/status":
                self.send_json(snapshot(full=(qs.get("full") or ["0"])[0] == "1"))
            elif p.path == "/last_run":
                self.send_json({"last_run": last_run})
            elif p.path == "/mission":
                self.send_json(mission_readback_with_preflight(for_audio=qs.get("preflight") == ["audio"]))
            elif p.path == "/config":
                self.send_json({"version": state["version"], "semantic_execution_enabled": False,
                                "audio_playback": {"endpoint": "POST /audio/play", "stationary_preflight_required": True},
                                "clearance_profile": CLEARANCE_PROFILE,
                                "motor_backend": MOTOR_BACKEND, "sdk_step_default": SDK_STEP_DEFAULT, "sdk_gait": SDK_GAIT, "sdk_pace": SDK_PACE,
                                "sdk_body_height": SDK_BODY_HEIGHT, "sdk_shoulder_yaw": SDK_SHOULDER_YAW, "sdk_imu": SDK_IMU,
                                "app_host": HOST, "app_port": APP_PORT, "camera_url": CAMERA_URL,
                                "http_port": HTTP_PORT, "max_move_s": MAX_MOVE_S, "forward_until_max_s": FORWARD_UNTIL_MAX_S,
                                "front_stop_m": FRONT_STOP_M, "side_stop_m": SIDE_STOP_M, "hard_clearance_m": HARD_CLEARANCE_M,
                                "footprint_clearance_m": {"front": FOOTPRINT_FRONT_M, "front_diagonal": FOOTPRINT_DIAGONAL_M,
                                                           "side": FOOTPRINT_SIDE_M, "rear": FOOTPRINT_REAR_M,
                                                           "side_steer": SIDE_STEER_M,
                                                           "forward_corridor": FORWARD_CORRIDOR_M,
                                                           "turn_sweep": TURN_SWEEP_M,
                                                           "turn_start_clearance": TURN_START_CLEARANCE_M,
                                                           "early_diagonal_turn": EARLY_DIAGONAL_TURN_M,
                                                           "recovery_turn_start": RECOVERY_TURN_START_M,
                                                           "recovery_turn_abort": RECOVERY_TURN_SWEEP_M,
                                                           "map_radius": ROBOT_FOOTPRINT_RADIUS_M},
                                "motion_control": {
                                    "reverse_mode": "single_continuous_command",
                                    "reverse_step": REVERSE_ESCAPE_STEP,
                                    "reverse_duration_max_s": REVERSE_ESCAPE_MAX_S,
                                    "reverse_gain_target_m": ESCAPE_CLEARANCE_GAIN_M,
                                    "reverse_front_loss_max_m": BACKOFF_MAX_FRONT_LOSS_M,
                                    "reverse_yaw_abort_deg": math.degrees(BACKOFF_MAX_HEADING_DRIFT_RAD),
                                    "turn_mode": "single_continuous_in_place_command",
                                    "turn_minimum_progress_deg": 10.0,
                                    "turn_settle_samples": TURN_SETTLE_SAMPLES,
                                    "turn_settle_yaw_tolerance_deg": math.degrees(TURN_SETTLE_YAW_TOLERANCE_RAD),
                                    "turn_settle_max_s": TURN_SETTLE_MAX_S,
                                    "turn_progress_window_s": TURN_PROGRESS_WINDOW_S,
                                    "turn_progress_min_deg": math.degrees(TURN_PROGRESS_MIN_RAD),
                                    "turn_wrong_direction_abort_deg": math.degrees(TURN_WRONG_DIRECTION_ABORT_RAD),
                                    "turn_recovery_limit": 2},
                                "scan_stale_s": SCAN_STALE_S, "sdk_error": sdk_error, "map_dir": str(MAP_DIR), "map_resolution_m": MAP_RES_M, "map_size_m": MAP_SIZE_M, "explore_safe_front_m": EXPLORE_SAFE_FRONT_M, "explore_safe_side_m": EXPLORE_SAFE_SIDE_M, "pose_mode": "guarded_cartographer_slam", "local_map": True,
                                "maps": {"authoritative_slam_grid": "/slam_map", "bridge_trace": "/map?full=1", "robot_frame_scan": "/local_map"},
                                "tricks": {"count": len(TRICK_ACTIONS), "endpoint": "/actions", "settle_s_default": TRICK_SETTLE_S},
                                "posture_control": {"endpoint": "POST /posture", "sit_action_id": POSTURE_ACTIONS["sit"],
                                                    "stand_action_id": POSTURE_ACTIONS["stand"], "hardware_verified": False},
                                "motion_ownership": "exclusive_per_run_nonqueueing", "busy_status": 409,
                                "autonomous_mission": {"start": "POST /mission/start", "status": "GET /mission", "cancel": "POST /mission/cancel", "bias": "POST /mission/bias", "modes": ["coverage", "local", "frontier"]},
                                "slam_usable_requires": ["fresh_guarded_pose", "fresh_nonempty_occupancy_map"]})
            elif p.path == "/motion/profile":
                self.send_json({"ok": True, "profile": motion_profile_snapshot(),
                                "constraint": "stationary_only"})
            elif p.path == "/events":
                self.send_json({"events": list(events)[-80:]})
            elif p.path in ("/actions", "/tricks"):
                self.send_json(tricks_payload())
            elif p.path == "/scan":
                snap = snapshot()
                self.send_json({"sectors": snap.get("sectors", {}), "scan_age_s": snap.get("scan_age_s"), "scan_count": snap.get("scan_count")})
            elif p.path == "/local_map":
                self.send_json({"summary": local_map_summary(), "note": "robot-frame local map; safe for immediate obstacle decisions"})
            elif p.path == "/local_map.svg":
                self.send_bytes(local_map_svg(), "image/svg+xml")
            elif p.path == "/map":
                self.send_json({"summary": map_summary(room_map), "map": room_map if (qs.get("full") or ["0"])[0] == "1" else None})
            elif p.path == "/slam_map":
                self.send_json(slam_map_snapshot())
            elif p.path == "/map.svg":
                self.send_bytes(map_svg(room_map), "image/svg+xml")
            elif p.path == "/pose":
                self.send_json({"pose": pose_copy()})
            elif p.path == "/map_reset":
                name = (qs.get("name") or ["room"])[0]
                reset_pose()
                ensure_room_map(name=name, reset=True)
                update_map_from_scan(room_map)
                self.send_json({"ok": True, "summary": map_summary(room_map)})
            elif p.path == "/observe":
                snap = snapshot()
                self.send_json({"status": snap, "map": map_summary(room_map), "camera": {"url": "/frame.jpg", "last_frame_at": snap.get("last_frame_at"), "last_frame_bytes": snap.get("last_frame_bytes")}})
            elif p.path in ("/frame.jpg", "/camera.jpg"):
                jpg = capture_frame(timeout=float((qs.get("timeout") or ["4"])[0]))
                self.send_bytes(jpg, "image/jpeg")
            elif p.path == "/stop":
                err = request_stop("http_get")
                self.send_json({"ok": err is None, "error": err, "status": snapshot()})
            elif p.path == "/move":
                action = (qs.get("action") or ["stop"])[0]
                duration = float((qs.get("duration") or ["0.2"])[0])
                step = (qs.get("step") or [None])[0]
                if str(action).lower() == "stop":
                    self.send_json(run_action(action, duration, step=step))
                else:
                    self.send_json(run_owned_motion("http_get_move", lambda: run_action(action, duration, step=step), max_duration=duration + 1.0))
            elif p.path == "/supervised_move":
                action = (qs.get("action") or ["backward"])[0]
                duration = float((qs.get("duration") or ["0.8"])[0])
                self.send_json(run_owned_motion("http_get_supervised_move", lambda: run_supervised_calibration(action, duration), max_duration=min(duration, 1.2) + 1.0))
            elif p.path in ("/action", "/trick"):
                name = (qs.get("name") or qs.get("action") or qs.get("trick") or [None])[0]
                action_id = (qs.get("id") or qs.get("action_id") or [None])[0]
                dry = truthy((qs.get("dry_run") or qs.get("dry") or ["0"])[0])
                settle = (qs.get("settle_s") or qs.get("duration") or [None])[0]
                async_requested = truthy((qs.get("async") or ["0"])[0]) or not truthy((qs.get("wait") or ["1"])[0])
                if async_requested and not dry:
                    self.send_json({"ok": False, "error": "asynchronous gestures are disabled; use a synchronous owned motion lease"}, 400)
                elif resolve_trick(name=name, action_id=action_id)["id"] in POSTURE_ACTION_IDS:
                    self.send_json({"ok": False, "error": "use POST /posture for sit/stand"}, 400)
                elif dry:
                    self.send_json(sdk_trick(name=name, action_id=action_id, dry_run=True, settle_s=settle))
                else:
                    settle_limit = 8.0 if settle is None else min(8.0, max(0.0, float(settle)))
                    resolved = resolve_trick(name=name, action_id=action_id)
                    sensitive = True  # Generic SDK action has unmeasured physical aftermath.
                    self.send_json(run_owned_gesture("http_get_trick", lambda: sdk_trick(name=name, action_id=action_id, dry_run=False, settle_s=settle),
                        max_duration=settle_limit + 2.0, posture_sensitive=sensitive))
            elif p.path == "/mark_object":
                dry = (qs.get("dry_run") or qs.get("dry") or ["0"])[0] in ("1", "true", "yes")
                target_front = float((qs.get("target_front") or [str(MARK_TARGET_FRONT_M)])[0])
                approach_s = float((qs.get("max_duration") or ["5.0"])[0])
                turn = (qs.get("turn") or [MARK_TURN_DIRECTION])[0]
                turn_timeout = float((qs.get("turn_duration") or [str(MARK_TURN_TIMEOUT_S)])[0])
                callback = lambda: mark_object(target_front=target_front, max_duration=approach_s, turn=turn, turn_duration=turn_timeout, dry_run=dry)
                if dry:
                    self.send_json(callback())
                else:
                    self.send_json(run_owned_motion("http_get_mark_object", callback, max_duration=approach_s + turn_timeout + 12.0))
            elif p.path in ("/slam_turn", "/guarded_turn"):
                dry = truthy((qs.get("dry_run") or qs.get("dry") or ["0"])[0])
                turn = (qs.get("turn") or ["left"])[0]
                degrees = float((qs.get("degrees") or ["90"])[0])
                timeout_s = float((qs.get("max_duration") or [str(MARK_TURN_TIMEOUT_S)])[0])
                if dry:
                    self.send_json({"ok": True, "dry_run": True, "plan": {"mode": "guarded_slam_turn", "turn": turn, "degrees": degrees, "max_duration_s": timeout_s}, "status": snapshot()})
                else:
                    self.send_json(run_owned_motion("http_get_guarded_slam_turn", lambda: guarded_slam_turn(turn=turn, degrees=degrees, max_duration=timeout_s), max_duration=timeout_s + 1.0))
            elif p.path in ("/forward_until", "/learned_forward", "/approach_front"):
                duration = float((qs.get("max_duration") or ["8.0"])[0])
                callback = lambda: forward_until(
                    target_front=float((qs.get("target_front") or qs.get("target") or ["0.10"])[0]), max_duration=duration,
                    pulse=float((qs.get("pulse") or ["0.45"])[0]), stall_window=int((qs.get("stall_window") or ["5"])[0]),
                    stall_delta=float((qs.get("stall_delta") or ["0.03"])[0]), reorient=(qs.get("reorient") or ["1"])[0] != "0")
                self.send_json(run_owned_motion("http_get_forward_until", callback, max_duration=duration + 2.0))
            elif p.path in ("/explore_room", "/explore"):
                duration = float((qs.get("max_duration") or ["30"])[0])
                callback = lambda: explore_room(name=(qs.get("name") or ["room"])[0], max_duration=duration,
                    reset_map=(qs.get("reset") or ["0"])[0] == "1", save=(qs.get("save") or ["1"])[0] != "0",
                    rotate_scan=(qs.get("rotate_scan") or ["1"])[0] != "0")
                self.send_json(run_owned_motion("http_get_explore_room", callback, max_duration=duration + 5.0))
            elif p.path in ("/lidar_walk", "/demo_walk"):
                duration = float((qs.get("max_duration") or ["60"])[0])
                callback = lambda: lidar_walk(max_duration=duration, save=(qs.get("save") or ["1"])[0] != "0")
                self.send_json(run_owned_motion("http_get_lidar_walk", callback, max_duration=duration + 2.0))
            elif p.path in ("/coverage_explore", "/explore_coverage"):
                duration = float((qs.get("max_duration") or ["600"])[0])
                callback = lambda: lidar_walk(max_duration=duration, save=(qs.get("save") or ["1"])[0] != "0", coverage_goal=True,
                    min_duration=float((qs.get("min_duration") or ["60"])[0]), coverage_window=float((qs.get("coverage_window") or ["45"])[0]),
                    min_growth_cells=int((qs.get("min_growth_cells") or ["150"])[0]))
                self.send_json(run_owned_motion("http_get_coverage_explore", callback, max_duration=min(duration + 2.0, 600.0)))
            elif p.path in ("/frontier_explore", "/dog_explore", "/explore_frontiers"):
                seed_value = (qs.get("seed") or [None])[0]
                dry = truthy((qs.get("dry_run") or qs.get("dry") or ["0"])[0])
                duration = float((qs.get("max_duration") or ["60"])[0])
                callback = lambda: frontier_explore(name=(qs.get("name") or ["dog_frontier"])[0], max_duration=duration,
                    chaos=float((qs.get("chaos") or ["0.45"])[0]), seed=None if seed_value in (None, "") else int(seed_value),
                    save=(qs.get("save") or ["1"])[0] != "0", dry_run=dry)
                self.send_json(callback() if dry else run_owned_motion("http_get_frontier_explore", callback, max_duration=duration + 2.0))
            else:
                self.send_json({"error": "not found", "paths": ["/health", "/status", "/mission", "/last_run", "/config", "/events", "/scan", "/observe", "/frame.jpg", "/stop", "/move", "/actions", "/action", "/mark_object", "/slam_turn", "/forward_until", "/explore_room", "/lidar_walk", "/frontier_explore", "/coverage_explore", "/map", "/slam_map", "/map.svg", "/local_map", "/local_map.svg", "/pose"]}, 404)
        except MotionBusy as e:
            lease = active_motion_lease()
            self.send_json({"ok": False, "error": str(e), "busy": True,
                            "active_lease": None if lease is None else {"id": lease.lease_id, "source": lease.source}}, 409)
        except Exception as e:
            with state_lock:
                state["last_error"] = repr(e)
            stop_required = handler_failure_requires_stop(p.path, e)
            remember("handler_exception", path=p.path, error=repr(e), stop_required=stop_required)
            if stop_required:
                try:
                    request_stop("handler_exception")
                except Exception:
                    pass
            try:
                self.send_json({"ok": False, "error": repr(e), "status": snapshot()}, 500)
            except (BrokenPipeError, ConnectionResetError):
                pass

    def do_POST(self):
        p = urlparse(self.path)
        if p.path == "/audio/play":
            self.handle_audio_play(p)
            return
        try:
            body = self.read_json()
            if p.path == "/stop":
                err = request_stop("http_post")
                self.send_json({"ok": err is None, "error": err, "status": snapshot()})
            elif p.path == "/mission/start":
                result = start_autonomous_mission(
                    mode=body.get("mode", "coverage"),
                    duration_s=body.get("duration_s", body.get("duration", 180.0)),
                    save=bool(body.get("save", False)),
                    min_duration=body.get("min_duration", body.get("duration_s", body.get("duration", 180.0))),
                    coverage_window=body.get("coverage_window", 45.0),
                    min_growth_cells=body.get("min_growth_cells", 150),
                    chaos=body.get("chaos", 0.45),
                )
                self.send_json(result, 202 if result.get("accepted") else (409 if result.get("busy") else 412))
            elif p.path == "/mission/bias":
                result = set_mission_bias(body)
                self.send_json(result, 202 if result.get("accepted") else
                               (400 if result.get("reason") == "invalid_or_unbounded_bias" else 409))
            elif p.path == "/mission/cancel":
                result = cancel_autonomous_mission(body.get("mission_id"), source="http_mission_cancel", lease_id=body.get("lease_id"))
                self.send_json(result, 200 if result.get("ok") else 409)
            elif p.path == "/motion/profile":
                result = configure_stationary_posture(
                    body_height=body.get("body_height"), shoulder_yaw=body.get("shoulder_yaw"),
                    imu=body.get("imu"), apply=body.get("apply", True))
                self.send_json(result)
            elif p.path == "/posture":
                if type(body) is not dict or set(body) != {"posture"} or body["posture"] not in ("sit", "stand"):
                    self.send_json({"ok": False, "error": "expected exactly {'posture': 'sit'|'stand'}"}, 400)
                else:
                    result = change_posture(body["posture"])
                    self.send_json(result, 200 if result["ok"] else 409)
            elif p.path == "/move":
                action = body.get("action", "stop")
                duration = float(body.get("duration", 0.2))
                callback = lambda: run_action(action, duration, step=body.get("step"))
                self.send_json(callback() if str(action).lower() == "stop" else run_owned_motion("http_post_move", callback, max_duration=duration + 1.0))
            elif p.path in ("/action", "/trick"):
                async_requested = bool(body.get("async", False)) or body.get("wait", True) is False
                dry = bool(body.get("dry_run", body.get("dry", False)))
                settle = body.get("settle_s", body.get("duration"))
                callback = lambda: sdk_trick(name=body.get("name", body.get("action", body.get("trick"))),
                    action_id=body.get("id", body.get("action_id")), dry_run=dry, settle_s=settle)
                if async_requested and not dry:
                    self.send_json({"ok": False, "error": "asynchronous gestures are disabled; use a synchronous owned motion lease"}, 400)
                elif resolve_trick(name=body.get("name", body.get("action", body.get("trick"))),
                                   action_id=body.get("id", body.get("action_id")))["id"] in POSTURE_ACTION_IDS:
                    self.send_json({"ok": False, "error": "use POST /posture for sit/stand"}, 400)
                elif dry:
                    self.send_json(callback())
                else:
                    settle_limit = 8.0 if settle is None else min(8.0, max(0.0, float(settle)))
                    resolved = resolve_trick(name=body.get("name", body.get("action", body.get("trick"))),
                                             action_id=body.get("id", body.get("action_id")))
                    sensitive = True  # Generic SDK action has unmeasured physical aftermath.
                    self.send_json(run_owned_gesture("http_post_trick", callback,
                        max_duration=settle_limit + 2.0, posture_sensitive=sensitive,
                        expected_release=body.get("release") if "release" in body else None,
                        expected_preflight=(body.get("stationary_preflight", {})
                                            if "stationary_preflight" in body else None)))
            elif p.path == "/mark_object":
                dry = bool(body.get("dry_run", body.get("dry", False)))
                approach_s = float(body.get("max_duration", 5.0))
                turn_timeout = float(body.get("turn_duration", MARK_TURN_TIMEOUT_S))
                callback = lambda: mark_object(target_front=float(body.get("target_front", MARK_TARGET_FRONT_M)), max_duration=approach_s,
                    turn=body.get("turn", MARK_TURN_DIRECTION), turn_duration=turn_timeout, dry_run=dry)
                self.send_json(callback() if dry else run_owned_motion("http_post_mark_object", callback, max_duration=approach_s + turn_timeout + 12.0))
            elif p.path in ("/slam_turn", "/guarded_turn"):
                dry = bool(body.get("dry_run", body.get("dry", False)))
                turn = body.get("turn", "left")
                degrees = float(body.get("degrees", 90.0))
                timeout_s = float(body.get("max_duration", MARK_TURN_TIMEOUT_S))
                callback = lambda: guarded_slam_turn(turn=turn, degrees=degrees, max_duration=timeout_s)
                if dry:
                    self.send_json({"ok": True, "dry_run": True, "plan": {"mode": "guarded_slam_turn", "turn": turn, "degrees": degrees, "max_duration_s": timeout_s}, "status": snapshot()})
                else:
                    self.send_json(run_owned_motion("http_post_guarded_slam_turn", callback, max_duration=timeout_s + 1.0))
            elif p.path in ("/forward_until", "/learned_forward", "/approach_front"):
                duration = float(body.get("max_duration", 8.0))
                callback = lambda: forward_until(target_front=float(body.get("target_front", body.get("target", 0.10))), max_duration=duration,
                    pulse=float(body.get("pulse", 0.45)), stall_window=int(body.get("stall_window", 5)),
                    stall_delta=float(body.get("stall_delta", 0.03)), min_target=float(body.get("min_target", 0.08)), reorient=bool(body.get("reorient", True)))
                self.send_json(run_owned_motion("http_post_forward_until", callback, max_duration=duration + 2.0))
            elif p.path in ("/explore_room", "/explore"):
                duration = float(body.get("max_duration", 30.0))
                callback = lambda: explore_room(name=body.get("name", "room"), max_duration=duration, reset_map=bool(body.get("reset", False)),
                    save=bool(body.get("save", True)), rotate_scan=bool(body.get("rotate_scan", True)))
                self.send_json(run_owned_motion("http_post_explore_room", callback, max_duration=duration + 5.0))
            elif p.path in ("/frontier_explore", "/dog_explore", "/explore_frontiers"):
                dry = bool(body.get("dry_run", body.get("dry", False)))
                duration = float(body.get("max_duration", 60.0))
                callback = lambda: frontier_explore(name=body.get("name", "dog_frontier"), max_duration=duration,
                    chaos=float(body.get("chaos", 0.45)), seed=body.get("seed"), save=bool(body.get("save", True)), dry_run=dry)
                self.send_json(callback() if dry else run_owned_motion("http_post_frontier_explore", callback, max_duration=duration + 2.0))
            elif p.path == "/map_reset":
                reset_pose(float(body.get("x", 0.0)), float(body.get("y", 0.0)), float(body.get("yaw", 0.0)))
                ensure_room_map(name=body.get("name", "room"), reset=True)
                update_map_from_scan(room_map)
                self.send_json({"ok": True, "summary": map_summary(room_map)})
            else:
                self.send_json({"error": "not found"}, 404)
        except MotionBusy as e:
            lease = active_motion_lease()
            self.send_json({"ok": False, "error": str(e), "busy": True,
                            "active_lease": None if lease is None else {"id": lease.lease_id, "source": lease.source}}, 409)
        except Exception as e:
            with state_lock:
                state["last_error"] = repr(e)
            stop_required = handler_failure_requires_stop(p.path, e)
            remember("handler_exception", path=p.path, error=repr(e), stop_required=stop_required)
            if stop_required:
                try:
                    request_stop("handler_exception")
                except Exception:
                    pass
            try:
                self.send_json({"ok": False, "error": repr(e), "status": snapshot()}, 500)
            except (BrokenPipeError, ConnectionResetError):
                pass


def initialize_app_startup():
    """Wait for the actual app STOP path, not Type=simple service activation."""
    with state_lock:
        state["startup_app_stop_confirmed"] = False
        state["posture_uncertain"] = True
    error = None
    for attempt in range(1, 7):
        error = stop_burst(1, app_startup_only=True)
        if error is None:
            with state_lock:
                # The supported flat-floor controller starts standing. A
                # startup STOP does not move it or acknowledge a pose action.
                if not _fall_suspected(state.get("sectors") or {}):
                    state["posture"] = "standing"
                    state["posture_action_acknowledged"] = False
                    state["posture_uncertain"] = False
            remember("startup_app_ready", attempts=attempt)
            return True
        if attempt != 6:
            time.sleep(.5)
    remember("startup_app_unavailable", attempts=6, error=error)
    return False  # Serve diagnostics without arming motion/posture.


def main():
    MAP_DIR.mkdir(parents=True, exist_ok=True)
    threading.Thread(target=ros_thread, daemon=True).start()
    if MOTOR_BACKEND == "app":
        if initialize_app_startup():
            setup_camera_mode()
    else:
        stop_burst(1)
        setup_camera_mode()
    httpd = ThreadingHTTPServer((HTTP_BIND, HTTP_PORT), Handler)
    if MOTOR_BACKEND == "sdk":
        try:
            sdk_init()
        except Exception:
            pass
    print(f"BEEP bridge {state['version']} listening on {HTTP_BIND}:{HTTP_PORT}, backend={MOTOR_BACKEND}, app={HOST}:{APP_PORT}, camera={CAMERA_URL}", flush=True)
    httpd.serve_forever()


if __name__ == "__main__":
    main()
