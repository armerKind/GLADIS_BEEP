# 2026-12-30 — Stationary LiveLifeLoop smoke preflight (blocked)

**Outcome:** Preflight only. No deployment, service restart, posture or motion command, bridge write, camera read, or provider call. The text and vision smoke tests did not run.

## Read-only telemetry

Six alternating `GET /mission` and `GET /status` samples over Tailscale at 12:07:26–12:07:29 CET reported `moving=false`, `motion_lease_id=null`, `semantic_execution_enabled=false`, and `posture_uncertain=true`. No active mission was reported. All six LiDAR sectors were present and fresh; scan count advanced from 1523 to 1550 and sampled scan age was 0.012–0.074 s.

SLAM map revision 0 reported `verified`, but all six samples had `usable=false` and `pose_valid=false`, with `usable_reason=pose_guard_invalid` and `pose_guard_reason=stationary_drift`. The map revision alone does not satisfy the observer gate. The diagnostic is not evidence that the hardware physically moved.

## Deployment and smoke gates

- The authorized target is `beep_bridge/beep_bridge.py` from `4b29764a27e00376c0e9e871bacadef8d105997c`, identical to the bridge source in `59d210a`. Exact source SHA-256: `02a914882485ef8497cf0dca4133b229714ac22aabc370a61edbc28c70035d57`. The staged local copy compiled. The running bridge reported `0.22.19-backoff-turn-handoff`; this string alone does not identify the installed source digest.
- Tailscale SSH required interactive reauthorization. The alternate Jupyter endpoint was reachable, but authenticated access over the Tailscale origin was not established. No remote files or services were changed.
- **A — text only:** Not run. Requires the exact deployed source, restart of `beep-bridge.service` only, and fresh readback proving stopped/unowned, fresh LiDAR and usable verified SLAM.
- **B — vision:** Not run. Requires the same stationary gates and separate operator confirmation that the lens cap is off and the room is clear for a snapshot upload. No real JPEG, latency, or proposal admission measurement exists for this attempt.

## Follow-up after SSH authorization

Tailscale SSH was authorized. The installed bridge file hash matched `f21757a`, not the P0 target. Both required local Python dependency hashes matched `4b29764`. The loaded bridge unit uses the app backend; the vendor app was already active. No file was uploaded and neither service was restarted.

The restart was withheld after reviewing the approved source and the actual boot events. The approved bridge always calls `stop_burst(1)` on startup. If the app STOP fails, the SDK fallback initializes the SDK and can apply body height and shoulder attitude before sending STOP. This boot recorded `sdk_motion_profile`, `sdk_init`, `sdk_send stop` and `stop_burst` with `app_ok=false`, `sdk_ok=true`. This is evidence of a posture-setting command path, not evidence that the hardware changed stance. SSH authorization did not authorize that startup behavior under the no-posture constraint.

A fresh `/mission` and `/status` pair confirmed stopped and unowned, with no active mission, scan count 3358, scan ages 0.004 and 0.044 s, and the same unusable SLAM pose guard. Tests A and B remain unrun; no camera reads, cloud calls, bridge writes, posture commands or motion commands were issued by the observer.
