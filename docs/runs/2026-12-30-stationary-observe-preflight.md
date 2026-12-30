# 2026-12-30 — Stationary LiveLifeLoop deployment and smoke tests

**Final outcome:** The exact P0 bridge was deployed with one approved bridge-only restart. Stationary text-only and single-snapshot vision smoke tests passed. Neither test dispatched motion or wrote to the bridge. The initial preflight was blocked as recorded below.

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

A fresh `/mission` and `/status` pair confirmed stopped and unowned, with no active mission, scan count 3358, scan ages 0.004 and 0.044 s, and the same unusable SLAM pose guard. Neither test had run at this point.

## Stationary deployment and Test A passed

The operator explicitly authorized one bridge restart, including the possible SDK posture adjustment during fallback. Over authenticated Tailscale SSH, the exact approved bridge source was digest-checked, compiled on the Pi, backed up and atomically installed off the stopped and unowned readback. A subsequent SSH readback verified the installed digest. `beep-bridge.service` was restarted once (PID 1237 → 16882, no automatic restarts observed). Vendor app, Cartographer and occupancy-grid services retained their PIDs. The existing loaded unit was used without reloading or changing systemd configuration.

On the new bridge boot the app STOP succeeded (`app_ok=true`, `sdk_ok=false`); no SDK profile adjustment was recorded. Three consecutive `/mission` and `/status` pairs reported stopped and unowned, no mission, semantic execution disabled, fresh six-sector LiDAR (scan count 242 → 260; age 0.010–0.099 s), and usable SLAM with valid pose and verified map revision. The source version string stayed the same; the digest and new runtime PID establish deployment identity.

**Test A — pass.** The `--gemini-strategy --no-cloud-vision` CLI stayed in `stationary_observe` for all 15 polls against live BEEP telemetry. It made exactly 15 GET `/mission` requests, no camera reads and no bridge writes. The single Gemini ER 2 request contained only bounded LiDAR evidence and took 4.510676 s. At a window age of 4.570385 s, the supervisor admitted an advisory `explore` proposal (`goal_revision` 0 → 1). `http_permission=read_only`, `motor_authority=false`, `dispatch_performed=false`. The independent post-run `/status` verified the same boot and last command, stopped/unowned, and usable verified SLAM. No patrol, walk, or gesture was requested or dispatched.

Test B was held pending separate lens-cap and room-clear confirmation.

## Test B — stationary vision passed

The operator confirmed the cap was off and the room was clear for one snapshot upload. Fresh readback confirmed the same deployed boot, stopped and unowned, with fresh LiDAR and usable verified SLAM. The real `--gemini-strategy --gemini-er2-camera` CLI ran from a fresh output directory for 15 polls, all in `stationary_observe`. An audit allowed only GET `/mission`, `/frame.jpg`, and `/status`; it rechecked the stationary owner and last command immediately before the single capture and before upload.

- Exactly one 640×480, 34,431-byte JPEG passed local decode and the visibility gate before upload. Mean luminance was 48.74 and standard deviation 52.08 after the gate's crop/sample. The bridge reported a new frame and matching byte count. No JPEG was saved to disk or included in repository artifacts.
- One Gemini ER 2 request combined this JPEG with LiDAR evidence and returned in **4.171723 s**. The admitted advisory `observe` proposal cited the camera (`camera_cited=true`) and advanced `goal_revision` **0 → 1**.
- Host frame-request start to admission was **4.971542 s**; host JPEG receipt to admission was **4.576053 s**. Hardware exposure time was not available. The supervisor's conservative robot-clock evidence age was **5.000090 s**, below the unchanged 10.0 s fence.
- Readback: 15 observer GET `/mission` polls, 4 independent GET `/mission` guards, 1 GET `/frame.jpg`, and 1 final GET `/status`. Zero bridge writes, no motion/gesture dispatch, `http_permission=read_only`, and `motor_authority=false`. Final readback confirmed the same boot and last command, still stopped and unowned with fresh LiDAR and usable verified SLAM.
