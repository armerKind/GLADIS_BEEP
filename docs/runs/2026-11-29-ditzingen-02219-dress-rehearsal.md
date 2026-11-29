# Ditzingen dress rehearsal — 0.22.19 stationary greeting and 180-second patrol

**Date:** 2026-11-29 (CET). **Bridge:** `0.22.19-backoff-turn-handoff` (`f21757a`). The earlier [35-second retry](2026-11-29-ditzingen-02219-35s-retry.md) preceded this rehearsal. No bridge or safety configuration changed.

## Stationary greeting

With fresh physical floor confirmation and in-person supervision, ran one `run_beep_life_loop.py --supervised-wave --no-cloud-vision --physical-confirmed` cycle using the existing local memory bank and a pre-rendered Ditzingen/G1 greeting. Bridge acknowledged `wave_hand` and released its gesture lease; `/audio/play` acknowledged speaker playback; `/posture` acknowledged stand recovery. Four subsequent readbacks reported standing, stopped, unowned, no suspected fall, advancing LiDAR scans, valid pose, and verified usable SLAM. The observer confirmed the wave and stand were stable, the greeting was audible, and there was no contact. No camera frames were taken or uploaded.

For the next greeting, address the team rather than the town: “Hello, team. I’m BEEP. Best of luck to the team programming the two Unitree G1 humanoids. I’d offer a hand, but I’m currently using most of mine to stand.” The revised opener was not played during this rehearsal.

## Supervised 180-second patrol

After a separate physical floor confirmation for the bounded patrol area, four fresh readbacks verified standing, no active owner, advancing LiDAR, six valid sectors, and usable verified SLAM. Ran one `run_beep_explore.py --no-cloud-vision --duration 180` mission using the existing local memory bank. The controller ran **180.31 s** and returned `ok=true`, `reason=max_duration`. The CLI exited 0 and logged `motion_outcome=intentional_cleanup`: the exact-ID cleanup was acknowledged, the mission state was `cancelled` rather than naturally `completed`, and the original lease was released. The vision runner reported **zero captures, zero inferences, and no dispatch**.

The trace contains 242 forward windows, 67 curve windows, five guarded reverses, nine pivots, eight stopped reassessments, and one yield. In all four under-gain reverse cases the next motion command was the queued pivot, not forward. The fifth reverse reached its gain target. Known map cells increased from 18,226 to 18,453. Window counts are controller telemetry, not proof of uninterrupted gait or a coverage guarantee.

Final independent readback showed `app:stop`, `moving=false`, no motion lease, standing, fresh LiDAR (42 ms), and verified usable SLAM. The observer confirmed BEEP was upright and stable, with no contact or sustained stuck behavior. No 300-second run or second greeting was performed.
