# 2027-01-01 — Stationary USB-mic neural wake test

**Outcome: local pipeline exercised; wake word did not pass commissioning.** Keep the direct cloud voice loop off. Telegram remains the secondary voice path. No motion commands, production service restart, cloud audio calls, or audio files were used.

## Setup

Pi ARM64, Python 3.8.10, glibc 2.31. The system pip did not accept the desired ARM64 ONNX Runtime wheel. An isolated pip 25.0.1 against official PyPI installed ONNX Runtime 1.19.2, sherpa-onnx 1.12.38, and NumPy 1.24.4 in a Pi user-cache directory without changing system packages. Models: Silero v5.1.2 and sherpa-onnx Zipformer zh/en chunk-8 int8 with a local GLADIS/GLADYS phone list. Source was staged in the Pi user cache for isolated tests only. USB Microphone `hw:2,0`, 48 kHz mono to 16 kHz mono. Capture and inference operated in memory; the probe emitted counts and times only.

## Results

- **Deterministic generated noise:** 30 s of 140 Hz steady tone and seeded broadband noise at nominal 230/697/1400 RMS. The real models on the Pi returned zero speech onsets and zero wake events, both before and after the keyword tuning. Host tests separately use injected scores to verify gating, contiguity and half-duplex behavior; they do not establish acoustic accuracy.
- **Room idle baseline:** 30 s, 1,500 frames, 3 VAD speech onsets, **0 wake events**, 0 accepted turns. One earlier blocking-capture attempt was invalidated by an ALSA overflow; the accepted run used a bounded callback buffer. Idle measurement used the initial keyword configuration, not the later tuning.
- **Initial cued distance trials:** Recognized a VAD speech onset in each of 3 trials at **1 m** and **2 m**. Wake acceptance: **0/3 at 1 m and 0/3 at 2 m**. No live wake latency exists for missed trials.
- **After widening the pronunciation list, adding 240 ms local pre-roll, and tuning the keyword threshold/beam score:** at **1 m**, **0/3** isolated words and **0/3** continuous spoken phrases, with a VAD onset on every trial. The tuned configuration was not repeated at 2 m. The Pi accepted one positive control of locally synthesized “Gladys, can you hear me?” with **720 ms** from the VAD onset frame to wake decision; it did not accept the synthetic isolated word or the non-keyword sentence. Synthetic timing is not distance-test latency.
- The probe required BEEP to be stopped and unowned, with identical boot and last command before and after each run. The acceptance failure is in the local wake decision, despite positive VAD edges; the data do not establish which pronunciation or acoustic factors caused it. No cloud mode or end-to-end /audio/play dialogue was exercised on hardware. Loopback tests exercise playback muting with the updated bridge code.
