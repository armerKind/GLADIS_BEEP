# 2027-01-01 — Local Whisper tiny wake gate

**Status: offline controls completed; live distance and idle trials deferred at operator request.** No microphone capture, speaker cues, motion, production bridge restart, or cloud dialogue was performed for this revision. The prior [Silero/keyword baseline](2027-01-01-stationary-neural-wake.md) is not evidence for the new gate.

## Exact setup

Silero v5.1.2 stays unchanged. After the VAD end edge, the gate normalizes up to two seconds from the opening of the Silero segment and runs multilingual Whisper tiny (sherpa-onnx 1.12.38, CPU, two threads, language autodetect, default tail padding). The gate checks only the first token or the explicit two-word alias. No wake transcript is persisted or sent. The test runner uses no cloud providers, and the Telegram path is unchanged.

Observed SHA-256 digests of the three INT8-export release files staged on the Pi:

```text
d24fb083ae3b1041fc24e97971d60e280c9342201fbb67b0ab428a8b4a51a434  tiny-encoder.int8.onnx
d2fece8dd42771f1df975c6c0445770d0c292bf7547c2cae04a6c0cc57540925  tiny-decoder.int8.onnx
b34b360dbb493e781e479794586d661700670d65564001f23024971d1f2fa126  tiny-tokens.txt
```

## Offline evidence on BEEP

- 1,500 frames (30 seconds) of deterministic generated noise: 0 Silero onsets, 0 local ASR invocations, 0 wake hits. This is not a recorded room sample.
- Attenuated, on-Pi synthesized single-word positive control: Silero produced a bounded clip; default-padding Whisper returned a matching opening, with 1,144 ms decoder time. The non-wake phrase was correctly rejected by the opening rule. The longer synthetic wake phrase did not yield a matching opening even with default padding; accuracy on natural speech remains unverified. A short-padding experiment missed the isolated-word control and was discarded.
- The isolated probe code and model were staged in the Pi user cache. The existing production bridge does not yet expose the playback generation needed by the opt-in dialogue loop. No cloud dialogue loop was enabled.

## Pending physical acceptance

Run 30 seconds of room/fan noise, then three cued isolated-word trials each at 1 m and 2 m using the USB mic `hw:2,0` (48 kHz mono downsampled locally to 16 kHz). Report actual wake hits and VAD onsets separately, and for hits report VAD onset-frame to decision time (including endpointing), along with decoder time. Do not equate synthetic decoder time with live latency.
