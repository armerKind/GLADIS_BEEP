# Opt-in social voice loop (offline implementation)

`beep_audio.voice_loop.VoiceLoop` connects measured 20 ms PCM frames through existing VAD, `BargeInGate` and `SocialHandoff` to injected ASR, contextual reply, TTS, playback and `SemanticMemory`. `initiate_turn(trigger='session_start'|'person_noticed'|'idle', visual_context=None)` permits an opt-in first greeting, with a 30-second default post-speech cooldown and no interruption of an active utterance. It composes from a bounded memory summary, gaps (unknown speaker name/room or the operator-identified person's latest topic), unverified optional visual description and the last eight **in-session role messages**. A room recorded in a prior session does not establish the current room; the current-room gap closes only after a confirmed spoken room claim in this session. This is dialogue context, not face or voice recognition. Neither the voice module nor the script imports motor/bridge control.

The composer receives `(SocialTranscript | None, DialogueContext)` and returns plain reply text or `{'reply': ..., 'memory_updates': {'name': ..., 'room': ..., 'facts': [...], 'topics': [...]}}`. An optional `extract_memory(transcript, context)` callback can supply updates instead. Explicit introductions and place claims must match the human's current utterance; suggested facts must be literal substrings of it. Unsupported updates are discarded and transcript-grounded regexes still extract `I'm …`, `we're in …`, `remember that …` and simple natural facts. A spoken name cannot overwrite an existing confirmed person. These remain speaker **claims**, not biometric identification or map coordinates. A named follow-up gap requires an operator-supplied `person_id`; a visual description alone never resolves identity.

It rechecks consent and the exact owner after ASR, before TTS and before/after playback. Expired, replaced, unconsented or empty transcripts cannot produce a reply or memory update; no conversation or suggested fact is saved until playback returns success. A playback receipt does not establish that the human heard anything. The greeting is kept only in volatile dialogue history (not the conversation bank). History does not survive a restart.

A real, runnable **synthetic offline** path requires no sound card, network, secrets or robot:

```sh
python scripts/run_social_voice.py --offline-demo \
  --memory-file "$HOME/.local/share/beep/demo-memory.json"
```

It proactively asks for a name, then runs three synthetic measured-PCM turns (`Hey, I'm Nico`, `We're in the kitchen`, `Just drinking coffee`) with fake ASR/contextual reply/TTS/playback, and reloads the JSON bank. It checks the name, room and conversation persistence and prints a seven-message history count. Keep demo data separate from the actual private bank.

## Direct USB mic (experimental, not commissioned for live use)

PortAudio captures 48 kHz mono in RAM and decimates to 16 kHz. `--wake-model-dir` must contain Silero VAD v5.1.2 (`silero_vad.onnx`) and the `sherpa-onnx-whisper-tiny/` subdirectory with `tiny-encoder.int8.onnx`, `tiny-decoder.int8.onnx` and `tiny-tokens.txt` from the [multilingual Whisper tiny release](https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/sherpa-onnx-whisper-tiny.tar.bz2), not `tiny.en`. Runtime libraries are optional and loaded locally; no runtime downloads, RMS fallback, or speech upload for wake inference. Pi ARM64/Python 3.8 uses isolated pip 25.0.1, ONNX Runtime 1.19.2, sherpa-onnx 1.12.38 and NumPy 1.24.4. Use PyPI with TLS verification and keep system Python/ROS packages untouched.

At VAD end, decode at most the first two seconds of the speech clip (including up to 240 ms of onset pre-roll) exactly once with unprompted multilingual ASR. Normalize this opening toward −22 dBFS RMS with an 8× gain ceiling and an 85% full-scale peak cap. Admit only an opening `Gladis`, `Gladys`, `Gladdis`, `Glad is`, `Glattis`, or an opening 5–7 letter ASCII token within one edit of `gladis`. A name later in the transcript does not count. The local transcript and normalized PCM are neither persisted nor sent; cloud dialogue after a match remains a separate opt-in mode.

The live command requires `--memory-file`, `--consent`, `--wake-model-dir`, `--mic-name 'USB Microphone'`, and an updated stationary `/audio/play` bridge (local by default). It has no proactive greeting and submits no PCM to the existing opt-in OpenAI ASR adapter until an utterance is approved by the local gate. The only wake exception is one follow-up beginning within 12 s of a confirmed direct reply; a loss of authority or another playback clears it. With an active, changed, or unknown bridge playback generation, capture batches are discarded; the speaker is never a direct ALSA fallback for live dialogue. There is no AEC or barge-in. The bridge playback receipt is software-only. No assistant API credentials are inherited by the Pi. Keep cloud mode off until wake accuracy is demonstrated. Semantic memory stores text, not raw audio.

Use `python -m scripts.probe_beep_wake --model-dir <dir> --phase synthetic` to check deterministic noise without a mic. For a stationary, locally consented test use `--phase idle`, `1m`, or `2m`; the distance phases play brief cues **before** capture. The probe reports counts, decoder time and VAD onset-frame to decision time (including endpointing), not audio or transcripts. See the [Whisper wake run log](runs/2027-01-01-stationary-whisper-wake.md) for this gate's results, and the [Silero/keyword baseline](runs/2027-01-01-stationary-neural-wake.md) for the replaced spotter.

For local-only level calibration, run `python scripts/run_social_voice.py --calibrate-mic` with the correct `--mic-name`. The first quiet tone cues ~3 s of room silence; the second cues ~3 s of normal speech from the intended distance. No raw audio is saved and no cloud/key is used. The result prints median/p95 noise frame RMS and aggregate/p75 speech frame RMS and, **only when they separate**, suggested RMS thresholds for diagnostic use. These are not used by live neural detection. Inspect capture gain by card name, not a cached ALSA card index.

Playback remains subject to `/audio/play`'s existing idle token, gain limit and conversion checks. The CLI does not identify a person or capture a camera frame. Omit `--person-id` unless identity is operator-verified; a spoken name is a claim. The text memory bank is plaintext; protect and retain it accordingly.

# Telegram voice handoff (no USB mic)

The gateway owns Telegram intake, ASR and reply composition. Pass the original
transcript and GLADIS's reply in the same language; the relay does not translate
or guess the language. English defaults to `en-GB-SoniaNeural`; `--language de`
(or `de-DE`) selects `de-DE-TanjaNeural`. An explicit voice must match the input
language/locale. TTS uses Edge's cloud service, not a local voice model.

Every `--speak` invocation requires a stable incoming turn ID, namespaced by
Telegram account/chat (for example `tg:account:chat:message`), and an explicit sink:

- `robot_speaker` requires `--bridge-url`. The host takes one stationary
  preflight before TTS and submits it unchanged to `/audio/play`. The existing
  token expires in 3 seconds: slow TTS can cause a 409, deliberately without
  refreshing the token. `scripts.social_relay` reads Pi memory before qualifying
  a turn and syncs only a confirmed exchange. `scripts.run_social_voice` uses
  just its local `--memory-file`. There is no Jupyter/ALSA or Telegram fallback.
- `telegram_voice` requires `--telegram-audio-out` (a new private MP3 file) and
  forbids a bridge URL and spoken memory updates. It prepares the file for the
  caller's Telegram sender; it does not contact Telegram or claim delivery.

```sh
python -m scripts.social_relay --speak --sink robot_speaker \
  --bridge-url http://BEEP-TAILNET-HOST:8766 --turn-id 'tg:account:chat:message' \
  --language de --heard-text 'Hallo!' --reply 'Hallo. Ich bin GLADIS.'
```

Keep the same local bank (and its adjacent `.turns` directory) across attempts
and sinks. An exclusive, metadata-only claim per ID is made before synthesis;
a duplicate is a no-op even after a timeout or process restart. Do not invent a
new ID to replay the same incoming note. A lost, timed-out or unbound playback
receipt reports `audio_confirmed: false`, `delivery: ambiguous`, leaves both
semantic banks unchanged, and triggers no retry. A 409 is a definitive refusal
for that request. A confirmed software receipt does not prove a person heard it.
The bridge-side change is an admission check, not an audio reservation; see
[Bridge API](bridge_api.md#stationary-direct-audio).

For the later **10–20 note EN/DE baseline** (provisional p90 ≤8 s), supply the
source's Unix-second marks via `--telegram-receipt`, `--asr-start`, `--asr-done`,
and `--gladis-text-ready`. The receipt's `timing` object keeps them separate
from the first actual nonempty TTS audio chunk (`tts_first_byte`) and the bridge
`aplay` launch (`bridge_play_start`, `software_only`). The handoff begins with
already composed text, so missing upstream marks remain `null`; do not fill them
with relay entry time. Missing bridge receipts also leave the play mark unknown.
Use synchronized host/bridge wall clocks and report timeouts/409s separately
from matched turns. Without an acoustic witness, do not treat the software
latency as audible onset. This baseline has not been run as part of the offline
implementation.

`--read-context` only returns the dialogue projection; it is not a verified
current room or speaker identity. Live playback and commissioning require
separate authorization.
