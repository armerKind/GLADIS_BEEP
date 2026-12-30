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

A separate **uncommissioned** live path in the same script contains optional PortAudio (`sounddevice`) capture from the USB microphone at its verified native 48 kHz rate, with bounded 20 ms three-tap decimation to 16 kHz mono for VAD/ASR, OpenAI transcription/chat/TTS adapters and ALSA `Headphones` output discovered by name at startup. It needs explicit `--consent`, a secret `OPENAI_API_KEY` supplied outside chat, local `sounddevice`/PortAudio, `ffmpeg`, `aplay`, and a stationary, willing speaker. Hermes/GLADIS's conversational provider authentication is **not automatically available to a standalone Pi Python process**: this particular adapter calls OpenAI's endpoints directly. Reusing the existing GLADIS session as the reply engine would require a separate, explicitly designed authenticated relay, not an implicit key handoff. The microphone remains open while TTS plays, but playback frames are discarded after the turn: **there is no commissioned acoustic echo cancellation or true barge-in**. Hardware timestamps, ASR/TTS responses, VAD thresholds and acoustic privacy remain unverified on BEEP. A single supervised stationary posture cycle and analog speaker/mic waveform checks have been completed separately; they do not commission cloud voice. A successful `aplay` return code is a software playback receipt, not proof that sound was heard.

For local-only calibration, run `python scripts/run_social_voice.py --calibrate-mic` on the Pi with its repository dependencies installed. The first quiet tone cues ~3 s of room silence; the second cues ~3 s of normal speech from the intended distance. No raw audio is saved and no cloud/key is used. The result prints median/p95 noise frame RMS and aggregate/p75 speech frame RMS and, **only when the distributions separate sufficiently**, suggested `--onset-rms` and `--offset-rms`. Speech RMS is not ASR intelligibility. The default live onset/offset (850/400) remain bench placeholders: pass measured thresholds explicitly for the first live trial. Inspect USB capture gain with `amixer -c <detected-mic-card> scontents` before calibrating, and set the gain conservatively if below 80%, without assuming the mic card number across boots. Calibrating the USB microphone does not modify bridge/motor authority.

For live playback, the `Headphones` mixer is explicitly unmuted and set to 100% at startup after device discovery. `--speaker-gain` defaults to 3.0 after the first physically audible 4.0 test sounded mildly overdriven on the small analog speaker, and clamps finite input to 1.0..8.0; ffmpeg applies `highpass=f=300,volume=<gain>,alimiter=limit=0.95:level=0` (no automatic make-up gain) before ALSA playback. The high-pass is meant to reduce low-frequency driver buzz; it has passed host filter tests, not yet a human listening comparison. Confirm speech volume with the nearby person; this is not permission to overpower a connected speaker.

For later consented stationary commissioning, provide `--memory-file`, `--consent` and measured VAD flags to `scripts/run_social_voice.py`, optionally `--person-id` for an operator-verified single speaker, `--greet-trigger person_noticed` and `--visual-context 'a short description'`. The CLI does **not** detect a person or capture a camera frame; these options only pass a caller's unverified string into the prompt. The live adapters must first be checked on the actual Pi/audio path and no motion should be initiated by this script. If voice identity is uncertain, omit `--person-id`: a spoken name is saved as a **claimed** introduction, not merged with a previously known person. Voice text is sent to cloud APIs only with opt-in. The bank is plaintext; protect and retain it accordingly.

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
