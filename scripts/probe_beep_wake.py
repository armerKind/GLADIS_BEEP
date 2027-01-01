#!/usr/bin/env python3
"""Bounded stationary wake measurement. PCM stays in RAM; no ASR or TTS provider."""
from __future__ import annotations

import argparse
import json
from math import sin, tau
from pathlib import Path
import queue
import random
import struct
import subprocess
import time

from beep_audio.capture import AudioFrame
from beep_audio.echo import BargeInGate, FrameAlignedEcho
from beep_audio.neural import load_neural
from beep_audio.wake import WakeGate
from scripts.run_social_voice import (calibration_cue, pcm_48k_to_16k,
                                      speaker_card, usb_mic_device, _bridge_open)


def measure(source, vad, local_asr, *, measured=False):
    vad.reset()
    decode_times = []

    def decode(pcm):
        started = time.monotonic()
        text = local_asr(pcm)
        decode_times.append(round(1000 * (time.monotonic() - started)))
        return text

    wake = WakeGate(decode, followup_s=0)
    gate = BargeInGate(FrameAlignedEcho('wake-probe', 'local', delay_s=0, echo_gain=0), vad)
    edges, onset, hits, approved, count = 0, None, [], 0, 0
    for i, item in enumerate(source):
        pcm, stamp = item if measured else (item, i * .02)
        frame = AudioFrame('wake-probe', 'local', i, stamp, 'measured_capture', pcm)
        speech = gate.observe(frame, playback_active=False)
        if speech.audio_event == 'vad_onset':
            onset = stamp
            edges += 1
        result = wake.observe(frame, speech)
        if result.detected:
            if onset is None:
                raise RuntimeError('wake without neural onset')
            hits.append(round(1000 * (time.monotonic() - onset)) if measured else
                        round(1000 * (stamp + .02 - onset)) + decode_times[-1])
        approved += int(result.approved)
        count += 1
    return {'frames': count, 'speech_onsets': edges, 'wake_hits': len(hits),
            'vad_onset_to_wake_ms': hits, 'local_decode_ms': decode_times,
            'onset_clock': 'portaudio_adc' if measured else 'synthetic_frames_plus_decode',
            'accepted_segments': approved}


def generated_noise():
    rng = random.Random(788)
    for i in range(1500):
        rms = (230, 697, 1400)[(i // 250) % 3]
        if i < 750:
            values = [round(rms * 1.414 * sin(tau * 140 * ((i * 320 + j) / 16000))) for j in range(320)]
        else:
            values = [rng.randint(-round(rms * 1.732), round(rms * 1.732)) for _ in range(320)]
        yield struct.pack('<320h', *values)


def physical(args, vad, local_asr):
    import sounddevice as sd

    def stationary():
        with _bridge_open('http://127.0.0.1:8766/mission', timeout=2) as r:
            data = json.loads(r.read(131073))
        s = data['status']
        if (data['mission'] is not None or s['moving'] is not False or s['motion_lease_id'] is not None
                or s['fall_suspected'] is not False or s['posture_uncertain'] is not False
                or s.get('audio_playback_active') is True):
            raise RuntimeError('stationary mic gate refused')
        return s['boot_id'], s['last_command'], s['last_command_at'], s.get('audio_playback_sequence')

    expected = stationary()
    mic = usb_mic_device(sd, args.mic_name)
    sd.check_input_settings(device=mic, samplerate=48000, channels=1, dtype='int16')
    device = sd.query_devices(mic)['name']
    if args.expect_device and args.expect_device not in device:
        raise RuntimeError('capture device mismatch')

    def capture(seconds):
        frames = queue.Queue(maxsize=seconds * 50)
        failed = []

        def receive(raw, frames_count, clock, status):
            if status or frames_count != 960:
                failed.append(True)
                raise sd.CallbackAbort
            try:
                # Translate PortAudio's ADC clock to this process's monotonic clock.
                stamp = time.monotonic() + (clock.inputBufferAdcTime - clock.currentTime)
                frames.put_nowait((bytes(raw), stamp))
            except queue.Full:
                raise sd.CallbackStop

        with sd.RawInputStream(device=mic, samplerate=48000, channels=1,
                               dtype='int16', blocksize=960, latency='high', callback=receive):
            anchor = None
            for i in range(50 * seconds):
                try:
                    raw, stamp = frames.get(timeout=2)
                except queue.Empty as exc:
                    raise RuntimeError('ALSA capture interrupted; trial invalid') from exc
                if i % 25 == 0 and stationary() != expected:
                    raise RuntimeError('bridge boot, playback or last command changed')
                # Smooth callback-arrival jitter on contiguous fixed-size ADC blocks.
                if anchor is None:
                    anchor = stamp
                yield pcm_48k_to_16k(raw), anchor + .02 * i
            if failed:
                raise RuntimeError('ALSA capture overflow invalidates trial')

    if args.phase == 'idle':
        rows = [measure(capture(30), vad, local_asr, measured=True)]
    else:
        card = speaker_card(subprocess.check_output(['aplay', '-l'], text=True, timeout=5))
        rows = []
        for _ in range(args.trials):
            if stationary() != expected:
                raise RuntimeError('bridge boot or last command changed')
            calibration_cue(card)  # No microphone capture during the cue.
            time.sleep(.15)
            rows.append(measure(capture(4), vad, local_asr, measured=True))
            time.sleep(.75)
    if stationary() != expected:
        raise RuntimeError('bridge boot or last command changed')
    return {'phase': args.phase, 'device': device, 'rate': 48000, 'channels': 1,
            'results': rows, 'stationary': True, 'audio_uploaded': False, 'raw_saved': False}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--phase', choices=['synthetic', 'idle', '1m', '2m'], required=True)
    p.add_argument('--model-dir', type=Path, required=True)
    p.add_argument('--trials', type=int, default=3)
    p.add_argument('--mic-name', default='USB Microphone')
    p.add_argument('--expect-device', default='hw:2,0')
    args = p.parse_args()
    if not 1 <= args.trials <= 6:
        p.error('--trials must be 1..6')
    vad, local_asr = load_neural(args.model_dir)
    result = (measure(generated_noise(), vad, local_asr) if args.phase == 'synthetic'
              else physical(args, vad, local_asr))
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()
