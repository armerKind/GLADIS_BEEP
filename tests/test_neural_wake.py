"""Deterministic adapter/authority tests, not acoustic model accuracy claims."""
import io
import json
from pathlib import Path
import random
import struct
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from beep_agent.memory import SemanticMemory
from beep_audio.capture import AudioFrame
from beep_audio.echo import BargeInGate, FrameAlignedEcho
from beep_audio.neural import SileroVad
from beep_audio.social import PlaybackReceipt, SocialHandoff
from beep_audio.voice_loop import VoiceLoop
from beep_audio.wake import WakeGate
from scripts.run_social_voice import direct_mic_epoch


def pcm(value):
    return struct.pack('<320h', *([value] * 320))


class Scorer:
    def __init__(self):
        self.chunks = []

    def reset(self):
        pass

    def __call__(self, window):
        self.chunks.append(window)
        return .99 if any(x in (2201, 2202) for x in struct.unpack('<512h', window)) else .01


class Spotter:
    def __init__(self):
        self.calls = 0

    def reset(self):
        pass

    def feed(self, raw):
        self.calls += 1
        return struct.pack('<h', 2202) in raw


class NeuralWakeTests(unittest.TestCase):
    def setUp(self):
        tmp = self.enterContext(TemporaryDirectory())
        self.scorer, self.spotter, self.asr = Scorer(), Spotter(), []
        self.time, self.seq = 1., 0
        self.receipt = PlaybackReceipt('confirmed')
        self.capture_during_play = True
        self.loop = VoiceLoop(BargeInGate(FrameAlignedEcho('session', 'boot', delay_s=0, echo_gain=0),
                                          SileroVad(self.scorer, offset_windows=4)),
                              SocialHandoff('session', 'boot'), SemanticMemory(Path(tmp) / 'memory.json'),
                              transcribe=lambda req: self.asr.append(req) or 'test speech',
                              compose_reply=lambda *_: 'Answer.', synthesize=lambda _: b'audio',
                              play=self.play, now_robot=lambda: self.time,
                              read_authority=lambda: (None, None, True), wake_gate=WakeGate(self.spotter))

    def frame(self, raw, **kw):
        f = AudioFrame('session', 'boot', self.seq, self.time, 'measured_capture', raw)
        self.seq += 1
        self.time += .02
        return self.loop.process(f, **kw).state

    def play(self, _):
        if self.capture_during_play:
            self.playback_state = self.frame(pcm(2202))
        return self.receipt

    def say(self, value):
        return [self.frame(pcm(v)) for v in [0]*5 + [value]*12 + [0]*15]

    def test_scorer_windows_are_contiguous_across_20ms_frames(self):
        blocks = [pcm(i) for i in range(10)]
        for b in blocks:
            self.frame(b)
        self.assertEqual(len(self.scorer.chunks), 6)
        self.assertEqual(b''.join(self.scorer.chunks), b''.join(blocks)[:6144])

    def test_noise_classification_does_not_depend_on_rms_and_never_enters_spotter(self):
        rng = random.Random(12)
        for level in (230, 697, 1400):
            for _ in range(25):
                self.assertEqual(self.frame(pcm(level)), 'listening')
                broad = struct.pack('<320h', *(rng.randint(-level, level) for _ in range(320)))
                self.assertEqual(self.frame(broad), 'listening')
        self.assertFalse(self.loop.gate.vad.active)
        self.assertEqual(self.spotter.calls, 0)
        self.assertEqual(self.asr, [])

    def test_without_wake_no_asr_and_no_unsolicited_greeting(self):
        self.assertEqual(self.loop.initiate_turn().state, 'wake_required')
        self.assertIn('wake_required', self.say(2201))
        self.assertFalse(self.asr)
        self.assertFalse(self.loop.handoff._pending)

    def test_wake_followup_and_mic_muted_during_playback(self):
        self.assertIn('replied', self.say(2202))
        self.assertEqual(self.playback_state, 'playback_muted')
        self.assertIn('replied', self.say(2201))
        self.assertEqual(len(self.asr), 2)
        self.time += 12.01
        self.assertIn('wake_required', self.say(2201))
        self.assertEqual(len(self.asr), 2)

    def test_external_playback_clears_followup_and_buffers(self):
        self.assertIn('replied', self.say(2202))
        calls = self.spotter.calls
        for _ in range(10):
            self.assertEqual(self.frame(pcm(2202), playback_active=True), 'playback_muted')
        self.assertEqual(calls, self.spotter.calls)
        self.assertIn('wake_required', self.say(2201))
        self.assertEqual(len(self.asr), 1)

    def test_no_followup_when_playback_was_ambiguous(self):
        self.receipt = PlaybackReceipt('ambiguous', 504)
        self.assertIn('playback_ambiguous', self.say(2202))
        self.assertIn('wake_required', self.say(2201))
        self.assertEqual(len(self.asr), 1)

    def test_acoustic_epoch_changes_with_each_playback_and_fails_closed(self):
        state = dict(boot_id='boot', moving=False, motion_lease_id=None,
                     posture_uncertain=False, fall_suspected=False,
                     audio_playback_active=False, audio_playback_sequence=3)
        def read():
            with patch('scripts.run_social_voice._bridge_open',
                       return_value=io.BytesIO(json.dumps(dict(status=state, mission=None)).encode())):
                return direct_mic_epoch('http://127.0.0.1:8766')
        self.assertEqual(read(), ('boot', 3))
        state.update(audio_playback_active=True, audio_playback_sequence=4)
        self.assertIsNone(read())
        state.update(audio_playback_active=False)
        self.assertEqual(read(), ('boot', 4))
        state.pop('audio_playback_sequence')
        self.assertIsNone(read())


if __name__ == '__main__':
    unittest.main()
