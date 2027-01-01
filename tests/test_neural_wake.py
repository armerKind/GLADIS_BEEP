"""Deterministic adapter/authority tests, not acoustic model accuracy claims."""
import io
import json
from math import sqrt
from pathlib import Path
import random
import struct
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from beep_agent.memory import SemanticMemory
from beep_audio.capture import AudioFrame
from beep_audio.echo import BargeInGate, FrameAlignedEcho
from beep_audio.neural import normalize_wake_pcm, SileroVad
from beep_audio.social import PlaybackReceipt, SocialHandoff
from beep_audio.voice_loop import VoiceLoop
from beep_audio.wake import matches_wake, WakeGate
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


class NeuralWakeTests(unittest.TestCase):
    def setUp(self):
        tmp = self.enterContext(TemporaryDirectory())
        self.scorer, self.local_clips, self.asr = Scorer(), [], []
        self.local_text = ''
        self.time, self.seq = 1., 0
        self.receipt = PlaybackReceipt('confirmed')
        self.capture_during_play = True
        self.loop = VoiceLoop(BargeInGate(FrameAlignedEcho('session', 'boot', delay_s=0, echo_gain=0),
                                          SileroVad(self.scorer, offset_windows=4)),
                              SocialHandoff('session', 'boot'), SemanticMemory(Path(tmp) / 'memory.json'),
                              transcribe=lambda req: self.asr.append(req) or 'test speech',
                              compose_reply=lambda *_: 'Answer.', synthesize=lambda _: b'audio',
                              play=self.play, now_robot=lambda: self.time,
                              read_authority=lambda: (None, None, True), wake_gate=WakeGate(self.local_asr))

    def local_asr(self, clip):
        self.local_clips.append(clip)
        return self.local_text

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
        self.local_text = '„GLATTIS, hörst du mich?“' if value == 2202 else 'Ich sage nicht Gladis.'
        return [self.frame(pcm(v)) for v in [0]*5 + [value]*12 + [0]*15]

    def test_scorer_windows_are_contiguous_across_20ms_frames(self):
        blocks = [pcm(i) for i in range(10)]
        for b in blocks:
            self.frame(b)
        self.assertEqual(len(self.scorer.chunks), 6)
        self.assertEqual(b''.join(self.scorer.chunks), b''.join(blocks)[:6144])

    def test_noise_classification_does_not_depend_on_rms_and_never_enters_local_asr(self):
        rng = random.Random(12)
        for level in (230, 697, 1400):
            for _ in range(25):
                self.assertEqual(self.frame(pcm(level)), 'listening')
                broad = struct.pack('<320h', *(rng.randint(-level, level) for _ in range(320)))
                self.assertEqual(self.frame(broad), 'listening')
        self.assertFalse(self.loop.gate.vad.active)
        self.assertEqual(self.local_clips, [])
        self.assertEqual(self.asr, [])

    def test_without_wake_no_asr_and_no_unsolicited_greeting(self):
        self.assertEqual(self.loop.initiate_turn().state, 'wake_required')
        self.assertIn('wake_required', self.say(2201))
        self.assertEqual(len(self.local_clips), 1)
        self.assertFalse(self.asr)
        self.assertFalse(self.loop.handoff._pending)

    def test_wake_followup_and_mic_muted_during_playback(self):
        self.assertIn('replied', self.say(2202))
        self.assertEqual(self.playback_state, 'playback_muted')
        self.assertIn('replied', self.say(2201))
        self.assertEqual(len(self.asr), 2)
        self.assertEqual(len(self.local_clips), 1)  # Follow-up skips local inference entirely.
        self.time += 12.01
        self.assertIn('wake_required', self.say(2201))
        self.assertEqual(len(self.asr), 2)

    def test_external_playback_clears_followup_and_buffers(self):
        self.assertIn('replied', self.say(2202))
        calls = len(self.local_clips)
        for _ in range(10):
            self.assertEqual(self.frame(pcm(2202), playback_active=True), 'playback_muted')
        self.assertEqual(calls, len(self.local_clips))
        self.assertIn('wake_required', self.say(2201))
        self.assertEqual(len(self.asr), 1)

    def test_no_followup_when_playback_was_ambiguous(self):
        self.receipt = PlaybackReceipt('ambiguous', 504)
        self.assertIn('playback_ambiguous', self.say(2202))
        self.assertIn('wake_required', self.say(2201))
        self.assertEqual(len(self.asr), 1)

    def test_local_decode_once_at_completed_segment_with_bounded_opening(self):
        self.local_text = 'Gladdis, can you hear me?'
        for v in [0] * 16 + [2202] * 110:
            self.assertEqual(self.frame(pcm(v)), 'listening')
        self.assertEqual(self.local_clips, [])
        self.assertEqual(self.asr, [])
        self.assertIn('replied', [self.frame(pcm(0)) for _ in range(15)])
        self.assertEqual([len(c) for c in self.local_clips], [64000])
        self.assertIn(pcm(2202), self.asr[0].pcm_s16le)  # Local gain does not alter the downstream request.

    def test_gap_cannot_submit_partial_clip_to_either_asr(self):
        self.local_text = 'Gladis'
        for _ in range(12):
            self.frame(pcm(2202))
        self.seq += 1
        for _ in range(30):
            self.frame(pcm(0))
        self.assertEqual(self.local_clips, [])
        self.assertEqual(self.asr, [])

    def test_gain_for_quiet_speech_and_high_crest_peaks(self):
        for level in (350, 700):  # Quiet PCM fixtures, not a physical calibration.
            src = struct.pack('<320h', *([level, -level] * 160))
            out = struct.unpack('<320h', normalize_wake_pcm(src))
            self.assertAlmostEqual(sqrt(sum(x*x for x in out) / len(out)), 2621, delta=1)
        self.assertEqual(normalize_wake_pcm(pcm(0)), pcm(0))
        self.assertEqual(normalize_wake_pcm(pcm(10)), pcm(80))
        source = struct.pack('<320h', -32768, *([400] * 319))
        self.assertLessEqual(max(map(abs, struct.unpack('<320h', normalize_wake_pcm(source)))), 27852)

    def test_fuzzy_opening_aliases_en_de(self):
        for text in ('GLADIS!', 'Gladys, can you hear me?', 'Gladdis', 'Glad is, are you there?',
                     '„Glattis, hörst du mich?“', 'Gladis, guten Morgen', 'Gladisx', 'Gladix', 'Gadis'):
            with self.subTest(text=text):
                self.assertTrue(matches_wake(text))
        for text in ('', None, 'Are you there, Gladis?', 'Hey Gladis', 'Glad island', 'GladiusMax',
                     'glass', 'please', 'gladis42', 'Ich sage Gladis'):
            with self.subTest(text=text):
                self.assertFalse(matches_wake(text))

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
