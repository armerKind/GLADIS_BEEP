"""A bounded, local keyword gate for half-duplex microphone turns."""
from collections import deque
from dataclasses import dataclass
from math import isfinite
import re

from .capture import _pcm
from .neural import normalize_wake_pcm, WAKE_ASR_SAMPLES


def matches_wake(text):
    """Only the opening token or the explicit two-word alias can authorize."""
    if not isinstance(text, str) or not 0 < len(text) <= 1024:
        return False
    opening = re.match(r'^\W*(\w+)(?:\s+(\w+))?', text.casefold())
    if opening is None:
        return False
    first, second = opening.groups()
    if first in {'gladis', 'gladys', 'gladdis', 'glattis'} or (first, second) == ('glad', 'is'):
        return True
    if not (5 <= len(first) <= 7 and first.isascii() and first.isalpha()):
        return False
    target = 'gladis'
    if len(first) == len(target):
        return sum(a != b for a, b in zip(first, target)) <= 1
    longer, shorter = (first, target) if len(first) > len(target) else (target, first)
    return any(longer[:i] + longer[i + 1:] == shorter for i in range(len(longer)))


@dataclass(frozen=True)
class WakeDecision:
    detected: bool = False  # Exactly one rising edge per utterance.
    approved: bool = False  # Only on a completed, authorized utterance.


class WakeGate:
    """Decode the opening of a completed VAD segment once, entirely in RAM."""

    def __init__(self, transcribe_local, *, followup_s=12.):
        if not isfinite(followup_s) or not 0 <= followup_s <= 30:
            raise ValueError('invalid follow-up duration')
        self.transcribe_local, self.followup_s = transcribe_local, followup_s
        self._lead = deque(maxlen=12)  # A VAD edge can lag the initial consonant.
        self._last = None
        self._follow_at = None
        self._follow_until = None
        self._reset_segment()

    def _reset_segment(self):
        self._lead.clear()
        self._count = 0
        self._opening = bytearray()
        self._follow = False

    def reset(self, *, close_follow=True):
        self._reset_segment()
        self._last = None
        if close_follow:
            self._follow_at = self._follow_until = None

    def confirmed_reply_ended(self, stamp):
        self.reset()
        self._follow_at, self._follow_until = stamp, stamp + self.followup_s

    def observe(self, frame, decision):
        now = frame.acquired_at_robot
        if self._last is not None:
            seq, stamp = self._last
            if frame.sequence != seq + 1 or not .015 <= now - stamp <= .025:
                self.reset()
        self._last = (frame.sequence, now)
        pcm, event = decision.near_end_pcm_s16le, decision.audio_event
        if (event == 'vad_aborted' or not _pcm(pcm) or
                frame.timestamp_quality != 'measured_capture'):
            self._reset_segment()
            return WakeDecision()
        if event == 'vad_onset':
            lead = b''.join(self._lead)
            self._reset_segment()
            self._follow = (self._follow_at is not None and
                            self._follow_at <= now < self._follow_until)
            if self._follow:
                self._follow_at = self._follow_until = None  # One turn, not blanket permission.
            self._count = 1
            if not self._follow:
                self._opening.extend(lead + pcm)
        elif self._count:
            self._count += 1
            if self._count > 250:
                self._reset_segment()
                return WakeDecision()
            if not self._follow:
                left = WAKE_ASR_SAMPLES * 2 - len(self._opening)
                self._opening.extend(pcm[:left])
        else:
            if event is None and (self._follow_at is None or now >= self._follow_at):
                self._lead.append(pcm)
            return WakeDecision()
        if event != 'vad_end':
            return WakeDecision()
        clip = bytes(self._opening)
        follow = self._follow
        self._reset_segment()
        if follow:
            return WakeDecision(approved=True)
        detected = matches_wake(self.transcribe_local(normalize_wake_pcm(clip)))
        return WakeDecision(detected=detected, approved=detected)
