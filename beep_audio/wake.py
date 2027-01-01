"""A bounded, local keyword gate for half-duplex microphone turns."""
from collections import deque
from dataclasses import dataclass
from math import isfinite

from .capture import _pcm


@dataclass(frozen=True)
class WakeDecision:
    detected: bool = False  # Exactly one rising edge per utterance.
    approved: bool = False  # Only on a completed, authorized utterance.


class WakeGate:
    """Feed the spotter only VAD segments and short RAM-only onset pre-roll."""

    def __init__(self, spotter, *, followup_s=12.):
        if not isfinite(followup_s) or not 0 <= followup_s <= 30:
            raise ValueError('invalid follow-up duration')
        self.spotter, self.followup_s = spotter, followup_s
        self._lead = deque(maxlen=12)  # A VAD edge can lag the initial consonant.
        self._last = None
        self._follow_at = None
        self._follow_until = None
        self._reset_segment()

    def _reset_segment(self):
        self._lead.clear()
        self._count = 0
        self._keyword = self._follow = False
        self.spotter.reset()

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
                self._reset_segment()
        self._last = (frame.sequence, now)
        pcm, event = decision.near_end_pcm_s16le, decision.audio_event
        if (event == 'vad_aborted' or not _pcm(pcm) or
                frame.timestamp_quality != 'measured_capture'):
            self._reset_segment()
            return WakeDecision()
        detected = False
        if event == 'vad_onset':
            lead = b''.join(self._lead)
            self._reset_segment()
            self._follow = (self._follow_at is not None and
                            self._follow_at <= now < self._follow_until)
            if self._follow:
                self._follow_at = self._follow_until = None  # One turn, not blanket permission.
            self._count = 1
            detected = not self._follow and self.spotter.feed(lead + pcm) is True
        elif self._count:
            self._count += 1
            if self._count > 250:
                self._reset_segment()
                return WakeDecision()
            if not self._follow and not self._keyword:
                detected = self.spotter.feed(pcm) is True
                if event == 'vad_end' and not detected:
                    # Flush model lookahead locally for a keyword at the very end.
                    detected = self.spotter.feed(bytes(16000)) is True
        elif event is None:
            if self._follow_at is None or now >= self._follow_at:
                self._lead.append(pcm)
            return WakeDecision()
        self._keyword |= detected
        if event != 'vad_end':
            return WakeDecision(detected=detected)
        approved = bool(self._count and not (self._follow_at is not None and now < self._follow_at)
                        and (self._keyword or self._follow))
        self._reset_segment()
        return WakeDecision(detected=detected, approved=approved)
