"""Offline persistent GLADIS strategic model-session adapter; no model or motor I/O.

A caller injects one long-lived inference provider and live robot-clock/map readers.
This class owns one in-flight request and replaces queued stale windows with the
latest validated EventJournal evidence. Only StrategicOwner admits a goal.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, field
from hashlib import sha256
import json
from math import isfinite
import threading
from typing import Callable

from .journal import EventJournal, JournalError
from .session import AgentSession
from .strategy import GoalProposal, StrategicOwner, StrategyError

LIDAR_SECTORS = ('front', 'front_left', 'front_right', 'left', 'right', 'rear')


def _live_summary(event):
    """Only these bounded journal fields may reach a live strategic provider."""
    payload = event.payload
    if (event.source, event.event_kind) == ('lidar', 'lidar_observation'):
        sectors = payload.get('sectors_m')
        if isinstance(sectors, dict) and all(type(sectors.get(k)) in (int, float)
                and isfinite(sectors[k]) and sectors[k] > 0 for k in LIDAR_SECTORS):
            return {'sectors_m': {k: sectors[k] for k in LIDAR_SECTORS}}
    if (event.source, event.event_kind) == ('audio', 'speech_evidence') and payload.get('consented') is True:
        return {'consented_speech_detected': True}  # no transcript, audio or identity
    if (event.source, event.event_kind) == ('camera', 'frame_acquired'):
        if payload == {'screened_snapshot': True}:
            return {'screened_snapshot': True}
        summary = payload.get('qualitative_summary')
        if isinstance(summary, str):
            return {'qualitative_summary': summary[:512]}
    return {}


class AdapterError(ValueError):
    pass


@dataclass(frozen=True)
class ModelWindow:
    sequence: int
    acquired_at_robot: float
    map_epoch: int
    map_revision: int | None
    source_event_ids: tuple[str, ...]

    def __post_init__(self):
        if (type(self.sequence) is not int or self.sequence < 0
                or type(self.map_epoch) is not int or self.map_epoch < 0
                or (self.map_revision is not None and
                    (type(self.map_revision) is not int or self.map_revision < 0))
                or type(self.acquired_at_robot) not in (int, float)
                or not isfinite(self.acquired_at_robot) or self.acquired_at_robot < 0
                or not isinstance(self.source_event_ids, tuple)
                or not 1 <= len(self.source_event_ids) <= 16
                or any(not isinstance(i, str) or not i.strip() or len(i) > 256
                       for i in self.source_event_ids)
                or len(set(self.source_event_ids)) != len(self.source_event_ids)):
            raise AdapterError('invalid bounded strategic window')


@dataclass(frozen=True)
class AdapterOutcome:
    status: str
    goal_revision: int
    motor_authority: bool = field(default=False, init=False)


@dataclass(frozen=True, eq=False)
class ModelRequest:
    window: ModelWindow
    evidence: dict
    context: dict
    owner: tuple


class StrategicModelSession:
    """Serial inference with newest-only pending window; no model execution policy.

    The provider is an injected, persistent session object/callable. A completed
    response never mutates the goal without a current exact journal/world/map
    check and StrategicOwner's typed proposal validation.
    """

    def __init__(self, session: AgentSession, journal: EventJournal,
                 provider: Callable[[dict], dict | None], *,
                 episodes_source: Callable[[], list[dict]] | None = None,
                 places_source: Callable[[], list[dict]] | None = None,
                 live_summaries=False):
        if (not isinstance(session, AgentSession) or session.boot_id is None
                or not isinstance(journal, EventJournal) or not callable(provider)
                or (episodes_source is not None and not callable(episodes_source))
                or (places_source is not None and not callable(places_source))):
            raise AdapterError('model adapter requires boot, journal and provider')
        self.session, self.journal, self.provider = session, journal, provider
        self.episodes_source = episodes_source or (lambda: [])
        self.places_source = places_source or (lambda: [])
        self.live_summaries = live_summaries
        self.owner = StrategicOwner(session)
        self._lock = threading.RLock()
        self._in_flight: ModelRequest | None = None
        # Restored world windows are already consumed even though pending model
        # requests are deliberately not persisted across process restarts.
        self._highest_sequence = session.world.sequence
        self._pending: tuple[ModelWindow, dict] | None = None

    def _evidence(self, window: ModelWindow) -> dict:
        try:
            records = self.journal.lookup(window.source_event_ids)
        except JournalError as exc:
            raise AdapterError('journal is corrupt or incomplete') from exc
        current_owner = (self.session.mission_id, self.session.execution['lease_id'])
        history = self.session.execution.get('lease_history')
        if not isinstance(history, list):
            raise AdapterError('invalid session lease history')
        historical = {(entry['mission_id'], entry['lease_id'])
                      for entry in history
                      if (isinstance(entry, dict) and entry.get('state') == 'bound'
                          and isinstance(entry.get('mission_id'), str)
                          and isinstance(entry.get('lease_id'), str))}
        result = {}
        for event_id in window.source_event_ids:
            event = records.get(event_id)
            if (event is None or
                    (event.robot_id, event.session_id, event.boot_id) !=
                    (self.session.robot_id, self.session.session_id, self.session.boot_id)
                    or (event.mission_id is None) != (event.lease_id is None)
                    or (event.mission_id, event.lease_id) not in
                    ({(None, None), current_owner} | historical)
                    or (event.map_epoch, event.map_revision) !=
                    (window.map_epoch, window.map_revision)
                    or event.acquired_at_robot > window.acquired_at_robot):
                raise AdapterError('missing, future, or wrong-owner journal evidence')
            encoded = json.dumps(event.to_dict(), sort_keys=True, separators=(',', ':'),
                                 allow_nan=False).encode('utf-8')
            result[event_id] = dict(source=event.source, event_kind=event.event_kind,
                acquired_at_robot=event.acquired_at_robot,
                timestamp_quality=event.timestamp_quality,
                fingerprint=sha256(encoded).hexdigest())
            if self.live_summaries:
                result[event_id].update(summary=_live_summary(event), mission_id=event.mission_id,
                    lease_id=event.lease_id, map_snapshot_id=event.map_snapshot_id)
        return result

    def offer(self, window: ModelWindow) -> None:
        if not isinstance(window, ModelWindow):
            raise AdapterError('expected validated strategic window')
        with self._lock, self.session._strategy_lock:
            if window.sequence <= self._highest_sequence:
                raise AdapterError('stale or duplicate strategic window')
            evidence = self._evidence(window)
            self._highest_sequence = window.sequence
            self._pending = (window, evidence)

    @staticmethod
    def _memory(source: Callable[[], list[dict]]) -> list[dict]:
        items = source()
        if (not isinstance(items, (list, tuple)) or len(items) > 64
                or any(not isinstance(item, dict) for item in items)):
            raise AdapterError('unbounded or invalid strategic memory snapshot')
        encoded = json.dumps(items, allow_nan=False).encode('utf-8')
        if len(encoded) > 65_536:
            raise AdapterError('strategic memory exceeds 64 KiB')
        return json.loads(encoded)

    def begin_request(self, *, current_map) -> ModelRequest | AdapterOutcome:
        """Writer-side ticket and prompt. The provider only receives a copy of the prompt."""
        with self._lock:
            if self._in_flight is not None:
                return AdapterOutcome('busy', self.session.strategy['goal_revision'])
            if self._pending is None:
                return AdapterOutcome('idle', self.session.strategy['goal_revision'])
            window, evidence = self._pending
            self._pending = None
            with self.session._strategy_lock:
                if current_map() != (window.map_epoch, window.map_revision):
                    return AdapterOutcome('stale', self.session.strategy['goal_revision'])
                try:
                    context = self.owner.build_context(
                        episodes=self._memory(self.episodes_source),
                        places=self._memory(self.places_source))
                except Exception:
                    return AdapterOutcome('context_error', self.session.strategy['goal_revision'])
                # Snapshot the world at actual prompt construction, not when
                # this window was queued behind a slower inference.
                context['window'] = dict(sequence=window.sequence,
                    acquired_at_robot=window.acquired_at_robot,
                    map_epoch=window.map_epoch, map_revision=window.map_revision,
                    source_event_ids=list(window.source_event_ids),
                    # No full media/person payload enters the model by default.
                    events=[dict(event_id=i, **{k: deepcopy(v) for k, v in evidence[i].items()
                                                if k != 'fingerprint' or self.live_summaries})
                            for i in window.source_event_ids])
                if self.live_summaries:
                    context['owner'] = dict(mission_id=self.session.mission_id,
                                            lease_id=self.session.execution['lease_id'])
                self._in_flight = ModelRequest(window, evidence, context, self._owner_identity())
                return self._in_flight

    def _owner_identity(self) -> tuple:
        return (self.session.boot_id, self.session.mission_id, self.session.execution['lease_id'],
                len(self.session.execution['lease_history']))

    def clear_pending(self):
        with self._lock:
            self._pending = None

    def complete_request(self, request: ModelRequest, raw, *, now_robot, current_map,
                         discard: str | None = None, strict_owner=True) -> AdapterOutcome:
        """Consume exactly once; only the canonical writer calls this in live mode."""
        with self._lock, self.session._strategy_lock:
            def result(status):
                return AdapterOutcome(status, self.session.strategy['goal_revision'])

            if request is not self._in_flight:
                return result('duplicate')
            self._in_flight = None
            if discard is not None:
                return result(discard)
            if self._pending is not None:
                return result('superseded')
            window, evidence = request.window, request.evidence
            try:
                if ((strict_owner and self._owner_identity() != request.owner) or
                        self.session.world.sequence != request.context['world']['sequence'] or
                        self.session.strategy['goal_revision'] != request.context['goal_revision'] or
                        current_map() != (window.map_epoch, window.map_revision) or self._evidence(window) != evidence):
                    return result('stale')
                if raw is None:
                    return result('no_proposal')
                candidate = GoalProposal.from_dict(raw)
                if candidate.proposal_id in self.session.strategy['proposal_ids']:
                    return result('duplicate')
                self.owner.submit(candidate, now_robot=now_robot(),
                    map_epoch=window.map_epoch, map_revision=window.map_revision,
                    known_event_ids=frozenset(evidence))
            except (AdapterError, StrategyError, ValueError, TypeError):
                return result('rejected')
            return result('admitted')

    def run_one(self, *, now_robot: Callable[[], float],
                current_map: Callable[[], tuple[int, int | None]]) -> AdapterOutcome:
        request = self.begin_request(current_map=current_map)
        if isinstance(request, AdapterOutcome):
            return request
        try:
            raw = self.provider(deepcopy(request.context))
        except Exception:
            return self.complete_request(request, None, now_robot=now_robot, current_map=current_map,
                                         discard='model_error')
        # Legacy offline replay intentionally permits historical same-session
        # journal evidence. Live completion uses the default exact-owner fence.
        return self.complete_request(request, raw, now_robot=now_robot, current_map=current_map,
                                     strict_owner=False)
