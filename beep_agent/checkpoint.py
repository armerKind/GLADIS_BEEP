"""Offline atomic AgentSession + GoalCoordinator checkpoint; no bridge I/O.

One replaceable JSON document prevents a torn pair. EventJournal is a separate
append-only file and is NOT atomically committed with this checkpoint.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile

from .coordinator import CoordinatorError, GoalCoordinator
from .fsutil import fsync_directory, lock_exclusive
from .session import AgentSession, SessionIdentityError


class CheckpointError(ValueError):
    pass


class CombinedCheckpoint:
    """Single-document persistence with fsync and generation-fenced writers."""

    def __init__(self, path: Path):
        self.path = Path(path)
        self.generation = 0
        self.live = None
        self._stamp = None

    def file_stamp(self):
        try:
            stat = self.path.stat()
        except FileNotFoundError:
            return None
        return stat.st_dev, stat.st_ino, stat.st_size, stat.st_ctime_ns

    @staticmethod
    def _live_state(raw, session):
        phases = {'stationary_observe', 'attached_observe', 'awaiting_release'}
        if (not isinstance(raw, dict) or set(raw) != {'phase', 'map_epoch', 'map_revision', 'robot_time', 'journal', 'pending_release_id'}
                or raw['phase'] not in phases
                or (raw['phase'] == 'stationary_observe') != (session.execution['lease_id'] is None)
                or any(type(raw[k]) is not int or raw[k] < 0 for k in ('map_epoch', 'map_revision'))
                or type(raw['robot_time']) not in (int, float) or not 0 <= raw['robot_time'] < float('inf')):
            raise CheckpointError('invalid live observation checkpoint')
        receipt = raw['pending_release_id']
        if receipt is not None and (raw['phase'] != 'awaiting_release' or
                not isinstance(receipt, str) or not receipt.strip() or len(receipt) > 256):
            raise CheckpointError('invalid pending release identity')
        seal = raw['journal']
        if (not isinstance(seal, dict) or set(seal) != {'count', 'digest', 'tail_time'}
                or type(seal['count']) is not int or seal['count'] < session.world.sequence
                or not isinstance(seal['digest'], str) or len(seal['digest']) != 64
                or (seal['count'] == 0) != (seal['tail_time'] is None)
                or (seal['tail_time'] is not None and (type(seal['tail_time']) not in (int, float)
                    or not 0 <= seal['tail_time'] <= raw['robot_time']))):
            raise CheckpointError('invalid live journal seal')
        return raw

    def _read(self, *, expected_robot_id=None, expected_boot_id=None, live=False):
        try:
            raw = json.loads(self.path.read_text(encoding='utf-8'))
            if (not isinstance(raw, dict) or set(raw) !=
                    ({'schema_version', 'generation', 'session', 'coordinator'} | ({'live'} if live else set()))
                    or type(raw['schema_version']) is not int or raw['schema_version'] != (2 if live else 1)
                    or type(raw['generation']) is not int or raw['generation'] < 1):
                raise CheckpointError('invalid combined checkpoint schema')
            session = AgentSession.from_dict(raw['session'],
                expected_robot_id=expected_robot_id, expected_boot_id=expected_boot_id)
            coordinator = GoalCoordinator.from_dict(session, raw['coordinator'])
            pair = raw['generation'], session, coordinator
            if live:
                state = self._live_state(raw['live'], session)
                if coordinator._bound_map is not None and (
                        not coordinator._shadow_attached or coordinator._bound_map[1:3] !=
                        (state['map_epoch'], state['map_revision'])):
                    raise CheckpointError('live checkpoint bound map disagrees')
                return pair + (state,)
            return pair
        except (OSError, ValueError, TypeError, KeyError, AttributeError,
                SessionIdentityError, CoordinatorError) as exc:
            raise CheckpointError('invalid, missing, or mismatched checkpoint') from exc

    def _lock(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        stream = (self.path.parent / (self.path.name + '.lock')).open('a+b')
        lock_exclusive(stream)
        return stream

    def load(self, *, expected_robot_id: str | None = None,
             expected_boot_id: str | None = None, live=False) -> tuple[AgentSession, GoalCoordinator]:
        with self._lock():
            generation, session, coordinator, *metadata = self._read(
                expected_robot_id=expected_robot_id, expected_boot_id=expected_boot_id, live=live)
            self.generation = int(generation)
            self.live = metadata[0] if metadata else None
            self._stamp = self.file_stamp()
            return session, coordinator

    def save(self, session: AgentSession, coordinator: GoalCoordinator, *, live=None) -> int:
        if (not isinstance(session, AgentSession) or not isinstance(coordinator, GoalCoordinator)
                or coordinator.session is not session or session.boot_id is None):
            raise CheckpointError('checkpoint needs one boot-bound session and its coordinator')
        # The coordinator always locks in this order; do not snapshot two
        # independently mutable objects in two separate file replacements.
        with coordinator._lock, session._strategy_lock:
            next_generation = self.generation + 1
            pair = dict(schema_version=1 if live is None else 2, generation=next_generation,
                        session=session._to_dict_locked(), coordinator=coordinator.to_dict())
            if live is not None:
                pair['live'] = self._live_state(live, session)
        try:
            payload = json.dumps(pair, sort_keys=True, allow_nan=False).encode('utf-8')
            parsed = json.loads(payload)
            check_session = AgentSession.from_dict(parsed['session'],
                expected_robot_id=session.robot_id, expected_boot_id=session.boot_id)
            GoalCoordinator.from_dict(check_session, parsed['coordinator'])
        except (ValueError, TypeError, KeyError, SessionIdentityError,
                CoordinatorError) as exc:
            raise CheckpointError('inconsistent combined checkpoint snapshot') from exc
        with self._lock():
            if self.path.exists():
                disk_generation, disk_session, *_ = self._read(live=live is not None)
                if ((disk_session.robot_id, disk_session.session_id, disk_session.boot_id) !=
                        (session.robot_id, session.session_id, session.boot_id)):
                    raise CheckpointError('checkpoint identity cannot be replaced')
            else:
                disk_generation = 0
            if disk_generation != self.generation:
                raise CheckpointError('stale checkpoint writer generation')
            temporary = None
            try:
                with tempfile.NamedTemporaryFile(mode='wb', dir=self.path.parent,
                        prefix=self.path.name + '.', suffix='.tmp', delete=False) as stream:
                    temporary = Path(stream.name)
                    stream.write(payload)
                    stream.flush()
                    os.fsync(stream.fileno())
                os.replace(temporary, self.path)
                fsync_directory(self.path.parent)
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
            self.generation = next_generation
            self.live = parsed.get('live')
            self._stamp = self.file_stamp()
            return self.generation
