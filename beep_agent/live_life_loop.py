"""Read-only I/O and scheduling for the canonical live observe supervisor.

The caller thread alone calls the supervisor. Optional worker jobs see only
copies of prompts or a read-only camera capability; they never own mission
cleanup, the world, or its persistence. No provider is configured by default.
"""
from __future__ import annotations

from concurrent.futures import Future
from copy import deepcopy
from dataclasses import dataclass, replace
import fcntl
from http.client import HTTPException
import json
from math import isfinite
from pathlib import Path
import threading
import time
from typing import Callable, Generic, TypeVar
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

from .checkpoint import CombinedCheckpoint
from .coordinator import CoordinatorContext, GoalCoordinator
from .events import EventEnvelope
from .journal import EventJournal
from .live_bridge_observer import BridgeRevisionView
from .model_session import ModelRequest, StrategicModelSession
from .observe_supervisor import LiveReadback, ObserveOnlySupervisor, SupervisorError
from .phase_a import PhaseARecorder
from .session import AgentSession
from .tactical import TacticalEvent, TacticalGate

SECTORS = ('front', 'front_left', 'front_right', 'left', 'right', 'rear')
Ticket = TypeVar('Ticket')


class ReadbackError(ValueError):
    pass


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class ReadOnlyBridge:
    """Fixed GET operations; no generic route, redirect, body, proxy, or write API."""

    def __init__(self, origin: str, *, open_request=None, timeout_s=1.):
        url = urlsplit(origin)
        if (url.scheme not in {'http', 'https'} or not url.hostname or url.username is not None
                or url.password is not None or url.path not in ('', '/') or url.query or url.fragment
                or not isfinite(timeout_s) or timeout_s <= 0):
            raise ValueError('expected an explicit HTTP(S) bridge origin and finite timeout')
        self._origin = origin.rstrip('/')
        self._open = open_request or build_opener(ProxyHandler({}), _NoRedirect()).open
        self._timeout_s = timeout_s

    def _read(self, path, limit):
        if path not in {'/mission', '/frame.jpg'}:
            raise ReadbackError('live observer endpoint not allowed')
        request = Request(self._origin + path, method='GET')
        with self._open(request, timeout=self._timeout_s) as response:
            data = response.read(limit + 1)
        if len(data) > limit:
            raise ReadbackError('readback exceeds size bound')
        return data

    def mission(self):
        return json.loads(self._read('/mission', 4 * 1024 * 1024))

    def camera_jpeg(self):
        from beep_eyes.privacy import ensure_visible
        jpeg = self._read('/frame.jpg', 2_000_000)
        ensure_visible(jpeg)
        return jpeg


def _identifier(value):
    return isinstance(value, str) and 0 < len(value) <= 256 and bool(value.strip())


def _finite(value):
    return type(value) in (float, int) and isfinite(value)


def parse_readback(payload):
    """Use the bundled /mission status and exact opaque IDs, not client time/intent."""
    if not isinstance(payload, dict) or not isinstance(payload.get('status'), dict) or 'mission' not in payload:
        raise ReadbackError('invalid_readback')
    status, mission = payload['status'], payload['mission']
    slam = status.get('slam')
    if (status.get('semantic_execution_enabled') is not False or not isinstance(slam, dict)
            or 'motion_lease_id' not in status or type(status.get('moving')) is not bool):
        raise ReadbackError('unverified_bridge_contract')
    owner, terminal, receipt = None, None, None
    active = status['motion_lease_id']
    confirmed = False
    if mission is not None:
        if (not isinstance(mission, dict) or mission.get('semantic_execution_enabled') is not False
                or mission.get('motor_authority') is not False
                or not _identifier(mission.get('id')) or not _identifier(mission.get('lease_id'))):
            raise ReadbackError('unverified_reported_owner')
        owner = mission['id'], mission['lease_id']
        mission_state = mission.get('state')
        if mission_state in ('starting', 'running'):
            if mission.get('release_id') is not None or mission.get('finished_at') is not None:
                raise ReadbackError('conflicting_active_release')
        elif mission_state in ('completed', 'failed', 'cancelled'):
            terminal = mission_state
            if _identifier(mission.get('release_id')) and mission.get('finished_at') is not None:
                receipt = mission['release_id']
                confirmed = mission.get('stop_confirmed') is True
        else:
            raise ReadbackError('unknown_mission_state')
    if active is not None and (owner is None or active != owner[1] or terminal is not None):
        raise ReadbackError('unverified_active_owner')
    sectors, age = status.get('sectors'), status.get('scan_age_s')
    scan_count = status.get('scan_count')
    fresh = (status.get('scan_seen') is True and type(scan_count) is int and scan_count > 0
             and _finite(age) and 0 <= age <= .6 and isinstance(sectors, dict)
             and all(_finite(sectors.get(k)) and sectors[k] > 0 for k in SECTORS)
             and status.get('fall_suspected') is False)
    ctx = CoordinatorContext(status['boot_id'], slam['map_epoch'], slam['map_revision'],
        slam['map_snapshot_id'], slam.get('map_revision_status') == 'verified' and
        slam.get('usable') is True and slam.get('pose_valid') is True,
        fresh, status['robot_monotonic_s'], owner[0] if active is not None and owner is not None else None,
        active, active is not None)
    return status, LiveReadback(ctx, owner, status['moving'] is False, terminal, receipt, confirmed)


@dataclass(frozen=True)
class ProducerFactories:
    """Trusted host composition seam. Vision factories are never called under the latch.

    A camera factory receives just a bounded JPEG reader. Its job returns a
    normalized qualitative perception dict, not raw media. The strategic
    factory handles prompts only, and under the latch receives no visual world
    data from a prior opt-in run. Factory construction must be local/cheap.
    A snapshot_strategy is a separate opt-in: the writer binds one screened
    JPEG to a journal window and hands it off once, without saving the bytes.
    """
    camera: object = None
    strategy: object = None
    vision_strategy: object = None
    strategy_lidar_period_s: float | None = None
    camera_period_s: float = 0.
    memory_source: Callable[[], list[dict]] | None = None
    snapshot_strategy: Callable[[], Callable] | None = None

    def build(self, bridge, *, no_cloud_vision):
        failures = []

        def make(factory, *args):
            if factory is None:
                return None
            try:
                provider = factory(*args)
                if not callable(provider):
                    raise TypeError('provider must be callable')
                return provider
            except Exception:
                failures.append('producer_factory_error')
                return None

        if not no_cloud_vision and self.snapshot_strategy is not None:
            strategy = make(self.snapshot_strategy)
            return (bridge.camera_jpeg if strategy is not None else None), strategy, failures
        camera = None if no_cloud_vision else make(self.camera, bridge.camera_jpeg)
        strategy_factory = self.strategy if no_cloud_vision else self.vision_strategy or self.strategy
        return camera, make(strategy_factory), failures


def daemon_submit(function, *args):
    future = Future()

    def run():
        if future.set_running_or_notify_cancel():
            try:
                result = function(*args)
            except BaseException as exc:
                future.set_exception(exc)
            else:
                future.set_result(result)

    threading.Thread(target=run, daemon=True, name='beep-observe-producer').start()
    return future


@dataclass
class _Job(Generic[Ticket]):
    ticket: Ticket
    result: Future
    deadline: float
    expired: bool = False
    binary: bool = False

    def poll(self, now):
        if now >= self.deadline and not self.expired:
            self.expired = True
            return 'producer_timeout', None
        if not self.result.done():
            return None, None
        if self.expired:
            return 'stale', None
        try:
            value = self.result.result()
            if self.binary:
                if not isinstance(value, bytes) or not 0 < len(value) <= 2_000_000:
                    raise ValueError('invalid snapshot result')
            elif isinstance(value, (str, bytes)):
                if len(value) > 131_072:
                    raise ValueError('unbounded provider result')
                value = json.loads(value)
            return 'ready', value
        except TimeoutError:
            return 'producer_timeout', None
        except Exception:
            return 'producer_error', None


class LiveLifeLoop:
    """Single-threaded canonical writer with a bounded polling/producer seam."""

    def __init__(self, directory: Path, bridge: ReadOnlyBridge, *, no_cloud_vision=True,
                 factories=ProducerFactories(), clock=time.monotonic, submit=daemon_submit,
                 producer_timeout_s=9.5):
        self.directory = Path(directory)
        self.checkpoint = CombinedCheckpoint(self.directory / 'stack2_checkpoint.json')
        self.journal = EventJournal(self.directory / 'event_journal.jsonl')
        self.bridge, self.clock, self.submit = bridge, clock, submit
        if not _finite(producer_timeout_s) or not 0 < producer_timeout_s <= 10.:
            raise ValueError('producer timeout must be within (0, 10] seconds')
        self.timeout_s = producer_timeout_s
        self.no_cloud_vision = no_cloud_vision
        self.factories = factories
        self._fused_snapshot = not no_cloud_vision and factories.snapshot_strategy is not None
        self.supervisor = None
        self._hold = None
        self._closed = False
        self._writer_thread = threading.get_ident()
        self._camera = self._strategy = None
        self._next_camera_at = float('-inf')
        self._camera_job: _Job[tuple[CoordinatorContext, int]] | None = None
        self._model_job: _Job[ModelRequest] | None = None
        self.polls = self.observations = 0
        self.outcomes = {}
        self.directory.mkdir(parents=True, exist_ok=True)
        self._writer = (self.directory / 'observe_writer.lock').open('a+b')
        try:
            fcntl.flock(self._writer, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self._writer.close()
            self._hold = 'canonical_writer_busy'

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        if self._closed:
            return
        self._closed = True
        # Running jobs hold only detached input and cannot commit anything.
        try:
            for job in (self._camera_job, self._model_job):
                if job is not None:
                    job.result.cancel()
            close_strategy = getattr(self._strategy, 'close', None)
            if callable(close_strategy):
                close_strategy()
        finally:
            self._writer.close()

    def _mark(self, key):
        self.outcomes[key] = self.outcomes.get(key, 0) + 1

    def _freeze(self, reason):
        self._hold = self._hold or reason
        if self.supervisor is not None:
            self.supervisor.hold(reason)

    def _open(self, status, ctx):
        if self.checkpoint.path.exists():
            session, coordinator = self.checkpoint.load(expected_robot_id='BEEP', live=True)
        else:
            session = AgentSession(robot_id='BEEP', mission_id=None, boot_id=ctx.boot_id, created_at=ctx.now_robot)
            coordinator = GoalCoordinator(session)
        recorder = PhaseARecorder(session, self.journal, BridgeRevisionView(status))
        model = StrategicModelSession(session, self.journal, lambda _: None,
            live_summaries=self.factories.strategy_lidar_period_s is not None,
            episodes_source=self.factories.memory_source)
        self.supervisor = ObserveOnlySupervisor(session, recorder, TacticalGate(session), model,
                                                coordinator, self.checkpoint, live=True)

    def _event(self, ctx, kind, source, event_id, payload, *, acquired=None, snapshot_id=None):
        supervisor = self.supervisor
        assert supervisor is not None
        return EventEnvelope.from_dict(dict(schema_version=1, event_id=event_id, event_kind=kind,
            source=source, robot_id='BEEP', session_id=supervisor.session.session_id, boot_id=ctx.boot_id,
            mission_id=ctx.mission_id, lease_id=ctx.lease_id, robot_clock='boot_monotonic',
            acquired_at_robot=ctx.now_robot if acquired is None else acquired, received_at_robot=ctx.now_robot,
            timestamp_quality='ingest_approximate', acquired_at_ros_ns=None, map_epoch=ctx.map_epoch,
            map_revision=ctx.map_revision, map_revision_status='verified',
            map_snapshot_id=snapshot_id or ctx.map_snapshot_id, capture_local_transform=None,
            evidence_id=None, payload=payload))

    def _consume_camera(self, ctx, before, perception):
        supervisor = self.supervisor
        assert supervisor is not None
        if (before.map_identity[:3], before.mission_id, before.lease_id) != (
                ctx.map_identity[:3], ctx.mission_id, ctx.lease_id) or ctx.now_robot - before.now_robot > 10.:
            self._mark('camera_stale')
            return
        try:
            payload = ({'qualitative_summary': perception['scene']['summary'][:512]}
                       if supervisor.model.live_summaries else {})
            event = self._event(ctx, 'frame_acquired', 'camera', f'frame:{before.now_robot:.9f}', payload,
                                acquired=before.now_robot, snapshot_id=before.map_snapshot_id)
            attention = TacticalEvent.from_dict(dict(schema_version=1, event_id='attention:' + event.event_id,
                session_id=event.session_id, boot_id=ctx.boot_id, map_epoch=ctx.map_epoch,
                map_revision=ctx.map_revision, mission_id=ctx.mission_id, lease_id=ctx.lease_id,
                source='visual_salience', acquired_at_robot=before.now_robot, ttl_ms=10000,
                confidence=perception['confidence'], suggestion='attention_candidate',
                bearing_hint_rad=None, evidence_ids=[event.event_id]))
            supervisor.observe(event, attention, perception, context=ctx)
            self.observations += 1
        except (ValueError, KeyError, TypeError):
            self._mark('camera_rejected')
            # Distinguish invalid perception from an interrupted canonical commit.
            supervisor._check_alignment()

    def _offer_snapshot(self, ctx, before):
        supervisor = self.supervisor
        assert supervisor is not None
        if (before.map_identity[:3], before.mission_id, before.lease_id) == (
                ctx.map_identity[:3], ctx.mission_id, ctx.lease_id):
            event = self._event(ctx, 'frame_acquired', 'camera', f'frame:{before.now_robot:.9f}',
                                {'screened_snapshot': True}, acquired=before.now_robot,
                                snapshot_id=before.map_snapshot_id)
            if supervisor.record_live_signal(event, offer_model=True):
                self.observations += 1
                return True
        self._mark('camera_stale')
        return False

    def _producer_step(self, ctx):
        supervisor = self.supervisor
        assert supervisor is not None
        now = self.clock()
        jpeg = None
        job = self._camera_job
        if job is not None:
            outcome, value = job.poll(now)
            if outcome is not None and outcome != 'ready':
                self._mark('camera_' + outcome.removeprefix('producer_'))
            if outcome is not None and job.result.done():
                self._camera_job = None
                if outcome == 'ready' and ctx is not None:
                    before, owner_epoch = job.ticket
                    if owner_epoch != len(supervisor.session.execution['lease_history']):
                        self._mark('camera_stale')
                    elif self._fused_snapshot:
                        if self._offer_snapshot(ctx, before):
                            jpeg = value
                    else:
                        self._consume_camera(ctx, before, value)
        if (self._camera is not None and self._camera_job is None and ctx is not None
                and now >= self._next_camera_at
                and (not self._fused_snapshot or (self._model_job is None and jpeg is None))):
            self._camera_job = _Job((ctx, len(supervisor.session.execution['lease_history'])),
                                    self.submit(self._camera), now + self.timeout_s, binary=self._fused_snapshot)
            self._next_camera_at = now + self.factories.camera_period_s

        job = self._model_job
        if job is not None:
            outcome, value = job.poll(now)
            if outcome is not None and job.result.done():
                self._model_job = None
                result = supervisor.accept_live_model(job.ticket, value,
                    discard=None if outcome == 'ready' else outcome)
                self._mark('model_' + result.status.removeprefix('producer_'))
            elif outcome == 'producer_timeout':
                self._mark('model_timeout')
        if (self._strategy is not None and self._model_job is None and ctx is not None and not supervisor.hold_reason
                and (not self._fused_snapshot or jpeg is not None)):
            request = supervisor.model.begin_request(current_map=lambda: (ctx.map_epoch, ctx.map_revision))
            if isinstance(request, ModelRequest):
                prompt = deepcopy(request.context)
                if self.no_cloud_vision or supervisor.model.live_summaries:
                    # The production prompt gets only journal-linked visual
                    # summaries, never mutable or restored visual tracks.
                    prompt['world'] = {'sequence': prompt['world']['sequence']}
                    goal = prompt['current_goal']
                    prompt['current_goal'] = {'name': goal['name']} if goal else None
                    if self.no_cloud_vision:
                        prompt['places'] = []
                        prompt.pop('semantic_memory', None)
                        window = prompt['window']
                        window['events'] = [row for row in window['events'] if row['source'] in {'lidar', 'audio'}]
                        window['source_event_ids'] = [row['event_id'] for row in window['events']]
                        if not window['events']:
                            supervisor.accept_live_model(request, None, discard='privacy_filtered')
                            return
                args = (prompt, jpeg) if self._fused_snapshot else (prompt,)
                self._model_job = _Job(request, self.submit(self._strategy, *args), now + self.timeout_s)

    def poll(self, *, speech: EventEnvelope | None = None):
        if self._closed or threading.get_ident() != self._writer_thread:
            raise RuntimeError('live observation must run on its open canonical writer thread')
        if self._hold is not None:
            return self.report()
        self.polls += 1
        try:
            status, readback = parse_readback(self.bridge.mission())
        except (ValueError, OSError, KeyError, TypeError, HTTPException):
            self._freeze('bridge_readback_unverified')
            return self.report()
        ctx = readback.context
        try:
            fresh = self.supervisor is None
            if fresh:
                self._open(status, ctx)
            supervisor = self.supervisor
            assert supervisor is not None
            phase = supervisor.reconcile_live(readback)
            if phase == 'hold_unverified':
                self._freeze(supervisor.hold_reason)
                return self.report()
            if fresh:
                self._camera, self._strategy, failures = self.factories.build(
                    self.bridge, no_cloud_vision=self.no_cloud_vision)
                for failure in failures:
                    self._mark(failure)
            revisions = supervisor.recorder.revisions
            assert isinstance(revisions, BridgeRevisionView)
            revisions.update(status)
            eligible = phase in {'stationary_observe', 'attached_observe'}
            if eligible:
                offer_text = self._strategy is not None and not self._fused_snapshot
                if speech is not None:
                    if ((speech.robot_id, speech.session_id, speech.boot_id) ==
                            ('BEEP', supervisor.session.session_id, ctx.boot_id)
                            and (speech.mission_id, speech.lease_id) == (None, None)
                            and not ctx.local_motion_active and speech.received_at_robot <= ctx.now_robot
                            and supervisor.record_live_signal(replace(speech, received_at_robot=ctx.now_robot),
                                                               offer_model=offer_text)):
                        self.observations += 1
                    else:
                        self._mark('speech_stale')
                event = self._event(ctx, 'lidar_observation', 'lidar', f'lidar:{status["scan_count"]}',
                    {'scan_count': status['scan_count'], 'sectors_m': {k: status['sectors'][k] for k in SECTORS}})
                period = self.factories.strategy_lidar_period_s
                last_offer = supervisor.last_live_offer_at
                offer_lidar = (offer_text and period is not None and
                               (last_offer is None or ctx.now_robot - last_offer >= period))
                self.observations += int(supervisor.record_live_signal(event, offer_model=offer_lidar))
            self._producer_step(ctx if eligible else None)
            if supervisor.hold_reason:
                self._freeze(supervisor.hold_reason)
        except (OSError, ValueError):
            self._freeze('journal_checkpoint_or_ownership_unverified')
        return self.report()

    def report(self):
        supervisor = self.supervisor
        session = None if supervisor is None else supervisor.session
        return dict(mode='live_observe_only', phase='hold_unverified' if self._hold or supervisor is None else supervisor.phase,
            hold_reason=self._hold or (None if supervisor is None else supervisor.hold_reason),
            session_id=None if session is None else session.session_id,
            mission_id=None if session is None else session.mission_id,
            lease_id=None if session is None else session.execution['lease_id'],
            goal_revision=None if session is None else session.strategy['goal_revision'],
            goal=None if session is None or session.selection is None else session.selection.goal.name,
            checkpoint_generation=self.checkpoint.generation, polls=self.polls, observations=self.observations,
            producer_outcomes=dict(self.outcomes), no_cloud_vision=self.no_cloud_vision,
            http_permission='read_only', motor_authority=False, dispatch_performed=False)
