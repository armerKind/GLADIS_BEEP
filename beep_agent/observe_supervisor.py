"""Host-only observe supervisor; deliberately has no motor or bridge adapter.

Cross-file journal/checkpoint persistence is not atomic. If an append exists
without its corresponding session checkpoint, refuse replay and reconcile
explicitly rather than inventing an exactly-once state transition.
"""
from __future__ import annotations

from copy import deepcopy
from collections import deque
from dataclasses import dataclass, replace

from .checkpoint import CombinedCheckpoint
from .coordinator import CoordinatorContext, GoalCoordinator
from .events import EventEnvelope
from .model_session import AdapterOutcome, ModelWindow, StrategicModelSession
from .phase_a import PhaseARecorder
from .session import AgentSession
from .tactical import TacticalEvent, TacticalGate


class SupervisorError(ValueError):
    pass


@dataclass(frozen=True)
class LiveReadback:
    context: CoordinatorContext
    reported_owner: tuple[str, str] | None
    stopped: bool
    terminal_state: str | None = None
    release_id: str | None = None
    stop_confirmed: bool = False


class ObserveOnlySupervisor:
    """Join existing offline contracts without a dispatch or live I/O surface."""

    def __init__(self, session: AgentSession, recorder: PhaseARecorder,
                 tactical: TacticalGate, model: StrategicModelSession,
                 coordinator: GoalCoordinator, checkpoint: CombinedCheckpoint, *, live=False):
        if (not isinstance(session, AgentSession) or session.boot_id is None
                or not isinstance(recorder, PhaseARecorder) or recorder.session is not session
                or not isinstance(tactical, TacticalGate) or tactical.session is not session
                or not isinstance(model, StrategicModelSession) or model.session is not session
                or model.journal is not recorder.journal
                or not isinstance(coordinator, GoalCoordinator) or coordinator.session is not session
                or not isinstance(checkpoint, CombinedCheckpoint)):
            raise SupervisorError('observe supervisor components must share one session/journal')
        self.session = session
        self.recorder = recorder
        self.tactical = tactical
        self.model = model
        self.coordinator = coordinator
        self.checkpoint = checkpoint
        self.live = live
        self.phase = (checkpoint.live or {}).get('phase', 'stationary_observe')
        self.pending_release_id = (checkpoint.live or {}).get('pending_release_id')
        self.hold_reason = None
        self.context: CoordinatorContext | None = None
        self.observing_since = None
        self._recent_evidence = deque(maxlen=128)
        self.last_live_offer_at = None
        self._check_alignment()
        if live:
            frames = [event.event_id for event in recorder._seen.values()
                      if (event.source, event.event_kind) == ('camera', 'frame_acquired')]
            if (len(frames) != session.world.sequence or
                    (frames[-1] if frames else None) != session.world.last_packet_id):
                raise SupervisorError('journal_checkpoint_mismatch')

    def _check_alignment(self) -> float | None:
        """Refuse a torn or externally extended journal before admitting a frame."""
        if self.live:
            seal = self.recorder.journal.seal()
            saved = self.checkpoint.live
            if (self.checkpoint.file_stamp() != self.checkpoint._stamp or
                    (saved is None and (seal['count'] != 0 or self.session.world.sequence != 0)) or
                    (saved is not None and saved['journal'] != seal)):
                raise SupervisorError('journal_checkpoint_mismatch')
            return seal['tail_time']
        records = self.recorder.journal.replay()
        if (len(records) != len(self.recorder._seen)
                or any(self.recorder._seen.get(item.event_id) != item
                       for item in records)):
            raise SupervisorError('journal ahead of or out of sync with checkpoint; reconciliation required')
        acquisitions = [item for item in records
                        if (item.source, item.event_kind) == ('camera', 'frame_acquired')]
        if (len(acquisitions) != self.session.world.sequence
                or (acquisitions[-1].event_id if acquisitions else None)
                   != self.session.world.last_packet_id):
            raise SupervisorError('journal ahead of or out of sync with checkpoint; reconciliation required')
        # A failed save can leave the live world aligned with the journal
        # while the durable checkpoint still trails both.
        if self.checkpoint.path.exists():
            generation, saved, _ = self.checkpoint._read(
                expected_robot_id=self.session.robot_id,
                expected_boot_id=self.session.boot_id)
            if (generation != self.checkpoint.generation
                    or saved.session_id != self.session.session_id
                    or saved.world.sequence != self.session.world.sequence
                    or saved.world.last_packet_id != self.session.world.last_packet_id):
                raise SupervisorError('journal ahead of or out of sync with checkpoint; reconciliation required')
        elif self.checkpoint.generation != 0 or self.session.world.sequence != 0:
            raise SupervisorError('journal ahead of or out of sync with checkpoint; reconciliation required')
        return records[-1].acquired_at_robot if records else None

    def hold(self, reason: str) -> None:
        self.phase = 'hold_unverified'
        self.hold_reason = self.hold_reason or reason
        self.context = None
        self.model.clear_pending()

    def _save_live(self, context, *, appended=False) -> int:
        try:
            seal = self.recorder.journal.seal()
            count = (self.checkpoint.live or {}).get('journal', {}).get('count', 0)
            if seal['count'] != count + int(appended):
                raise SupervisorError('journal_checkpoint_mismatch')
            return self.checkpoint.save(self.session, self.coordinator, live=dict(
                phase=self.phase, map_epoch=context.map_epoch, map_revision=context.map_revision,
                robot_time=context.now_robot, journal=seal, pending_release_id=self.pending_release_id))
        except (ValueError, OSError):
            self.hold('checkpoint_commit_failed')
            raise

    def reconcile_live(self, readback: LiveReadback) -> str:
        """First reconcile control receipts; never infer a release from an empty slot."""
        if not self.live:
            raise SupervisorError('live reconciliation requires a live supervisor')
        if self.hold_reason:
            return self.phase
        try:
            self._check_alignment()
            ctx = readback.context
            old = self.context
            saved = self.checkpoint.live
            if ctx.boot_id != self.session.boot_id:
                raise SupervisorError('boot_changed')
            if (saved and (ctx.map_epoch, ctx.map_revision) != (saved['map_epoch'], saved['map_revision'])):
                raise SupervisorError('map_changed')
            if (not ctx.map_verified or not ctx.sensors_fresh or
                    ctx.now_robot < max(old.now_robot if old else 0., saved['robot_time'] if saved else 0.)):
                raise SupervisorError('unverified_context')
            bound = self.session.mission_id, self.session.execution['lease_id']
            active = ctx.mission_id, ctx.lease_id
            previous_phase = self.phase
            if bound[1] is not None:
                if readback.reported_owner != bound:
                    raise SupervisorError('owner_replaced_or_unverified')
                if ctx.local_motion_active:
                    if self.phase != 'attached_observe' or active != bound or readback.terminal_state:
                        raise SupervisorError('owner_replaced_or_unverified')
                elif not readback.stopped:
                    raise SupervisorError('unverified_stop')
                elif readback.terminal_state and not (readback.release_id and readback.stop_confirmed):
                    raise SupervisorError('unverified_release')
                elif self.pending_release_id is not None and readback.release_id != self.pending_release_id:
                    raise SupervisorError('release_receipt_changed')
                elif self.phase == 'attached_observe':
                    self.phase = 'awaiting_release'
                    self.pending_release_id = readback.release_id
                elif readback.terminal_state:
                    assert readback.release_id is not None
                    release_context = replace(ctx, mission_id=bound[0], lease_id=bound[1])
                    result = {'failed': 'blocked', 'completed': 'completed', 'cancelled': 'cancelled'}
                    self.coordinator.complete_segment(release_context, result=result[readback.terminal_state],
                                                      release_id=readback.release_id)
                    self.phase = 'stationary_observe'
                    self.pending_release_id = None
            elif ctx.local_motion_active:
                if active != readback.reported_owner or readback.terminal_state or any(
                    row['mission_id'] == active[0] or row['lease_id'] == active[1]
                    for row in self.session.execution['lease_history']):
                    raise SupervisorError('unverified_or_reused_owner')
                self.coordinator.observe_existing_owner(ctx)
                self.phase = 'attached_observe'
            elif not readback.stopped or (readback.reported_owner is not None and not (
                    readback.terminal_state and readback.release_id and readback.stop_confirmed)):
                raise SupervisorError('unverified_stationary_owner')
            self.context = ctx
            if old is None or previous_phase != self.phase:
                self.observing_since = ctx.now_robot
            if not saved or previous_phase != self.phase:
                self.model.clear_pending()
                self._recent_evidence.clear()
                self.last_live_offer_at = None
                self._save_live(ctx)
        except SupervisorError as exc:
            self.hold(str(exc))
        except (ValueError, OSError, TypeError, KeyError):
            self.hold('unverified_ownership_or_storage')
        return self.phase

    def _live_context(self) -> CoordinatorContext:
        if not self.live or self.context is None or self.phase not in {'stationary_observe', 'attached_observe'}:
            raise SupervisorError('no verified live observation context')
        return self.context

    def record_live_signal(self, event: EventEnvelope, *, offer_model=False) -> bool:
        """Journal signals and screened snapshot metadata without inventing perception."""
        ctx = self._live_context()
        tail_time = self._check_alignment()
        signal = event.source, event.event_kind
        snapshot = (signal == ('camera', 'frame_acquired') and event.payload == {'screened_snapshot': True}
                    and offer_model and event.timestamp_quality == 'ingest_approximate')
        if not snapshot and signal not in {('lidar', 'lidar_observation'), ('audio', 'speech_evidence')}:
            raise SupervisorError('unsupported live signal')
        if event.source == 'audio' and (ctx.local_motion_active or not isinstance(event.payload, dict)
                or set(event.payload) != {'consented'} or event.payload['consented'] is not True
                or self.observing_since is None or event.acquired_at_robot < self.observing_since):
            return False
        if (event.event_id in self.recorder._seen or event.spatial_ready or
                (event.map_epoch, event.map_revision) != ctx.map_identity[1:3] or
                (event.map_snapshot_id != ctx.map_snapshot_id and event.timestamp_quality != 'ingest_approximate') or
                event.received_at_robot > ctx.now_robot or
                (tail_time is not None and event.received_at_robot < tail_time) or
                ctx.now_robot - event.acquired_at_robot > 10.):
            return False
        try:
            self.recorder.record_acquisition(event)
            self._save_live(ctx, appended=True)
        except (ValueError, OSError):
            self.hold('signal_commit_failed')
            raise
        if offer_model:
            self._offer_live(event)
        # A fused image is consumed once and detached from this writer. Don't
        # reuse its metadata in a future window lacking the actual JPEG.
        if not snapshot:
            self._remember_live_evidence(event)
        return True

    def _remember_live_evidence(self, event):
        if self.model.live_summaries:
            self._recent_evidence.append(event)

    def _offer_live(self, event):
        ctx = self._live_context()
        selected = {event.source: event.event_id}
        if self.model.live_summaries:
            for other in reversed(self._recent_evidence):
                if (other.source not in selected and other.source in {'lidar', 'audio', 'camera'}
                        and 0 <= event.acquired_at_robot - other.acquired_at_robot
                        and ctx.now_robot - other.acquired_at_robot <= 8.):
                    selected[other.source] = other.event_id
        sequence = self.recorder.journal.seal()['count']
        self.model.offer(ModelWindow(sequence, event.acquired_at_robot, event.map_epoch,
                                     event.map_revision, tuple(selected.values())))
        self.last_live_offer_at = ctx.now_robot

    def accept_live_model(self, request, raw, *, discard=None):
        if self.context is None or self.phase not in {'stationary_observe', 'attached_observe'}:
            return self.model.complete_request(request, None, now_robot=lambda: 0., current_map=lambda: (0, None),
                                               discard='stale')
        ctx = self._live_context()
        try:
            self._check_alignment()
            if ctx.now_robot - request.window.acquired_at_robot > 10.:
                discard = 'stale'
            result = self.model.complete_request(request, raw, now_robot=lambda: ctx.now_robot,
                current_map=lambda: (ctx.map_epoch, ctx.map_revision), discard=discard)
            if result.status == 'admitted':
                self.coordinator.tick(ctx)
                self._save_live(ctx)
            return result
        except (ValueError, OSError):
            self.hold('model_commit_unverified')
            return AdapterOutcome('stale', self.session.strategy['goal_revision'])

    def observe(self, event: EventEnvelope, attention: TacticalEvent,
                perception: dict, *, context: CoordinatorContext) -> dict:
        if self.live and self._live_context() != context:
            raise SupervisorError('live observation must use current verified context')
        last_journal_time = self._check_alignment()
        if (not isinstance(event, EventEnvelope) or not isinstance(attention, TacticalEvent)
                or not isinstance(context, CoordinatorContext) or not isinstance(perception, dict)
                or (context.mission_id, context.lease_id) !=
                   (self.session.mission_id, self.session.execution['lease_id'])
                or context.local_motion_active != (context.lease_id is not None)
                or context.boot_id != self.session.boot_id
                or not context.map_verified or not context.sensors_fresh
                or (event.robot_id, event.session_id, event.boot_id) !=
                   (self.session.robot_id, self.session.session_id, self.session.boot_id)
                or (event.mission_id, event.lease_id) != (context.mission_id, context.lease_id)
                or (event.source, event.event_kind) != ('camera', 'frame_acquired')
                or (event.map_epoch, event.map_revision) !=
                   (context.map_epoch, context.map_revision)
                or (event.map_snapshot_id != context.map_snapshot_id and
                    (event.timestamp_quality != 'ingest_approximate' or event.spatial_ready))
                or not event.received_at_robot <= context.now_robot
                or (attention.session_id, attention.boot_id, attention.map_epoch,
                    attention.map_revision, attention.mission_id, attention.lease_id) !=
                   (event.session_id, event.boot_id, event.map_epoch,
                    event.map_revision, event.mission_id, event.lease_id)
                or (attention.source, attention.suggestion) !=
                   ('visual_salience', 'attention_candidate')
                or attention.evidence_ids != (event.event_id,)
                or attention.acquired_at_robot != event.acquired_at_robot):
            raise SupervisorError('observe-only identity, provenance or ownership mismatch')
        if event.event_id in self.recorder._seen:
            raise SupervisorError('duplicate observation; already checkpointed')
        if ((self.session.world.sequence > 0
             and event.acquired_at_robot <= self.session.updated_at)
                or (last_journal_time is not None and
                    (event.received_at_robot < last_journal_time if self.live else
                     event.acquired_at_robot <= last_journal_time))):
            raise SupervisorError('non-monotonic observation timestamp')
        status = self.recorder.revisions.status()
        if ((status['boot_id'], status['map_epoch'], status['map_revision'], status['status']) !=
            (event.boot_id, event.map_epoch, event.map_revision, event.map_revision_status)):
            raise SupervisorError('unverified map revision')
        # WorldModel.update performs both schema validation and track matching;
        # exercise both on a copy before tactical state or durable I/O changes.
        deepcopy(self.session.world).update(perception,
            observed_at=event.acquired_at_robot, packet_id=event.event_id)
        disposition = self.tactical.ingest(attention, now_robot=context.now_robot,
            map_epoch=context.map_epoch, map_revision=context.map_revision,
            locomotion_active=context.local_motion_active, mixer_allowed=False)
        if not disposition.accepted or disposition.motor_authority:
            raise SupervisorError('tactical event was not admitted as advisory')
        # First make acquisition durable. If the later checkpoint fails, a
        # restart sees an unmatched journal event and refuses to proceed.
        if not self.recorder.record_acquisition(event):
            raise SupervisorError('duplicate acquisition')
        self.session.update(perception, observed_at=event.acquired_at_robot,
                            packet_id=event.event_id, mission_id=event.mission_id,
                            lease_id=event.lease_id)
        if self.live:
            generation = self._save_live(context, appended=True)
            self._offer_live(event)
            self._remember_live_evidence(event)
            return dict(event_id=event.event_id, checkpoint_generation=generation,
                        spatial_ready=False, motor_authority=False, dispatch_performed=False)
        self.model.offer(ModelWindow(self.session.world.sequence,
            event.acquired_at_robot, event.map_epoch, event.map_revision,
            (event.event_id,)))
        result = self.model.run_one(now_robot=lambda: context.now_robot,
            current_map=lambda: (context.map_epoch, context.map_revision))
        decision = self.coordinator.tick(context)
        if result.motor_authority or decision.motor_authority:
            raise SupervisorError('advisory output unexpectedly gained motor authority')
        generation = self.checkpoint.save(self.session, self.coordinator)
        return dict(event_id=event.event_id, evidence_quality=event.timestamp_quality,
            spatial_ready=event.spatial_ready, tactical_suggestion=disposition.suggestion,
            model_status=result.status, goal_revision=result.goal_revision,
            coordinator_action=decision.action, checkpoint_generation=generation,
            motor_authority=False, dispatch_performed=False, route_validated=False)
