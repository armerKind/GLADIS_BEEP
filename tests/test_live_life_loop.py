"""Deterministic host replay using the real supervisor, strategy, and durable files."""
from concurrent.futures import Future
from copy import deepcopy
import base64
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import patch
from urllib.parse import urlsplit

from beep_agent.events import EventEnvelope
from beep_agent.live_life_loop import LiveLifeLoop, ProducerFactories, ReadOnlyBridge
from beep_agent.live_producers import live_producer_factories
from beep_agent.memory import SemanticMemory
from beep_agent.observe_supervisor import ObserveOnlySupervisor
from beep_eyes.gemini import GEMINI_ROBOTICS_ER2, GeminiVisionClient
from beep_eyes.gemini_streaming import GeminiLiveSession
from PIL import Image
from scripts import run_beep_life_loop
from test_eyes_gemini_streaming import FakeLiveConnector, FakeLiveSocket, text_chunks, tool_call, tool_responses

FIXTURE = Path(__file__).parent / 'fixtures' / 'cap_confirmation_window0.json'
PERCEPTION = json.loads(FIXTURE.read_text())['response']


def proposal(prompt, identifier):
    win = prompt['window']
    at = win['acquired_at_robot']
    return dict(schema_version=1, proposal_id=identifier, session_id=prompt['session_id'],
        boot_id=prompt['boot_id'], map_epoch=win['map_epoch'], map_revision=win['map_revision'],
        base_goal_revision=prompt['goal_revision'], observed_world_sequence=prompt['world']['sequence'],
        goal_name='explore', target_track_id=None, issued_at_robot=at, expires_at_robot=at + 8.,
        source_event_ids=win['source_event_ids'], reason='Explore advisory only, no motor authority.')


class FakeBridge:
    def __init__(self):
        self.now, self.scan = 1., 0
        self.boot, self.revision = 'b', 3
        self.mission, self.lease = None, None
        self.paths = []
        self.jpeg: bytes | None = None

    def set_owner(self, key):
        self.lease = 'l-' + key
        self.mission = dict(id='m-' + key, lease_id=self.lease, state='running',
                            semantic_execution_enabled=False, motor_authority=False)

    def release(self, *, receipt='r-a', verified=True):
        self.lease = None
        self.mission.update(state='failed', finished_at=100., release_id=receipt, stop_confirmed=verified)

    def __call__(self, request, *, timeout):
        path = urlsplit(request.full_url).path
        if request.get_method() != 'GET' or request.data is not None or path not in {'/mission', '/frame.jpg'}:
            raise AssertionError('observer attempted an HTTP write or unsupported read')
        self.paths.append(path)
        if path == '/frame.jpg':
            if self.jpeg is not None:
                return io.BytesIO(self.jpeg)
            raise TimeoutError('synthetic camera timeout')
        self.scan += 1
        status = dict(boot_id=self.boot, robot_monotonic_s=self.now, scan_seen=True, scan_count=self.scan,
            scan_age_s=.02, motion_lease_id=self.lease, moving=self.lease is not None,
            semantic_execution_enabled=False, fall_suspected=False,
            sectors=dict.fromkeys(('front', 'front_left', 'front_right', 'left', 'right', 'rear'), 1.),
            slam=dict(map_epoch=2, map_revision=self.revision, map_revision_status='verified',
                      map_snapshot_id=f'grid-{self.scan}', pose_valid=True, usable=True))
        return io.BytesIO(json.dumps(dict(mission=self.mission, status=status)).encode())


class ManualJobs:
    """Provider threads are controlled independently of the fake robot/host clock."""
    def __init__(self):
        self.jobs = []

    def submit(self, worker, *args):
        future = Future()
        future.set_running_or_notify_cancel()
        self.jobs.append((future, worker, args))
        return future

    def job(self, lane):
        unfinished = [job for job in self.jobs if bool(job[2]) == (lane == 'model') and not job[0].done()]
        if len(unfinished) != 1:
            raise AssertionError((lane, len(unfinished)))
        return unfinished[0]

    def camera(self, value=PERCEPTION):
        self.job('camera')[0].set_result(deepcopy(value))

    def model(self, identifier):
        future, _, (prompt,) = self.job('model')
        body = proposal(prompt, identifier)
        future.set_result(body)
        return body

    def run(self, lane):
        future, producer, args = self.job(lane)
        try:
            future.set_result(producer(*args))
        except Exception as exc:
            future.set_exception(exc)


class LiveLifeLoopTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.bridge = FakeBridge()
        self.transport = ReadOnlyBridge('http://fake.invalid', open_request=self.bridge)
        self.jobs = ManualJobs()
        self.factories = ProducerFactories(camera=lambda jpeg: jpeg, strategy=lambda: lambda prompt: None)

    def build(self, *, vision=False, factories=None):
        loop = LiveLifeLoop(self.root, self.transport, no_cloud_vision=not vision,
            clock=lambda: self.bridge.now, submit=self.jobs.submit, factories=factories or self.factories)
        self.addCleanup(loop.close)
        return loop

    def tick(self, loop, *, delta=.5, **kwargs):
        self.bridge.now += delta
        return loop.poll(**kwargs)

    def speech(self, loop, id='speech:one'):
        ctx = loop.supervisor.context
        return loop._event(ctx, 'speech_evidence', 'audio', id, {'consented': True})

    def check_phase(self, loop, phase, **kwargs):
        report = self.tick(loop, **kwargs)
        self.assertEqual(report['phase'], phase, report)
        self.assertFalse(report['motor_authority'])
        self.assertFalse(report['dispatch_performed'])
        return report

    def test_exact_handoffs_late_and_duplicate_replies_and_process_restore(self):
        loop = self.build(vision=True)
        first = self.check_phase(loop, 'stationary_observe')
        sid = first['session_id']
        self.assertIsInstance(loop.supervisor, ObserveOnlySupervisor)
        self.assertIs(loop.supervisor.checkpoint, loop.checkpoint)
        self.assertIs(loop.supervisor.model.journal, loop.journal)
        self.assertIs(loop.supervisor.coordinator.session, loop.supervisor.session)
        # A concurrent observer is stopped at the writer fence, before HTTP.
        previous_reads = len(self.bridge.paths)
        other = self.build(vision=True)
        self.assertEqual(other.poll()['hold_reason'], 'canonical_writer_busy')
        self.assertEqual(len(self.bridge.paths), previous_reads)
        other.close()

        self.jobs.camera()
        self.check_phase(loop, 'stationary_observe')
        self.jobs.model('global-goal')
        report = self.check_phase(loop, 'stationary_observe')
        self.assertEqual((report['goal'], report['goal_revision']), ('explore', 1))
        old_speech = self.speech(loop, 'speech:before-A')
        self.bridge.set_owner('a')
        self.check_phase(loop, 'attached_observe')
        self.jobs.camera()  # in-flight stationary result, inadmissible on A
        self.check_phase(loop, 'attached_observe')
        self.jobs.camera()
        self.check_phase(loop, 'attached_observe')
        self.jobs.model('global-goal')  # duplicate proposal id, never submitted
        with patch.object(loop.supervisor.model.owner, 'submit', wraps=loop.supervisor.model.owner.submit) as submit:
            report = self.check_phase(loop, 'attached_observe')
            submit.assert_not_called()
        self.assertEqual(report['producer_outcomes']['model_duplicate'], 1)

        self.jobs.camera()
        self.check_phase(loop, 'attached_observe')
        late = self.jobs.job('model')
        # Exact owner but between lease removal and terminal publication.
        self.bridge.lease = None
        awaiting = self.check_phase(loop, 'awaiting_release')
        self.assertEqual(awaiting['lease_id'], 'l-a')
        loop.close()
        loop = self.build(vision=True)  # awaiting_release survives process restore
        self.check_phase(loop, 'awaiting_release')
        self.bridge.release()
        report = self.check_phase(loop, 'stationary_observe')
        self.assertEqual((report['session_id'], report['goal_revision'], report['lease_id']), (sid, 1, None))
        self.assertEqual(loop.supervisor.coordinator.to_dict()['release_ids'], ['r-a'])
        # Old process returns after receipt; its worker cannot mutate durable state.
        late[0].set_result(proposal(late[2][0], 'late-a'))
        self.check_phase(loop, 'stationary_observe', speech=old_speech)
        speech = self.speech(loop)
        self.check_phase(loop, 'stationary_observe', speech=speech)
        records = loop.journal.replay()
        self.assertNotIn(old_speech.event_id, {r.event_id for r in records})
        observed_speech, = [r for r in records if r.source == 'audio']
        self.assertEqual((observed_speech.mission_id, observed_speech.lease_id), (None, None))
        self.assertEqual(observed_speech.payload, {'consented': True})
        self.bridge.set_owner('b')
        report = self.check_phase(loop, 'attached_observe')
        loop.close()
        loop = self.build()
        report = self.check_phase(loop, 'attached_observe')
        self.assertEqual((report['session_id'], report['goal_revision'], report['lease_id']), (sid, 1, 'l-b'))
        self.bridge.release(receipt='r-b')
        self.check_phase(loop, 'awaiting_release')
        self.check_phase(loop, 'stationary_observe')
        self.assertEqual(loop.supervisor.coordinator.to_dict()['release_ids'], ['r-a', 'r-b'])
        self.assertEqual(set(self.bridge.paths), {'/mission'})

    def test_slow_provider_latest_window_wins_and_camera_json_faults_do_not_own_cadence(self):
        self.bridge.set_owner('a')
        loop = self.build(vision=True)
        self.check_phase(loop, 'attached_observe')
        self.jobs.camera()
        self.check_phase(loop, 'attached_observe')
        slow = self.jobs.job('model')
        for i in range(20):
            future, worker, _ = self.jobs.job('camera')
            if i == 2:
                with self.assertRaises(TimeoutError) as timeout:
                    worker()
                future.set_exception(timeout.exception)
            elif i == 3:
                future.set_result('{invalid json')
            else:
                self.jobs.camera()
            report = self.check_phase(loop, 'attached_observe')
            self.assertIs(self.jobs.job('model')[0], slow[0])
            self.assertGreaterEqual(report['observations'], report['polls'])
            self.assertEqual(report['goal_revision'], 0)
        self.assertEqual(self.bridge.now, 12.)  # exactly 10 s since model launch
        self.assertEqual(report['producer_outcomes']['camera_timeout'], 1)
        self.assertEqual(report['producer_outcomes']['camera_error'], 1)
        self.assertEqual(report['producer_outcomes']['model_timeout'], 1)
        slow[0].set_result(proposal(slow[2][0], 'expired-a'))
        self.check_phase(loop, 'attached_observe')
        latest = self.jobs.job('model')
        self.assertEqual(latest[2][0]['window']['source_event_ids'],
                         [loop.supervisor.session.world.last_packet_id])
        latest[0].set_result('{invalid model json')
        report = self.check_phase(loop, 'attached_observe')
        self.assertEqual(report['producer_outcomes']['model_error'], 1)
        self.assertEqual(report['producer_outcomes']['model_stale'], 1)
        self.assertEqual(report['goal_revision'], 0)
        self.assertEqual(self.bridge.paths.count('/mission'), report['polls'])

    def test_active_late_reply_is_fenced_before_mutation_after_owner_transition(self):
        loop = self.build(vision=True)
        self.bridge.set_owner('a')
        self.check_phase(loop, 'attached_observe')
        self.jobs.camera()
        self.check_phase(loop, 'attached_observe')
        self.bridge.release()
        self.check_phase(loop, 'awaiting_release')
        self.check_phase(loop, 'stationary_observe')
        self.jobs.model('stale-a')
        with patch.object(loop.supervisor.model.owner, 'submit', wraps=loop.supervisor.model.owner.submit) as submit:
            report = self.check_phase(loop, 'stationary_observe')
            submit.assert_not_called()
        self.assertEqual(report['producer_outcomes']['model_stale'], 1)
        self.assertEqual(report['goal_revision'], 0)

    def test_journal_and_checkpoint_ahead_are_not_repaired(self):
        for ahead in ('journal', 'checkpoint'):
            with self.subTest(ahead=ahead), tempfile.TemporaryDirectory() as root:
                self.root = Path(root)
                loop = self.build()
                self.check_phase(loop, 'stationary_observe')
                file = loop.journal.path
                if ahead == 'journal':
                    ctx = loop.supervisor.context
                    extra = loop._event(ctx, 'lidar_observation', 'lidar', 'injected-crash-tail', {})
                    loop.journal.append(extra)
                else:
                    file.unlink()
                before = loop.checkpoint.path.read_bytes()
                journal_before = file.read_bytes() if file.exists() else None
                loop.close()
                restored = self.build()
                self.check_phase(restored, 'hold_unverified')
                self.assertEqual(restored.checkpoint.path.read_bytes(), before)
                self.assertEqual(file.read_bytes() if file.exists() else None, journal_before)
                restored.close()

    def test_unverified_owner_map_boot_and_release_latch_hold(self):
        for fault in ('owner', 'map', 'boot', 'release', 'missing_owner'):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as root:
                self.root, self.bridge = Path(root), FakeBridge()
                self.transport = ReadOnlyBridge('http://fake.invalid', open_request=self.bridge)
                self.bridge.set_owner('a')
                loop = self.build()
                self.check_phase(loop, 'attached_observe')
                saved = loop.checkpoint.path.read_bytes()
                journal = loop.journal.path.read_bytes()
                if fault == 'owner':
                    self.bridge.set_owner('replacement')
                elif fault == 'map':
                    self.bridge.revision += 1
                elif fault == 'boot':
                    self.bridge.boot = 'other-boot'
                elif fault == 'missing_owner':
                    self.bridge.lease = self.bridge.mission = None
                else:
                    self.bridge.release(verified=False)
                self.check_phase(loop, 'hold_unverified')
                self.assertEqual(loop.supervisor.session.execution['lease_id'], 'l-a')
                self.assertEqual(loop.checkpoint.path.read_bytes(), saved)
                self.assertEqual(loop.journal.path.read_bytes(), journal)
                self.bridge.set_owner('a')
                self.check_phase(loop, 'hold_unverified')
                loop.close()

    def test_receipt_replacement_during_awaiting_release_is_rejected_after_restore(self):
        loop = self.build()
        self.bridge.set_owner('a')
        self.check_phase(loop, 'attached_observe')
        self.bridge.release(receipt='exact-r-a')
        self.check_phase(loop, 'awaiting_release')
        loop.close()
        loop = self.build()
        self.bridge.release(receipt='other-release-id')
        report = self.check_phase(loop, 'hold_unverified')
        self.assertEqual((report['hold_reason'], report['lease_id']), ('release_receipt_changed', 'l-a'))
        self.assertEqual(loop.supervisor.coordinator.to_dict()['release_ids'], [])

    def test_interrupted_commit_leaves_unrepaired_tail_and_does_not_restart_gait(self):
        loop = self.build()
        self.bridge.set_owner('a')
        self.check_phase(loop, 'attached_observe')
        with patch.object(loop.checkpoint, 'save', side_effect=OSError('synthetic disk failure')):
            self.check_phase(loop, 'hold_unverified')
        before = loop.checkpoint.path.read_bytes(), loop.journal.path.read_bytes()
        loop.close()
        loop = self.build()
        self.check_phase(loop, 'hold_unverified')
        self.assertEqual((loop.checkpoint.path.read_bytes(), loop.journal.path.read_bytes()), before)
        self.assertEqual(self.bridge.lease, 'l-a')
        self.assertEqual(self.bridge.paths, ['/mission'] * 3)

    def test_latch_skips_vision_factories_and_cli_only_reads(self):
        def forbidden(*args):
            self.fail('disabled vision factory was entered')
        factories = ProducerFactories(camera=forbidden, vision_strategy=forbidden)
        loop = self.build(factories=factories)
        self.check_phase(loop, 'stationary_observe')
        self.assertEqual(loop.outcomes, {})
        loop.close()
        seen = io.StringIO()
        with (patch('beep_agent.live_life_loop.build_opener', return_value=type('Opener', (), {'open': staticmethod(self.bridge)})()),
              patch.object(sys, 'argv', ['run_beep_life_loop.py', '--live-observe-only', '--no-cloud-vision',
                  '--output-root', str(self.root), '--bridge-url', 'http://fake.invalid', '--max-polls', '1']),
              redirect_stdout(seen)):
            run_beep_life_loop.main()
        self.assertEqual(json.loads(seen.getvalue())['http_permission'], 'read_only')
        self.assertEqual(self.bridge.paths, ['/mission', '/mission'])
        for path in ('/mission/start', '/mission/cancel', '/mission/bias', '/action', '/posture', '/audio/play'):
            with self.assertRaises(ValueError):
                self.transport._read(path, 10)

    def test_real_worker_cannot_block_writer_while_provider_waits(self):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        def camera():
            entered.set()
            if not release.wait(5):
                raise TimeoutError
            return PERCEPTION
        loop = LiveLifeLoop(self.root, self.transport, no_cloud_vision=False,
                            factories=ProducerFactories(camera=lambda _: camera))
        self.addCleanup(loop.close)
        self.bridge.set_owner('a')
        self.check_phase(loop, 'attached_observe')
        self.assertTrue(entered.wait(2.))
        for _ in range(5):
            self.check_phase(loop, 'attached_observe')
        self.assertEqual(loop.observations, 6)
        self.assertFalse(release.is_set())
        self.assertEqual(self.bridge.paths, ['/mission'] * 6)
        release.set()

    def snapshot_jpeg(self, color):
        data = io.BytesIO()
        Image.new('RGB', (32, 24), color).save(data, format='JPEG')
        return data.getvalue()

    def fake_hermes(self, argv, **kwargs):
        self.assertIn('--safe-mode', argv)
        self.assertIn('--toolsets=', argv)
        self.assertEqual(argv[argv.index('--provider') + 1], 'openai-codex')
        self.assertEqual(argv[-2:], ['--query-file', '-'])
        self.assertEqual(kwargs['timeout'], 9.)
        self.assertNotIn('GEMINI_API_KEY', kwargs['env'])
        prompt = json.loads(kwargs['input'].split(b'Observation JSON:\n', 1)[1])
        self.hermes.append(prompt)
        return subprocess.CompletedProcess(argv, 0, json.dumps(proposal(prompt, f'hermes-{len(self.hermes)}')).encode())

    def fake_gemini(self, url, headers, body, timeout):
        payload = json.loads(body)
        self.assertNotIn('tools', payload)
        self.assertEqual(len([p for p in payload['contents'][0]['parts'] if 'inlineData' in p]), 1)
        self.assertEqual(headers['x-goog-api-key'], 'fake-gemini-only')
        self.gemini.append(url)
        perception = deepcopy(PERCEPTION)
        perception['scene']['summary'] = 'SYNTHETIC_QUALITATIVE_VIEW'
        perception['plan'] = {'goal': 'Observe only.', 'steps': []}
        return {'candidates': [{'content': {'parts': [{'text': json.dumps(perception)}]}}]}

    def test_codex_no_cloud_uses_lidar_speech_and_read_only_memory(self):
        self.hermes = []
        # Seed the durable world through the normal opt-in observer, then resume
        # under the privacy latch. A restored visual summary must not escape.
        vision = self.build(vision=True)
        self.check_phase(vision, 'stationary_observe')
        picture = deepcopy(PERCEPTION)
        picture['scene']['summary'] = 'PRIVATE_OLD_VISUAL_SENTINEL'
        self.jobs.camera(picture)
        self.check_phase(vision, 'stationary_observe')
        vision.close()
        self.jobs = ManualJobs()
        bank = self.root / 'speech.json'
        memory = SemanticMemory(bank)
        with (patch.object(memory, 'speech_prompt_context', return_value=[{'source': 'confirmed_speech_memory',
                                                                            'heard': 'Remembered request'}]),
              patch('beep_agent.memory.SemanticMemory', return_value=memory),
              patch.dict(os.environ, {'GEMINI_API_KEY': 'must-not-forward'}),
              patch('beep_eyes.gemini.GeminiVisionClient.from_environment',
                    side_effect=AssertionError('Gemini credentials must not be resolved')) as forbidden):
            loop = self.build(factories=live_producer_factories(hermes_strategy=True, gemini_er2_camera=True,
                hermes_run=self.fake_hermes, memory_file=bank))
            self.check_phase(loop, 'stationary_observe')  # initial LiDAR window
            speech = self.speech(loop)
            self.check_phase(loop, 'stationary_observe', speech=speech)
            self.jobs.run('model')
            self.check_phase(loop, 'stationary_observe')  # newer speech window supersedes
            self.jobs.run('model')
            report = self.check_phase(loop, 'stationary_observe')
            forbidden.assert_not_called()
        prompt = self.hermes[-1]
        entries = prompt['window']['events']
        self.assertEqual({row['source'] for row in entries}, {'lidar', 'audio'})
        lidar, = [row for row in entries if row['source'] == 'lidar']
        self.assertEqual(lidar['summary']['sectors_m']['front'], 1.)
        self.assertEqual(set(prompt['window']['source_event_ids']), {row['event_id'] for row in entries})
        self.assertTrue(all(row['fingerprint'] and row['mission_id'] is None for row in entries))
        self.assertEqual(prompt['episodes'][0]['heard'], 'Remembered request')
        self.assertNotIn('PRIVATE_OLD_VISUAL_SENTINEL', json.dumps(self.hermes))
        self.assertEqual((report['goal_revision'], report['goal'], report['http_permission']), (1, 'explore', 'read_only'))
        self.assertEqual(set(self.bridge.paths), {'/mission'})

    def test_opt_in_er2_to_codex_across_exact_release(self):
        self.hermes, self.gemini = [], []
        self.bridge.jpeg = self.snapshot_jpeg('gray')
        self.bridge.set_owner('a')
        with patch.dict(os.environ, {'GEMINI_API_KEY': 'fake-gemini-only'}, clear=True):
            loop = self.build(vision=True, factories=live_producer_factories(hermes_strategy=True, gemini_er2_camera=True,
                hermes_run=self.fake_hermes, gemini_transport=self.fake_gemini))
            first = self.check_phase(loop, 'attached_observe')
            self.jobs.run('camera')
            self.jobs.run('model')
            self.check_phase(loop, 'attached_observe')
            self.jobs.run('model')
            report = self.check_phase(loop, 'attached_observe')
            self.assertEqual(report['goal_revision'], 1)
            self.bridge.release(receipt='r-a')
            self.check_phase(loop, 'awaiting_release')
            self.check_phase(loop, 'stationary_observe')
            self.jobs.run('model')
            self.check_phase(loop, 'stationary_observe', delta=10.)  # a new unowned snapshot may start
            self.jobs.run('camera')
            self.jobs.run('model')
            self.check_phase(loop, 'stationary_observe')
            self.jobs.run('model')
            report = self.check_phase(loop, 'stationary_observe')
        self.assertEqual(report['session_id'], first['session_id'])
        self.assertEqual(loop.supervisor.coordinator.to_dict()['release_ids'], ['r-a'])
        visual = [prompt for prompt in self.hermes if any(e['source'] == 'camera' for e in prompt['window']['events'])]
        self.assertEqual([prompt['owner']['lease_id'] for prompt in visual], ['l-a', None])
        for prompt in visual:
            self.assertEqual({e['source'] for e in prompt['window']['events']}, {'camera', 'lidar'})
            self.assertIn('SYNTHETIC_QUALITATIVE_VIEW', json.dumps(prompt))
        self.assertGreaterEqual(report['goal_revision'], 2)
        self.assertEqual(self.gemini, [f'https://generativelanguage.googleapis.com/v1beta/models/{GEMINI_ROBOTICS_ER2}:generateContent'] * 2)
        self.assertEqual(self.bridge.paths.count('/frame.jpg'), 2)

    def test_er2_lens_cap_blocks_upload_and_rest_override_is_explicit(self):
        self.hermes, self.gemini = [], []
        self.bridge.jpeg = self.snapshot_jpeg('black')
        factories = live_producer_factories(gemini_er2_camera=True, gemini_transport=self.fake_gemini)
        with patch.dict(os.environ, {'GEMINI_API_KEY': 'fake-gemini-only', 'BEEP_EYES_MODEL': 'gemini-fixture'}, clear=True):
            loop = self.build(vision=True, factories=factories)
            self.check_phase(loop, 'stationary_observe')
            self.jobs.run('camera')
            report = self.check_phase(loop, 'stationary_observe')
            self.assertEqual(report['producer_outcomes']['camera_error'], 1)
            self.assertEqual(self.gemini, [])
            self.bridge.jpeg = self.snapshot_jpeg('gray')
            self.check_phase(loop, 'stationary_observe', delta=10.)
            self.jobs.run('camera')
            self.check_phase(loop, 'stationary_observe')
        self.assertEqual(len(self.gemini), 1)
        self.assertTrue(self.gemini[0].endswith('/models/gemini-fixture:generateContent'))

    def test_real_producers_run_off_poll_thread_and_fail_without_bridge_writes(self):
        entered_model, entered_camera = threading.Event(), threading.Event()
        unblock = threading.Event()
        self.addCleanup(unblock.set)
        def held_hermes(argv, **kwargs):
            entered_model.set()
            unblock.wait(5.)
            raise subprocess.TimeoutExpired(argv, kwargs['timeout'])
        def held_vision(*_):
            entered_camera.set()
            unblock.wait(5.)
            raise ValueError('synthetic provider failure')
        self.bridge.jpeg = self.snapshot_jpeg('gray')
        self.bridge.set_owner('a')
        with patch.dict(os.environ, {'GEMINI_API_KEY': 'fake-gemini-only'}, clear=True):
            factories = live_producer_factories(hermes_strategy=True, gemini_er2_camera=True,
                hermes_run=held_hermes, gemini_transport=held_vision)
            loop = LiveLifeLoop(self.root, self.transport, no_cloud_vision=False,
                                factories=factories, clock=lambda: self.bridge.now)
            self.addCleanup(loop.close)
            self.check_phase(loop, 'attached_observe')
            self.assertTrue(entered_camera.wait(2.))
            self.assertTrue(entered_model.wait(2.))
            assert loop._camera_job is not None and loop._model_job is not None
            camera, model = loop._camera_job.result, loop._model_job.result
            for _ in range(20):
                report = self.check_phase(loop, 'attached_observe')
                assert loop._camera_job is not None and loop._model_job is not None
                self.assertIs(loop._model_job.result, model)
                self.assertIs(loop._camera_job.result, camera)
            self.assertEqual(report['observations'], report['polls'])
            self.assertEqual((report['producer_outcomes']['model_timeout'], report['producer_outcomes']['camera_timeout']), (1, 1))
            unblock.set()
            for future, error in ((camera, ValueError), (model, TimeoutError)):
                with self.assertRaises(error):
                    future.result(timeout=2.)
            report = self.check_phase(loop, 'attached_observe')
        self.assertEqual(report['goal_revision'], 0)
        self.assertEqual(self.bridge.paths.count('/mission'), report['polls'])

    def test_camera_evidence_age_is_still_fenced_within_model_worker_deadline(self):
        factories = ProducerFactories(camera=lambda _: lambda: deepcopy(PERCEPTION), strategy=lambda: lambda _: None,
                                      strategy_lidar_period_s=10., camera_period_s=10.)
        loop = self.build(vision=True, factories=factories)
        self.check_phase(loop, 'stationary_observe')
        self.jobs.model('baseline-lidar')
        self.check_phase(loop, 'stationary_observe')
        self.jobs.run('camera')
        self.check_phase(loop, 'stationary_observe', delta=3.5)
        assert loop._model_job is not None
        self.assertEqual(loop._model_job.deadline - self.bridge.now, 9.5)
        data = self.jobs.job('model')[2][0]
        self.assertTrue(any(row['source'] == 'camera' for row in data['window']['events']))
        self.jobs.model('over-age-vision')
        report = self.check_phase(loop, 'stationary_observe', delta=6.25)
        self.assertEqual(self.bridge.now - data['window']['acquired_at_robot'], 10.25)
        self.assertEqual(report['producer_outcomes'], {'model_admitted': 1, 'model_stale': 1})
        self.assertEqual(report['goal_revision'], 1)  # Only the baseline LiDAR proposal.

    def fake_direct_strategy(self, url, headers, body, timeout):
        self.assertEqual(url, f'https://generativelanguage.googleapis.com/v1beta/models/{GEMINI_ROBOTICS_ER2}:generateContent')
        self.assertEqual(headers['x-goog-api-key'], 'fake-gemini-only')
        self.assertEqual(timeout, 6.)
        request = json.loads(body)
        self.assertEqual(set(request), {'contents', 'generationConfig'})
        config = request['generationConfig']
        self.assertEqual(config['thinkingConfig'], {'thinkingLevel': 'LOW'})
        schema = config['responseJsonSchema']
        self.assertIs(schema['additionalProperties'], False)
        self.assertEqual(schema['properties']['goal_name']['enum'], ['explore', 'observe', 'rest'])
        self.assertNotIn('steps', schema['properties'])
        parts = request['contents'][0]['parts']
        packet = json.loads(parts[0]['text'].split('Observation JSON:\n', 1)[1])
        context = packet['context']
        frames = [e for e in context['window']['events'] if e['source'] == 'camera']
        if frames:
            self.assertEqual(len(parts), 2)
            self.assertEqual(parts[1]['inlineData']['mimeType'], 'image/jpeg')
            self.assertEqual(base64.b64decode(parts[1]['inlineData']['data']), self.bridge.jpeg)
            self.assertEqual(frames[0]['summary'], {'screened_snapshot': True})
        else:
            self.assertEqual(len(parts), 1)
        self.gemini.append(context)
        reply = {**packet['bindings'], 'goal_name': 'observe', 'source_event_ids': context['window']['source_event_ids'],
                 'reason': 'Observe using the available evidence.'}
        self.assertEqual(set(reply), set(schema['required']))
        return {'candidates': [{'finishReason': 'STOP', 'content': {'parts': [{'text': json.dumps(reply)}]}}]}

    def test_direct_text_only_cli_has_no_camera_or_restored_visual_data(self):
        legacy = self.build(vision=True)
        self.check_phase(legacy, 'stationary_observe')
        picture = deepcopy(PERCEPTION)
        picture['scene']['summary'] = 'PRIVATE_RESTORED_SCENE'
        self.jobs.camera(picture)
        self.check_phase(legacy, 'stationary_observe')
        legacy.close()
        self.gemini, self.jobs = [], ManualJobs()
        bank = self.root / 'speech.json'
        original_poll = LiveLifeLoop.poll

        def replay(loop):
            speech = self.speech(loop) if loop.polls == 1 else None
            self.bridge.now += .5
            report = original_poll(loop, speech=speech)
            if loop._model_job is not None:
                self.jobs.run('model')
            return report

        argv = ['run_beep_life_loop.py', '--live-observe-only', '--gemini-strategy', '--no-cloud-vision',
                '--output-root', str(self.root), '--bridge-url', 'http://fake.invalid', '--max-polls', '3',
                '--memory-file', str(bank)]
        with (patch.dict(os.environ, {'GEMINI_API_KEY': 'fake-gemini-only'}, clear=True),
              patch.object(sys, 'argv', argv), redirect_stdout(io.StringIO()) as stdout,
              patch('beep_agent.live_life_loop.ReadOnlyBridge', return_value=self.transport),
              patch('beep_agent.live_life_loop.LiveLifeLoop', side_effect=lambda *a, **k: LiveLifeLoop(
                  *a, **k, clock=lambda: self.bridge.now, submit=self.jobs.submit)),
              patch.object(LiveLifeLoop, 'poll', replay), patch('time.sleep'),
              patch('beep_agent.live_producers.live_producer_factories', side_effect=lambda **kw:
                  live_producer_factories(**kw, gemini_transport=self.fake_direct_strategy)),
              patch.object(SemanticMemory, 'speech_prompt_context', return_value=[{'source': 'confirmed_speech_memory',
                                                                                 'heard': 'Remembered request'}]),
              patch.object(self.transport, 'camera_jpeg', side_effect=AssertionError('camera under the latch')),
              patch('beep_agent.live_producers.subprocess.run', side_effect=AssertionError('unexpected subprocess'))):
            run_beep_life_loop.main()
        first, _, final = [json.loads(line) for line in stdout.getvalue().splitlines()]
        self.assertEqual((first['goal_revision'], final['goal_revision'], final['goal']), (0, 1, 'observe'))
        self.assertEqual(final['producer_outcomes'], {'model_superseded': 1, 'model_admitted': 1})
        self.assertEqual(set(self.bridge.paths), {'/mission'})
        prompt = self.gemini[-1]
        self.assertEqual({e['source'] for e in prompt['window']['events']}, {'lidar', 'audio'})
        self.assertIn('Remembered request', json.dumps(prompt['episodes']))
        self.assertNotIn('PRIVATE_RESTORED_SCENE', json.dumps(self.gemini))
        self.assertFalse(bank.exists())

    def test_direct_fused_snapshot_one_hop_and_exact_lease_release(self):
        self.gemini = []
        self.bridge.jpeg = self.snapshot_jpeg('gray')
        self.bridge.set_owner('a')
        with (patch.dict(os.environ, {'GEMINI_API_KEY': 'fake-gemini-only'}, clear=True),
              patch.object(GeminiVisionClient, 'analyze_frame', side_effect=AssertionError('extra API hop')),
              patch('beep_agent.live_producers.subprocess.run', side_effect=AssertionError('unexpected subprocess'))):
            loop = self.build(vision=True, factories=live_producer_factories(gemini_strategy=True, gemini_er2_camera=True,
                gemini_transport=self.fake_direct_strategy))
            first = self.check_phase(loop, 'attached_observe')
            self.jobs.run('camera')
            self.check_phase(loop, 'attached_observe')
            self.jobs.run('model')
            self.assertEqual(self.check_phase(loop, 'attached_observe')['goal_revision'], 1)
            self.bridge.release(receipt='r-a')
            self.check_phase(loop, 'awaiting_release')
            self.check_phase(loop, 'stationary_observe')
            self.check_phase(loop, 'stationary_observe', delta=10.)
            self.jobs.run('camera')
            self.check_phase(loop, 'stationary_observe')
            self.jobs.run('model')
            final = self.check_phase(loop, 'stationary_observe')
        self.assertEqual(first['session_id'], final['session_id'])
        self.assertEqual(final['goal_revision'], 2)
        self.assertEqual(final['producer_outcomes'], {'model_admitted': 2})
        assert loop.supervisor is not None
        self.assertEqual(loop.supervisor.coordinator.to_dict()['release_ids'], ['r-a'])
        self.assertEqual([p['owner']['lease_id'] for p in self.gemini], ['l-a', None])
        for context in self.gemini:
            self.assertEqual({e['source'] for e in context['window']['events']}, {'camera', 'lidar'})
            self.assertTrue(all(e['lease_id'] == context['owner']['lease_id'] for e in context['window']['events']))
        self.assertEqual(self.bridge.paths.count('/frame.jpg'), len(self.gemini))
        events = [json.loads(line) for line in loop.journal.path.read_text().splitlines()]
        self.assertEqual([e['payload'] for e in events if e['source'] == 'camera'], [{'screened_snapshot': True}] * 2)

    def test_direct_fused_lens_cap_blocks_all_inference_for_that_window(self):
        self.bridge.jpeg = self.snapshot_jpeg('black')
        with patch.dict(os.environ, {'GEMINI_API_KEY': 'fake-gemini-only'}, clear=True):
            loop = self.build(vision=True, factories=live_producer_factories(gemini_strategy=True, gemini_er2_camera=True,
                gemini_transport=lambda *_: self.fail('unexpected API call')))
            self.check_phase(loop, 'stationary_observe')
            self.jobs.run('camera')
            report = self.check_phase(loop, 'stationary_observe')
        self.assertEqual(report['producer_outcomes'], {'camera_error': 1})
        self.assertEqual(report['goal_revision'], 0)
        self.assertEqual(len(self.jobs.jobs), 1)  # No inference job created, including text fallback.
        self.assertEqual(self.bridge.paths.count('/frame.jpg'), 1)

    def test_live_stream_fences_old_reply_and_admits_after_exact_release(self):
        contexts = []

        def respond(text):
            packet = json.loads(text.split('Observation JSON:\n', 1)[1])
            context = packet['context']
            contexts.append(context)
            self.assertEqual({e['source'] for e in context['window']['events']}, {'camera', 'lidar'})
            return [tool_call({'proposal_id': f"live-{context['window']['sequence']}", 'goal_name': 'observe',
                'source_event_ids': context['window']['source_event_ids'], 'reason': 'Observe the current snapshot.'})]

        old, new = FakeLiveSocket(respond), FakeLiveSocket(respond)
        connect = FakeLiveConnector(old, new)
        self.bridge.jpeg = self.snapshot_jpeg('gray')
        self.bridge.set_owner('a')
        with patch.dict(os.environ, {'GEMINI_API_KEY': 'fake-live-key'}, clear=True):
            loop = self.build(vision=True, factories=live_producer_factories(gemini_er2_streaming=True,
                streaming_connect=connect, streaming_clock=lambda: self.bridge.now))
            initial = self.check_phase(loop, 'attached_observe')
            self.jobs.run('camera')
            self.check_phase(loop, 'attached_observe')
            self.jobs.run('model')
            self.bridge.release(receipt='r-a')
            self.assertEqual(self.check_phase(loop, 'awaiting_release')['goal_revision'], 0)
            self.check_phase(loop, 'stationary_observe')
            self.jobs.run('camera')
            self.check_phase(loop, 'stationary_observe')
            self.jobs.run('model')
            final = self.check_phase(loop, 'stationary_observe')
        self.assertEqual(final['session_id'], initial['session_id'])
        self.assertEqual((initial['goal_revision'], final['goal_revision'], final['goal']), (0, 1, 'observe'))
        self.assertEqual(final['producer_outcomes'], {'model_stale': 1, 'model_admitted': 1})
        assert loop.supervisor is not None
        self.assertEqual(loop.supervisor.coordinator.to_dict()['release_ids'], ['r-a'])
        self.assertEqual([p['owner']['lease_id'] for p in contexts], ['l-a', None])
        for socket in (old, new):
            frame = socket.sent[1]['realtimeInput']['video']
            self.assertEqual(base64.b64decode(frame['data']), self.bridge.jpeg)
            self.assertEqual(tool_responses(socket), [dict(id='test-call', name='propose_goal',
                                                            response={'status': 'advisory_recorded'})])
        self.assertEqual(self.bridge.paths.count('/frame.jpg'), 2)
        self.assertTrue(old.closed.is_set())
        loop.close()
        self.assertTrue(new.closed.is_set())

    def test_live_stream_covered_or_corrupt_frame_never_connects(self):
        connect = FakeLiveConnector()
        with patch.dict(os.environ, {'GEMINI_API_KEY': 'fake-live-key'}, clear=True):
            loop = self.build(vision=True, factories=live_producer_factories(gemini_er2_streaming=True,
                streaming_connect=connect))
            for frame in (self.snapshot_jpeg('black'), b'broken JPEG'):
                self.bridge.jpeg = frame
                self.check_phase(loop, 'stationary_observe', delta=1.)
                self.jobs.run('camera')
                report = self.check_phase(loop, 'stationary_observe')
        self.assertEqual(report['producer_outcomes'], {'camera_error': 2})
        self.assertEqual(report['goal_revision'], 0)
        self.assertEqual(connect.calls, 0)
        self.assertEqual(len(self.jobs.jobs), 2)

    def test_live_stream_faults_do_not_block_poll_and_close_cancels_pending_read(self):
        self.bridge.jpeg = self.snapshot_jpeg('gray')
        for kind, packets in (('disconnect', [ConnectionError('fake drop')]),
                              ('invalid', text_chunks('not JSON')), ('timeout', []), ('close', [])):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as root:
                socket = FakeLiveSocket(lambda _: packets)
                connect = FakeLiveConnector(socket)
                with patch.object(GeminiLiveSession, 'from_environment', side_effect=lambda **kw:
                                  GeminiLiveSession('fake-live-key', timeout_s=.3 if kind == 'timeout' else 4., **kw)):
                    with LiveLifeLoop(Path(root), self.transport, no_cloud_vision=False,
                                     factories=live_producer_factories(gemini_er2_streaming=True,
                                         streaming_connect=connect), clock=lambda: self.bridge.now) as loop:
                        self.check_phase(loop, 'stationary_observe', delta=.01)
                        assert loop._camera_job is not None
                        loop._camera_job.result.result(timeout=2.)
                        report = self.check_phase(loop, 'stationary_observe', delta=.01)
                        assert loop._model_job is not None
                        worker = loop._model_job.result
                        if kind in {'timeout', 'close'}:
                            self.assertTrue(socket.awaiting.wait(2.))
                        for _ in range(5):
                            report = self.check_phase(loop, 'stationary_observe', delta=.01)
                        self.assertEqual(report['goal_revision'], 0)
                        if kind != 'close':
                            with self.assertRaises((TimeoutError, RuntimeError)):
                                worker.result(timeout=2.)
                            report = self.check_phase(loop, 'stationary_observe', delta=.01)
                            outcome = 'model_timeout' if kind == 'timeout' else 'model_error'
                            self.assertEqual(report['producer_outcomes'].get(outcome), 1)
                self.assertTrue(socket.closed.is_set())
                self.assertTrue(worker.done() or kind == 'close')
        self.assertEqual(set(self.bridge.paths), {'/mission', '/frame.jpg'})

    def test_live_stream_rejects_bad_tool_proposals_before_acknowledgement(self):
        for fault in ('id', 'extra_field', 'missing_field', 'citation', 'unknown_tool', 'plain_text'):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as root:
                def respond(text):
                    window = json.loads(text.split('Observation JSON:\n', 1)[1])['context']['window']
                    reply: dict[str, object] = dict(proposal_id=f"live-{window['sequence']}", goal_name='observe',
                                 source_event_ids=window['source_event_ids'], reason='Observe the current snapshot.')
                    if fault == 'id':
                        reply['proposal_id'] = 'live-old'
                    elif fault == 'extra_field':
                        reply['steps'] = []
                    elif fault == 'missing_field':
                        del reply['reason']
                    elif fault == 'citation':
                        reply['source_event_ids'] = [e['event_id'] for e in window['events'] if e['source'] == 'lidar']
                    elif fault == 'plain_text':
                        return text_chunks(json.dumps(reply))
                    return [tool_call(reply, name='unknown' if fault == 'unknown_tool' else 'propose_goal')]

                socket = FakeLiveSocket(respond)
                jobs = ManualJobs()
                self.bridge.jpeg = self.snapshot_jpeg('gray')
                with (patch.dict(os.environ, {'GEMINI_API_KEY': 'fake-live-key'}, clear=True),
                      LiveLifeLoop(Path(root), self.transport, no_cloud_vision=False,
                          factories=live_producer_factories(gemini_er2_streaming=True,
                              streaming_connect=FakeLiveConnector(socket)),
                          clock=lambda: self.bridge.now, submit=jobs.submit) as loop):
                    self.check_phase(loop, 'stationary_observe')
                    jobs.run('camera')
                    self.check_phase(loop, 'stationary_observe')
                    jobs.run('model')
                    report = self.check_phase(loop, 'stationary_observe')
                self.assertEqual(report['goal_revision'], 0)
                self.assertEqual(report['producer_outcomes'], {'model_error': 1})
                self.assertEqual(tool_responses(socket), [])
                self.assertTrue(socket.closed.is_set())

    def test_live_stream_cli_conflicts_fail_before_bridge_or_credentials(self):
        for conflict in ('--no-cloud-vision', '--gemini-er2-camera', '--gemini-strategy', '--hermes-strategy'):
            with self.subTest(conflict=conflict):
                argv = ['run_beep_life_loop.py', '--live-observe-only', '--output-root', str(self.root),
                        '--bridge-url', 'http://fake.invalid', '--gemini-er2-streaming', conflict]
                with (patch.object(sys, 'argv', argv), redirect_stderr(io.StringIO()),
                      patch('beep_agent.live_life_loop.ReadOnlyBridge', side_effect=AssertionError('bridge access')),
                      patch.object(GeminiLiveSession, 'from_environment', side_effect=AssertionError('credential lookup'))):
                    with self.assertRaises(SystemExit) as exc:
                        run_beep_life_loop.main()
                self.assertEqual(exc.exception.code, 2)

    def test_cli_rejects_conflicting_provider_flags_before_network(self):
        argv = ['run_beep_life_loop.py', '--live-observe-only', '--output-root', str(self.root),
                '--bridge-url', 'http://fake.invalid', '--no-cloud-vision', '--gemini-er2-camera']
        with (patch.object(sys, 'argv', argv), redirect_stderr(io.StringIO()) as stderr,
              patch('beep_agent.live_life_loop.ReadOnlyBridge', side_effect=AssertionError('must not construct'))):
            with self.assertRaises(SystemExit) as exc:
                run_beep_life_loop.main()
        self.assertEqual(exc.exception.code, 2)
        self.assertIn('conflicts with --no-cloud-vision', stderr.getvalue())
        argv = ['run_beep_life_loop.py', '--live-observe-only', '--output-root', str(self.root),
                '--bridge-url', 'http://fake.invalid', '--gemini-strategy', '--hermes-strategy']
        with (patch.object(sys, 'argv', argv), redirect_stderr(io.StringIO()) as stderr,
              patch('beep_agent.live_life_loop.ReadOnlyBridge', side_effect=AssertionError('must not construct'))):
            with self.assertRaises(SystemExit) as exc:
                run_beep_life_loop.main()
        self.assertEqual(exc.exception.code, 2)
        self.assertIn('not allowed with argument', stderr.getvalue())
