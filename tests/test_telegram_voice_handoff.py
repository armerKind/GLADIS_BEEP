"""Deterministic Telegram-to-speaker tests: loopback HTTP, no audio or motor I/O."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stderr
import http.client
import io
import json
from pathlib import Path
import socket
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from beep_agent.memory import SemanticMemory
from beep_bridge import beep_bridge as bridge
from scripts import run_social_voice as voice, social_relay as relay


class TelegramVoiceHandoffTests(unittest.TestCase):
    def setUp(self):
        for name, value in {'_active_motion_lease': None, '_active_mission': None, '_latest_mission': None,
                            '_idle_gesture_preflight': None, '_stop_in_progress': 0, '_mission_sequence': 0,
                            '_motion_lease_sequence': 0, '_last_stop_seq': 0}.items():
            self.enterContext(patch.object(bridge, name, value))
        self.enterContext(patch.dict(bridge.state, moving=False, posture='standing', posture_uncertain=False,
                                     motion_lease_id=None, sectors={}))
        self.player = self.enterContext(patch.object(bridge, 'play_bridge_audio', side_effect=AssertionError('unexpected playback')))
        self.enterContext(patch.object(bridge, 'observed_stop_burst', side_effect=AssertionError('unexpected STOP I/O')))
        self.enterContext(patch.object(voice, 'analog_playback', side_effect=AssertionError('wrong sink')))
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        self.bank = Path(tmp) / 'bank.json'
        self.calls = []
        self.drop_receipt = False
        self.receipt_overrides = {}
        fixture = self

        class Handler(bridge.Handler):
            def log_message(self, fmt, *args):
                pass

            def do_POST(self):
                fixture.calls.append(self.path.split('?')[0])
                super().do_POST()

            def send_json(self, obj, code=200):
                if self.path.startswith('/audio/play') and code == 200:
                    if fixture.drop_receipt:
                        self.connection.shutdown(socket.SHUT_RDWR)
                        self.close_connection = True
                        return
                    obj = {**obj, **fixture.receipt_overrides}
                super().send_json(obj, code)

        server = bridge.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.port = server.server_port
        self.origin = f'http://127.0.0.1:{self.port}'
        thread = threading.Thread(target=lambda: server.serve_forever(poll_interval=.02), daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(thread.join, 2)
        self.addCleanup(server.shutdown)

    def args(self, message='tg:account:chat:42', *extra):
        return voice.parse_args(['--speak', '--sink', 'robot_speaker', '--turn-id', message,
                                 '--bridge-url', self.origin, '--memory-file', str(self.bank),
                                 '--heard-text', 'Hello', '--reply', 'Hello back.', *extra])

    def deliver(self, args=None, *, synthesize=lambda _: b'fake-mp3'):
        receipt = {}
        voice.speak_turn(SemanticMemory(self.bank), args or self.args(), synthesize=synthesize, report=receipt.update)
        return receipt

    def test_lease_acquired_during_synthesis_is_rejected_by_real_http_handler(self):
        for finish_first in (False, True):
            with self.subTest(finish_first=finish_first), ThreadPoolExecutor(max_workers=1) as pool:
                synthesizing, resume = threading.Event(), threading.Event()

                def paused(_):
                    synthesizing.set()
                    if not resume.wait(2):
                        raise AssertionError('test did not release synthesis')
                    return b'mp3'

                future = pool.submit(self.deliver, self.args(f'tg:lease:{int(finish_first)}'), synthesize=paused)
                lease = None
                try:
                    self.assertTrue(synthesizing.wait(2))
                    lease = bridge.begin_motion('offline-test-lease', max_duration=5)
                    if finish_first:
                        bridge.end_motion(lease)
                        lease = None
                    resume.set()
                    receipt = future.result(2)
                finally:
                    resume.set()
                    if lease is not None:
                        bridge.end_motion(lease)
                self.assertEqual((receipt['http_status'], receipt['delivery']), (409, 'rejected'))
                self.assertFalse(receipt['audio_confirmed'])
        self.assertEqual(self.calls, ['/audio/play', '/audio/play'])
        self.player.assert_not_called()
        self.assertFalse(self.bank.exists())

    def test_replaced_boot_and_expired_token_stay_rejected_even_when_idle(self):
        for fault in ('boot', 'expiry'):
            with self.subTest(fault=fault):
                token = voice.stationary_audio_preflight(self.origin)
                assert token is not None
                patcher = (patch.object(bridge, 'BOOT_ID', 'replacement-boot') if fault == 'boot' else
                           patch.object(bridge, '_idle_gesture_preflight', (token['token'], 0, time.monotonic() - 1)))
                with patcher:
                    receipt = voice.bridge_playback_receipt(b'mp3', 3., self.origin, preflight=token, turn_id=f'tg:{fault}')
                self.assertEqual((receipt.http_status, receipt.delivery), (409, 'rejected'))
        self.player.assert_not_called()

    def test_token_is_mandatory_and_consumed_once(self):
        def post_no_token():
            conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=2)
            try:
                conn.request('POST', '/audio/play', b'mp3', {'Content-Type': 'audio/mpeg'})
                response = conn.getresponse()
                return response.status
            finally:
                conn.close()
        self.assertEqual(post_no_token(), 409)
        token = voice.stationary_audio_preflight(self.origin)
        assert token is not None
        self.player.side_effect = lambda *_: time.time()
        play = lambda: voice.bridge_playback_receipt(b'mp3', 3., self.origin, preflight=token, turn_id='tg:once')
        self.assertTrue(play().audio_confirmed)
        self.assertEqual(play().http_status, 409)
        self.player.assert_called_once()

    def test_mic_epoch_sees_external_playback_and_recovers_after_failure(self):
        started, end = threading.Event(), threading.Event()
        def fake_play(*_):
            started.set()
            if not end.wait(3):
                raise AssertionError('test never released playback')
            raise RuntimeError('fake converter failure')

        self.player.side_effect = fake_play
        before = voice.direct_mic_epoch(self.origin)
        self.assertIsNotNone(before)
        assert before is not None
        with ThreadPoolExecutor(max_workers=1) as pool:
            fut = pool.submit(self.deliver)
            try:
                self.assertTrue(started.wait(2))
                self.assertIsNone(voice.direct_mic_epoch(self.origin))
            finally:
                end.set()
            self.assertEqual(fut.result(2)['delivery'], 'ambiguous')
        self.assertEqual(voice.direct_mic_epoch(self.origin), (before[0], before[1] + 1))

    def test_response_dropped_after_play_starts_is_ambiguous_and_never_replayed(self):
        self.drop_receipt = True
        self.player.side_effect = lambda *_: time.time()
        receipt = self.deliver()
        self.assertEqual(receipt['delivery'], 'ambiguous')
        self.assertFalse(receipt['audio_confirmed'])
        self.assertFalse(receipt['memory_written'])
        self.assertIsNone(receipt['timing']['bridge_play_start'])
        self.assertFalse(self.bank.exists())
        other = self.deliver(synthesize=Mock(side_effect=AssertionError('duplicate synthesized')))
        self.assertEqual(other['state'], 'duplicate_turn')
        self.assertEqual(self.calls, ['/audio/play'])
        self.player.assert_called_once()

    def test_ambiguous_host_relay_does_not_create_local_bank_or_sync_pi_memory(self):
        self.drop_receipt = True
        self.player.side_effect = lambda *_: time.time()
        pi_bank = self.bank.with_name('offline-pi-fixture.json')
        SemanticMemory(pi_bank).save()
        session = Mock()
        session.get.return_value = SimpleNamespace(status_code=200, json=lambda: {'content': pi_bank.read_text()})
        with (patch.object(relay, 'HOST_MEMORY', self.bank), patch.object(voice, 'edge_sonia', return_value=b'mp3')):
            receipt = relay.direct_turn(session, 'unused', self.args())
        self.assertEqual(receipt['delivery'], 'ambiguous')
        self.assertFalse(receipt['audio_confirmed'])
        self.assertFalse(self.bank.exists())
        self.assertEqual(SemanticMemory(pi_bank).conversations, [])
        session.get.assert_called_once()
        session.put.assert_not_called()
        self.player.assert_called_once()

    def test_duplicate_delivery_is_dropped_while_first_is_still_synthesizing(self):
        started, finish = threading.Event(), threading.Event()
        self.player.side_effect = lambda *_: time.time()

        def synthesize(_):
            started.set()
            if not finish.wait(2):
                raise AssertionError('test did not release synthesis')
            return b'mp3'

        with ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(self.deliver, synthesize=synthesize)
            try:
                self.assertTrue(started.wait(1))
                duplicate = self.deliver(synthesize=Mock(side_effect=AssertionError('duplicate synthesized')))
                self.assertEqual(duplicate['state'], 'duplicate_turn')
                self.assertEqual(self.calls, [])
            finally:
                finish.set()
            self.assertTrue(pending.result(2)['audio_confirmed'])
        self.player.assert_called_once()

    def test_old_bridge_without_audio_admission_recognition_is_not_used(self):
        stale = io.BytesIO(b'{"stationary_preflight":{"boot_id":"old","token":"test"}}')
        with patch.object(voice, '_bridge_open', return_value=stale) as request:
            receipt = self.deliver(synthesize=Mock(side_effect=AssertionError('synthesized without a gate')))
        request.assert_called_once_with(self.origin + '/mission?preflight=audio', timeout=3)
        self.assertFalse(receipt['audio_confirmed'])
        self.assertEqual(self.calls, [])

    def test_timeout_and_wrong_receipt_binding_do_not_confirm(self):
        token = voice.stationary_audio_preflight(self.origin)
        assert token is not None
        with patch.object(voice, '_bridge_open', side_effect=TimeoutError) as request:
            receipt = voice.bridge_playback_receipt(b'mp3', 3., self.origin, preflight=token, turn_id='tg:timeout')
        self.assertEqual(receipt.delivery, 'ambiguous')
        request.assert_called_once()
        self.player.side_effect = lambda *_: time.time()
        for field in ('boot_id', 'turn_id'):
            self.receipt_overrides = {field: 'not-the-request'}
            receipt = self.deliver(self.args(f'tg:wrong:{field}'))
            self.assertEqual(receipt['delivery'], 'ambiguous')
        self.assertFalse(self.bank.exists())

    def test_concurrent_stop_keeps_gate_closed_without_waiting_for_stop_io(self):
        stopping, finish = threading.Event(), threading.Event()
        token = voice.stationary_audio_preflight(self.origin)
        assert token is not None

        def stop_io(*_, **__):
            stopping.set()
            if not finish.wait(3):
                raise AssertionError('test did not release STOP')

        def stop_http():
            conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=4)
            try:
                conn.request('POST', '/stop', '{}')
                return json.loads(conn.getresponse().read())['ok']
            finally:
                conn.close()

        with patch.object(bridge, 'observed_stop_burst', side_effect=stop_io), ThreadPoolExecutor(max_workers=1) as pool:
            stopped = pool.submit(stop_http)
            try:
                self.assertTrue(stopping.wait(2))
                self.assertIsNone(voice.stationary_audio_preflight(self.origin))
                receipt = voice.bridge_playback_receipt(b'mp3', 3., self.origin, preflight=token, turn_id='tg:stop')
                self.assertEqual(receipt.http_status, 409)
                self.assertFalse(stopped.done())
            finally:
                finish.set()
            self.assertTrue(stopped.result(2))
        self.player.assert_not_called()

    def test_no_motor_owner_lock_held_during_audio_and_changed_owner_receipt_is_unconfirmed(self):
        started, finish = threading.Event(), threading.Event()

        def play(*_):
            started.set()
            if not finish.wait(3):
                raise AssertionError('audio held motor ownership lock')
            return time.time()

        self.player.side_effect = play
        with ThreadPoolExecutor(max_workers=2) as pool:
            pending = pool.submit(self.deliver)
            def acquire_and_release():
                bridge.end_motion(bridge.begin_motion('offline-test-lease', max_duration=5))
            try:
                self.assertTrue(started.wait(2))
                pool.submit(acquire_and_release).result(1)
            finally:
                finish.set()
            receipt = pending.result(2)
        self.assertEqual(receipt['delivery'], 'unconfirmed')
        self.assertFalse(receipt['audio_confirmed'])
        self.assertFalse(self.bank.exists())

    def test_explicit_telegram_sink_never_touches_bridge_or_spoken_memory(self):
        path = self.bank.with_suffix('.mp3')
        args = voice.parse_args(['--speak', '--sink', 'telegram_voice', '--turn-id', 'tg:alternate',
                                 '--memory-file', str(self.bank), '--heard-text', 'Hi', '--reply', 'Hi back.',
                                 '--telegram-audio-out', str(path)])
        with (patch.object(relay, 'HOST_MEMORY', self.bank), patch.object(relay, 'login') as login,
              patch.object(voice, 'edge_sonia', return_value=b'mp3')):
            result = relay.relay(args)
        login.assert_not_called()
        self.assertEqual(result['state'], 'telegram_voice_prepared')
        self.assertFalse(result['audio_confirmed'])
        self.assertEqual(path.read_bytes(), b'mp3')
        self.assertFalse(self.bank.exists())
        self.assertEqual(self.deliver(self.args('tg:alternate'))['state'], 'duplicate_turn')
        self.assertEqual(self.calls, [])
        base = ['--speak', '--heard-text', 'Hi', '--reply', 'Hi back.', '--memory-file', str(self.bank), '--turn-id', 'tg:1']
        with redirect_stderr(io.StringIO()):
            for extra in ([], ['--sink', 'robot_speaker'],
                          ['--sink', 'robot_speaker', '--bridge-url', self.origin, '--telegram-audio-out', str(path)]):
                with self.assertRaises(SystemExit):
                    voice.parse_args(base + extra)

    def test_upstream_timing_and_actual_tts_first_chunk_and_software_play_mark(self):
        now = time.time()
        args = self.args('tg:de', '--language', 'de-DE', '--telegram-receipt', str(now - 4),
                         '--asr-start', str(now - 3), '--asr-done', str(now - 2), '--gladis-text-ready', str(now - 1))
        calls = []

        class FakeCommunicate:
            def __init__(self, text, voice):
                calls.append((text, voice))

            async def stream(self):
                yield {'type': 'WordBoundary'}
                yield {'type': 'audio', 'data': b''}
                calls.append(time.time())
                yield {'type': 'audio', 'data': b'mp3'}
                calls.append(time.time())
                yield {'type': 'audio', 'data': b'more'}

        self.player.side_effect = lambda *_: time.time()
        with patch.dict('sys.modules', {'edge_tts': SimpleNamespace(Communicate=FakeCommunicate)}):
            receipt = self.deliver(args, synthesize=None)
        timing = receipt['timing']
        self.assertEqual(calls[0], ('Hello back.', 'de-DE-TanjaNeural'))
        self.assertEqual([timing[k] for k in voice.UPSTREAM_STAMPS], [now - n for n in (4, 3, 2, 1)])
        self.assertLessEqual(calls[1], timing['tts_first_byte'])
        self.assertLessEqual(timing['tts_first_byte'], calls[2])
        self.assertGreaterEqual(timing['bridge_play_start'], calls[2])
        self.assertEqual(timing['bridge_play_start_quality'], 'software_only')
        self.assertTrue(receipt['audio_confirmed'])
        self.assertEqual(len(SemanticMemory(self.bank).conversations), 1)


if __name__ == '__main__':
    unittest.main()
