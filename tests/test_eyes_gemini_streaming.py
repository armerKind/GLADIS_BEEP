import asyncio
import io
import json
import threading
import unittest
from unittest.mock import patch

from PIL import Image

from beep_eyes.gemini import GeminiError
from beep_eyes.gemini_streaming import GeminiLiveSession, MODEL
from beep_eyes.privacy import CameraPrivacyError


def jpeg(color='gray'):
    data = io.BytesIO()
    Image.new('RGB', (32, 24), color).save(data, format='JPEG')
    return data.getvalue()


def text_chunks(text):
    cut = len(text) // 2
    return [{'serverContent': {'modelTurn': {'parts': [{'text': chunk}]}, 'turnComplete': i == 1}}
            for i, chunk in enumerate((text[:cut], text[cut:]))]


class FakeLiveSocket:
    def __init__(self, respond=lambda _: text_chunks('{"result":true}')):
        self.sent, self.messages = [], [{'setupComplete': {}}]
        self.respond = respond
        self.closed = threading.Event()
        self.awaiting = threading.Event()

    async def send(self, raw):
        message = json.loads(raw)
        self.sent.append(message)
        text = message.get('realtimeInput', {}).get('text')
        if text:
            self.messages.extend(self.respond(text))

    async def recv(self):
        if not self.messages:
            self.awaiting.set()
            await asyncio.Event().wait()
        value = self.messages.pop(0)
        if isinstance(value, Exception):
            raise value
        return json.dumps(value).encode()

    async def close(self):
        self.closed.set()


class FakeLiveConnector:
    def __init__(self, *sockets):
        self.sockets, self.calls = sockets, 0

    async def __call__(self, key):
        if key != 'fake-live-key':
            raise AssertionError('unexpected credential')
        self.calls += 1
        return self.sockets[self.calls - 1]


class GeminiLiveSessionTests(unittest.TestCase):
    def session(self, *sockets, timeout_s=.3):
        self.now = 10.
        self.connect = FakeLiveConnector(*sockets)
        session = GeminiLiveSession('fake-live-key', connect=self.connect, timeout_s=timeout_s, clock=lambda: self.now)
        self.addCleanup(session.close)
        return session

    def test_persistent_session_rate_scope_and_no_frame_replay(self):
        a, b = FakeLiveSocket(), FakeLiveSocket()
        session = self.session(a, b)
        self.assertEqual(session.propose('first', jpeg(), scope=('lease-a',)), {'result': True})
        self.assertIsNone(session.propose('too soon', jpeg(), scope=('lease-a',)))
        self.now += 1.
        self.assertEqual(session.propose('fresh', jpeg(), scope=('lease-a',)), {'result': True})
        self.assertEqual(self.connect.calls, 1)
        config = a.sent[0]['setup']
        self.assertEqual(config['model'], f'models/{MODEL}')
        self.assertEqual(config['generationConfig']['responseModalities'], ['TEXT'])
        self.assertEqual(config['tools'], [])
        self.assertEqual(len([s for s in a.sent if 'video' in s.get('realtimeInput', {})]), 2)
        self.assertEqual([s['realtimeInput']['text'] for s in a.sent if 'text' in s.get('realtimeInput', {})],
                         ['first', 'fresh'])
        self.now += 1.
        self.assertEqual(session.propose('unowned', jpeg(), scope=(None,)), {'result': True})
        self.assertTrue(a.closed.is_set())
        session.close()
        self.assertTrue(b.closed.is_set())
        assert session._thread is not None
        self.assertFalse(session._thread.is_alive())

    def test_screening_is_before_connection_or_encoding_even_on_a_warm_socket(self):
        socket = FakeLiveSocket()
        session = self.session(socket)
        with patch('beep_eyes.gemini_streaming.base64.b64encode', side_effect=AssertionError('encoded blocked frame')):
            for frame in (jpeg('black'), jpeg('white'), b'not a JPEG', jpeg()[:40] + b'\xff\xd9'):
                with self.assertRaises(CameraPrivacyError):
                    session.propose('snapshot', frame, scope=())
        self.assertEqual(self.connect.calls, 0)
        session.propose('snapshot', jpeg(), scope=())
        self.now += 1.
        with self.assertRaises(CameraPrivacyError):
            session.propose('covered', jpeg('black'), scope=())
        self.assertEqual(len(socket.sent), 3)

    def test_disconnect_backoff_resumes_only_with_new_frame(self):
        a = FakeLiveSocket(lambda _: [ConnectionError('offline')])
        b = FakeLiveSocket()
        session = self.session(a, b)
        with self.assertRaises(GeminiError):
            session.propose('do not replay', jpeg(), scope=())
        self.assertTrue(a.closed.is_set())
        self.assertIsNone(session.propose('during backoff', jpeg(), scope=()))
        self.now += 1.
        self.assertEqual(session.propose('new turn', jpeg(), scope=()), {'result': True})
        self.assertEqual(self.connect.calls, 2)
        self.assertEqual(b.sent[-1]['realtimeInput']['text'], 'new turn')

    def test_invalid_or_nontext_stream_is_rejected_and_disconnected(self):
        bad = (text_chunks('not JSON'), text_chunks('{"dup":0,"dup":1}'), text_chunks('{"x":NaN}'),
               text_chunks(json.dumps({'oversize': 'x' * 8192})), [{'toolCall': {'functionCalls': []}}],
               [{'serverContent': {'modelTurn': {'parts': [{'inlineData': {}}]}, 'turnComplete': True}}])
        for packets in bad:
            with self.subTest(packets=type(packets[0])):
                socket = FakeLiveSocket(lambda _: packets)
                session = self.session(socket)
                with self.assertRaises(GeminiError):
                    session.propose('snapshot', jpeg(), scope=())
                self.assertTrue(socket.closed.is_set())
                session.close()

    def test_timeout_and_close_during_recv(self):
        socket = FakeLiveSocket(lambda _: [])
        session = self.session(socket, timeout_s=.04)
        with self.assertRaises(TimeoutError):
            session.propose('slow', jpeg(), scope=())
        self.assertTrue(socket.closed.is_set())
        session.close()

        socket = FakeLiveSocket(lambda _: [])
        session = self.session(socket, timeout_s=2.)
        returned = threading.Event()

        def run():
            try:
                session.propose('close me', jpeg(), scope=())
            except Exception:
                pass
            finally:
                returned.set()

        worker = threading.Thread(target=run, daemon=True)
        worker.start()
        self.assertTrue(socket.awaiting.wait(1.))
        session.close()
        self.assertTrue(returned.wait(1.))
        worker.join(timeout=1.)
        self.assertTrue(socket.closed.is_set())
        assert session._thread is not None
        self.assertFalse(session._thread.is_alive())
