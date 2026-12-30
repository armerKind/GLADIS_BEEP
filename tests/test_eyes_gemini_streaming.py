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


def advisory_args():
    return dict(proposal_id='live-1', goal_name='observe', source_event_ids=['camera-1'], reason='A visible scene.')


def tool_call(args, *, name='propose_goal', call_id='test-call'):
    return {'toolCall': {'functionCalls': [{'name': name, 'id': call_id, 'args': args}]}}


def tool_responses(socket):
    return [response for message in socket.sent if 'toolResponse' in message
            for response in message['toolResponse']['functionResponses']]


class FakeLiveSocket:
    def __init__(self, respond=lambda _: [tool_call(advisory_args())],
                 acknowledge=lambda: [{'serverContent': {'turnComplete': True}}]):
        self.sent, self.messages = [], [{'setupComplete': {}}]
        self.respond = respond
        self.acknowledge = acknowledge
        self.closed = threading.Event()
        self.awaiting = threading.Event()

    async def send(self, raw):
        message = json.loads(raw)
        self.sent.append(message)
        text = message.get('realtimeInput', {}).get('text')
        if text:
            self.messages.extend(self.respond(text))
        if 'toolResponse' in message:
            self.messages.extend(self.acknowledge())

    async def recv(self):
        if not self.messages:
            self.awaiting.set()
            await asyncio.Event().wait()
        value = self.messages.pop(0)
        if isinstance(value, Exception):
            raise value
        if isinstance(value, (str, bytes)):
            return value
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
    def propose(self, session, prompt, frame, *, scope):
        return session.propose(prompt, frame, scope=scope, validate=lambda raw: raw)

    def session(self, *sockets, timeout_s=.3):
        self.now = 10.
        self.connect = FakeLiveConnector(*sockets)
        session = GeminiLiveSession('fake-live-key', connect=self.connect, timeout_s=timeout_s, clock=lambda: self.now)
        self.addCleanup(session.close)
        return session

    def test_persistent_session_rate_scope_and_no_frame_replay(self):
        a, b = FakeLiveSocket(), FakeLiveSocket()
        session = self.session(a, b)
        self.assertEqual(self.propose(session, 'first', jpeg(), scope=('lease-a',)), advisory_args())
        self.assertIsNone(self.propose(session, 'too soon', jpeg(), scope=('lease-a',)))
        self.now += 1.
        self.assertEqual(self.propose(session, 'fresh', jpeg(), scope=('lease-a',)), advisory_args())
        self.assertEqual(self.connect.calls, 1)
        config = a.sent[0]['setup']
        self.assertEqual(config['model'], f'models/{MODEL}')
        self.assertEqual(config['generationConfig']['responseModalities'], ['TEXT'])
        self.assertEqual(config['generationConfig']['maxOutputTokens'], 2048)
        self.assertEqual(len(config['tools']), 1)
        tool, = config['tools'][0]['functionDeclarations']
        self.assertEqual((tool['name'], tool['behavior']), ('propose_goal', 'BLOCKING'))
        self.assertEqual(set(tool['parameters']['required']), set(advisory_args()))
        self.assertEqual(tool['parameters']['properties'], {
            'proposal_id': {'type': 'STRING'}, 'goal_name': {'type': 'STRING', 'enum': ['explore', 'observe', 'rest']},
            'source_event_ids': {'type': 'ARRAY', 'items': {'type': 'STRING'}}, 'reason': {'type': 'STRING'},
        })
        self.assertIn('solely by calling propose_goal', config['systemInstruction']['parts'][0]['text'])
        self.assertEqual(tool_responses(a), [dict(id='test-call', name='propose_goal',
                                                 response={'status': 'advisory_recorded'})] * 2)
        self.assertEqual(len([s for s in a.sent if 'video' in s.get('realtimeInput', {})]), 2)
        self.assertEqual([s['realtimeInput']['text'] for s in a.sent if 'text' in s.get('realtimeInput', {})],
                         ['first', 'fresh'])
        self.now += 1.
        self.assertEqual(self.propose(session, 'unowned', jpeg(), scope=(None,)), advisory_args())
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
                    self.propose(session, 'snapshot', frame, scope=())
        self.assertEqual(self.connect.calls, 0)
        self.propose(session, 'snapshot', jpeg(), scope=())
        self.now += 1.
        with self.assertRaises(CameraPrivacyError):
            self.propose(session, 'covered', jpeg('black'), scope=())
        self.assertEqual(len(socket.sent), 4)

    def test_disconnect_backoff_resumes_only_with_new_frame(self):
        a = FakeLiveSocket(lambda _: [ConnectionError('offline')])
        b = FakeLiveSocket()
        session = self.session(a, b)
        with self.assertRaises(GeminiError):
            self.propose(session, 'do not replay', jpeg(), scope=())
        self.assertTrue(a.closed.is_set())
        self.assertIsNone(self.propose(session, 'during backoff', jpeg(), scope=()))
        self.now += 1.
        self.assertEqual(self.propose(session, 'new turn', jpeg(), scope=()), advisory_args())
        self.assertEqual(self.connect.calls, 2)
        self.assertEqual(b.sent[-2]['realtimeInput']['text'], 'new turn')

    def test_invalid_or_nontext_stream_is_rejected_and_disconnected(self):
        args = advisory_args()
        one = tool_call(args)['toolCall']['functionCalls'][0]
        bad = {
            'prose': text_chunks('No call.'), 'json_text': text_chunks(json.dumps(args)),
            'malformed_envelope': [b'{"toolCall":'], 'duplicate_fields': [b'{"toolCall":{},"toolCall":{}}'],
            'nonfinite': [b'{"toolCall":{"args":NaN}}'],
            'oversize': [tool_call({**args, 'reason': 'x' * 8192})],
            'unknown': [tool_call(args, name='some_other_function')], 'empty_id': [tool_call(args, call_id='')],
            'missing': [tool_call({k: v for k, v in args.items() if k != 'reason'})],
            'extra': [tool_call({**args, 'steps': []})], 'unknown_goal': [tool_call({**args, 'goal_name': 'walk'})],
            'wrong_type': [tool_call({**args, 'source_event_ids': [1]})],
            'multiple': [{'toolCall': {'functionCalls': [one, one]}}],
            'audio': [{'serverContent': {'modelTurn': {'parts': [{'inlineData': {}}]}, 'turnComplete': True}}],
        }
        for fault, packets in bad.items():
            with self.subTest(fault=fault):
                socket = FakeLiveSocket(lambda _: packets)
                session = self.session(socket)
                with self.assertRaises(GeminiError):
                    self.propose(session, 'snapshot', jpeg(), scope=())
                self.assertEqual(tool_responses(socket), [])
                self.assertTrue(socket.closed.is_set())
                session.close()

    def test_only_validated_call_is_used_even_if_text_and_thoughts_arrive(self):
        packets = [{'serverContent': {'modelTurn': {'parts': [
            {'text': 'ignored', 'thought': True}, {'thoughtSignature': 'opaque'},
        ]}}}, tool_call(advisory_args())]
        socket = FakeLiveSocket(lambda _: packets, acknowledge=lambda: text_chunks('Ignored continuation.'))
        session = self.session(socket)
        self.assertEqual(self.propose(session, 'snapshot', jpeg(), scope=()), advisory_args())
        self.assertEqual(len(tool_responses(socket)), 1)

    def test_second_envelope_after_ack_is_not_admitted(self):
        socket = FakeLiveSocket(acknowledge=lambda: [tool_call(advisory_args(), call_id='second')])
        session = self.session(socket)
        with self.assertRaisesRegex(GeminiError, 'multiple or mixed'):
            self.propose(session, 'snapshot', jpeg(), scope=())
        self.assertEqual(len(tool_responses(socket)), 1)
        self.assertTrue(socket.closed.is_set())

    def test_timeout_and_close_during_recv(self):
        socket = FakeLiveSocket(lambda _: [])
        session = self.session(socket, timeout_s=.04)
        with self.assertRaises(TimeoutError):
            self.propose(session, 'slow', jpeg(), scope=())
        self.assertTrue(socket.closed.is_set())
        session.close()

        socket = FakeLiveSocket(lambda _: [])
        session = self.session(socket, timeout_s=2.)
        returned = threading.Event()

        def run():
            try:
                self.propose(session, 'close me', jpeg(), scope=())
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
