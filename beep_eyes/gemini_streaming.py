"""Bounded, tool-free Gemini Robotics Live API transport for screened snapshots."""
from __future__ import annotations

import asyncio
import base64
import json
from concurrent.futures import Future
from math import isfinite
import os
import threading
import time
from typing import Awaitable, Callable, Protocol

from .gemini import GeminiError
from .privacy import ensure_visible

MODEL = 'gemini-robotics-er-2-streaming-preview'
LIVE_URL = ('wss://generativelanguage.googleapis.com/ws/'
            'google.ai.generativelanguage.v1beta.GenerativeService.BidiGenerateContent')
MAX_PROMPT_BYTES = 16_384
MAX_REPLY_BYTES = 8192
MAX_MESSAGE_BYTES = 65_536
MAX_TURN_MESSAGES = 96


class LiveSocket(Protocol):
    async def send(self, message: str) -> None: ...
    async def recv(self) -> str | bytes: ...
    async def close(self) -> None: ...


Connector = Callable[[str], Awaitable[LiveSocket]]


async def connect_live(api_key: str) -> LiveSocket:
    from websockets.asyncio.client import connect

    class NoRedirect(connect):
        def process_redirect(self, exc: Exception) -> Exception:
            return exc  # Never forward the auth header to a redirect target.

    return await NoRedirect(LIVE_URL, additional_headers={'x-goog-api-key': api_key}, proxy=None,
                            open_timeout=3., close_timeout=.35, max_size=MAX_MESSAGE_BYTES, max_queue=4)


def _json_object(text: str | bytes) -> dict:
    def unique(pairs):
        value = dict(pairs)
        if len(value) != len(pairs):
            raise GeminiError('duplicate fields in Gemini Live JSON')
        return value

    def no_constant(_):
        raise GeminiError('nonfinite value in Gemini Live JSON')

    try:
        value = json.loads(text, object_pairs_hook=unique, parse_constant=no_constant)
    except (ValueError, RecursionError) as exc:
        raise GeminiError('invalid Gemini Live JSON') from exc
    if not isinstance(value, dict):
        raise GeminiError('expected a Gemini Live JSON object')
    return value


def _payload_size(text: str | bytes) -> int:
    return len(text.encode('utf-8')) if isinstance(text, str) else len(text)


class GeminiLiveSession:
    """One lazy socket worker and one in-flight heartbeat, with no frame queue.

    The caller invokes propose from its existing provider worker, not its poll
    thread. The live socket belongs solely to the private asyncio worker. No
    bridge, journal, or goal-write capabilities enter this transport.
    """

    def __init__(self, api_key: str, *, connect: Connector = connect_live, timeout_s: float = 7.,
                 clock: Callable[[], float] = time.monotonic):
        if not api_key or not isfinite(timeout_s) or not 0 < timeout_s <= 8.:
            raise ValueError('invalid Gemini Live credential or deadline')
        self._api_key, self._connect, self._timeout_s, self._clock = api_key, connect, timeout_s, clock
        self._lock = threading.Lock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._active: Future | None = None
        self._closed = False
        self._task: asyncio.Task | None = None
        self._socket: LiveSocket | None = None
        self._scope: tuple | None = None
        self._opened_at = self._last_frame_at = float('-inf')
        self._turns, self._failures = 0, 0
        self._retry_at = float('-inf')

    @classmethod
    def from_environment(cls, **kwargs) -> GeminiLiveSession:
        key = os.environ.get('GEMINI_API_KEY') or os.environ.get('GOOGLE_API_KEY')
        if not key:
            raise GeminiError('GEMINI_API_KEY or GOOGLE_API_KEY is required for Gemini Live')
        return cls(key, **kwargs)

    def propose(self, prompt: str, jpeg: bytes, *, scope: tuple,
                validate: Callable[[dict], dict] | None = None) -> dict | None:
        if _payload_size(prompt) > MAX_PROMPT_BYTES:
            raise GeminiError('Gemini Live prompt exceeds size limit')
        ensure_visible(jpeg)  # Before encoding, opening a socket, or sending anything.
        with self._lock:
            if self._closed or self._active is not None:
                raise GeminiError('Gemini Live session closed or busy')
            if self._loop is None:
                loop = self._loop = asyncio.new_event_loop()
                self._thread = threading.Thread(target=self._serve, args=(loop,), daemon=True, name='beep-gemini-live')
                self._thread.start()
            future = self._active = asyncio.run_coroutine_threadsafe(self._run(prompt, jpeg, scope, validate), self._loop)
        try:
            return future.result(timeout=self._timeout_s + 1.5)
        except TimeoutError:
            future.cancel()
            raise
        finally:
            with self._lock:
                self._active = None

    @staticmethod
    def _serve(loop):
        asyncio.set_event_loop(loop)
        try:
            loop.run_forever()
        finally:
            loop.close()

    async def _run(self, prompt, jpeg, scope, validate):
        if self._closed or self._task is not None:
            raise GeminiError('Gemini Live worker closed or busy')
        self._task = asyncio.current_task()
        try:
            # Do not keep old visual context across exact owner/map changes or
            # across long idle periods. No session resumption or frame replay.
            now = self._clock()
            if self._socket is not None and (self._scope != scope or self._turns >= 32
                    or now - self._opened_at >= 60. or now - self._last_frame_at >= 15.):
                await self._drop()
            if now < self._retry_at or now - self._last_frame_at < 1.:
                return None  # Drop this heartbeat, never delay/queue its image.
            try:
                reply = await asyncio.wait_for(self._turn(prompt, jpeg, scope), timeout=self._timeout_s)
                if validate is not None:
                    reply = validate(reply)
            except Exception as exc:
                await self._drop()
                self._failures = min(self._failures + 1, 4)
                self._retry_at = self._clock() + min(8., 2. ** (self._failures - 1))
                if isinstance(exc, (TimeoutError, GeminiError)):
                    raise
                raise GeminiError('Gemini Live connection or turn failed') from exc
            self._failures = 0
            self._turns += 1
            return reply
        finally:
            self._task = None

    async def _receive(self, socket):
        raw = await socket.recv()
        if not isinstance(raw, (str, bytes)) or _payload_size(raw) > MAX_MESSAGE_BYTES:
            raise GeminiError('Gemini Live message exceeds size limit')
        message = _json_object(raw)
        if any(key in message for key in ('toolCall', 'toolCallCancellation', 'goAway', 'error')):
            raise GeminiError('Gemini Live turn interrupted or requested an unsupported operation')
        return message

    async def _turn(self, prompt, jpeg, scope):
        if self._socket is None:
            self._socket = await self._connect(self._api_key)
            await self._socket.send(json.dumps({'setup': {
                'model': f'models/{MODEL}', 'generationConfig': {'responseModalities': ['TEXT'],
                'maxOutputTokens': 1024, 'thinkingConfig': {'thinkingLevel': 'LOW'}}, 'tools': [],
            }}))
            ready = await self._receive(self._socket)
            if not isinstance(ready.get('setupComplete'), dict) or 'serverContent' in ready:
                raise GeminiError('Gemini Live setup was not confirmed')
            self._scope, self._opened_at, self._turns = scope, self._clock(), 0
        socket = self._socket
        video = {'realtimeInput': {'video': {'mimeType': 'image/jpeg', 'data': base64.b64encode(jpeg).decode('ascii')}}}
        self._last_frame_at = self._clock()  # Count ambiguous sends against the rate budget too.
        await socket.send(json.dumps(video))
        await socket.send(json.dumps({'realtimeInput': {'text': prompt}}))
        chunks = []
        size = 0
        for _ in range(MAX_TURN_MESSAGES):
            message = await self._receive(socket)
            content = message.get('serverContent')
            if content is None:
                if not set(message) <= {'sessionResumptionUpdate', 'usageMetadata'}:
                    raise GeminiError('unexpected Gemini Live message')
                continue
            if not isinstance(content, dict) or content.get('interrupted'):
                raise GeminiError('Gemini Live turn was interrupted')
            turn = content.get('modelTurn', {})
            if not isinstance(turn, dict) or not isinstance(turn.get('parts', []), list):
                raise GeminiError('invalid Gemini Live model turn')
            for part in turn.get('parts', []):
                if (not isinstance(part, dict) or set(part) - {'text', 'thought', 'thoughtSignature'}
                        or not isinstance(part.get('text'), str)):
                    raise GeminiError('Gemini Live returned a non-text part')
                size += _payload_size(part['text'])
                if size > MAX_REPLY_BYTES:
                    raise GeminiError('Gemini Live reply exceeds size limit')
                if part.get('thought') is not True:
                    chunks.append(part['text'])
            if content.get('turnComplete') is True:
                text = ''.join(chunks).strip()
                # Live does not expose server-side structured outputs. Allow a
                # JSON fence only when it encloses the entire bounded reply.
                if text.startswith('```json\n') and text.endswith('\n```'):
                    text = text[8:-4]
                return _json_object(text)
        raise GeminiError('Gemini Live turn exceeds message limit')

    async def _drop(self):
        socket, self._socket = self._socket, None
        self._scope = None
        if socket is not None:
            try:
                await asyncio.wait_for(socket.close(), timeout=.5)
            except BaseException as exc:
                transport = getattr(socket, 'transport', None)
                if transport is not None:
                    transport.abort()
                if not isinstance(exc, Exception):
                    raise

    async def _shutdown(self):
        task = self._task
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        await self._drop()

    def close(self):
        """Cancel the active turn and close/join the dedicated socket worker."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            loop, thread = self._loop, self._thread
            if loop is None or thread is None:
                return
            closing = asyncio.run_coroutine_threadsafe(self._shutdown(), loop)
        try:
            closing.result(timeout=1.5)
        finally:
            loop.call_soon_threadsafe(loop.stop)
            thread.join(timeout=1.)
