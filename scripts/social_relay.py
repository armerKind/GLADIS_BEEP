#!/usr/bin/env python3
"""Host-side Telegram relay with explicit robot or Telegram voice output.

Operator supplies a stable incoming ID, transcript and GLADIS reply. Robot
audio goes only through fenced bridge HTTP; Jupyter is for memory, not audio.
"""
from __future__ import annotations
import argparse
import asyncio
import base64
import hashlib
import json
import math
import os
import tempfile
import time
import uuid
from pathlib import Path

import websockets
# Tailscale is the normal route; explicitly set BEEP_HOST=192.168.8.88
# only for the DOGZILLA_WIFI backup when the host tailnet is unavailable.
os.environ.setdefault('BEEP_HOST', '100.100.141.33')
from scripts.jupyter_deploy_bridge import BASE, HOST, login
from beep_agent.memory import SemanticMemory
from scripts.run_social_voice import (UPSTREAM_STAMPS, add_turn_options, speak_turn,
                                      validate_speech_route, voice_for_language)

PI_SCRIPT = '/home/pi/beep_social/scripts/run_social_voice.py'
PI_MEMORY = '/home/pi/beep_social/memory_bank.json'
HOST_MEMORY = Path.home() / '.hermes/profiles/sol/beep_memory_bank.json'

def direct_turn(session, xsrf, args) -> dict:
    """Audio uses bridge HTTP; Jupyter carries only the small memory snapshot."""
    validate_speech_route(args)
    if args.sink != 'robot_speaker':
        raise ValueError('direct bridge delivery requires robot_speaker')
    url = BASE + '/api/contents/beep_social/memory_bank.json?content=1'
    prior = session.get(url, timeout=9)
    if prior.status_code != 200:
        prior.raise_for_status()
    original = prior.json()['content'].encode('utf-8')
    baseline = hashlib.sha256(original).digest()
    if HOST_MEMORY.exists() and hashlib.sha256(HOST_MEMORY.read_bytes()).digest() != baseline:
        raise RuntimeError('host/Pi semantic memory differs; reconcile before playback')
    if HOST_MEMORY.exists():
        bank = SemanticMemory(HOST_MEMORY)
    else:
        # Load the Pi baseline without writing the real host bank. An ambiguous
        # turn must not create or touch either bank.
        with tempfile.TemporaryDirectory(prefix='beep-memory-baseline-') as tmp:
            path = Path(tmp) / 'bank.json'
            path.write_bytes(original)
            bank = SemanticMemory(path)
        bank.path = HOST_MEMORY
    receipt = {}
    speak_turn(bank, args, report=receipt.update)
    if receipt.get('audio_confirmed') is not True or receipt.get('memory_written') is not True:
        return receipt
    # This is the commit to Pi, not audio transport. Never overwrite a bank
    # that changed independently while BEEP spoke.
    current = session.get(url, timeout=9)
    current.raise_for_status()
    if hashlib.sha256(current.json()['content'].encode()).digest() != baseline:
        raise RuntimeError('Pi semantic memory changed during speech; host copy retained')
    fresh = HOST_MEMORY.read_text(encoding='utf-8')
    started = time.perf_counter()
    target = BASE + '/api/contents/beep_social/memory_bank.json'
    headers = {'X-XSRFToken': xsrf, 'Content-Type': 'application/json'}
    uploaded = session.put(target, headers=headers,
        json={'type': 'file', 'format': 'text', 'content': fresh}, timeout=10)
    uploaded.raise_for_status()
    check = session.get(url, timeout=9)
    check.raise_for_status()
    if hashlib.sha256(check.json()['content'].encode()).digest() != hashlib.sha256(fresh.encode()).digest():
        raise RuntimeError('Pi semantic memory upload readback differs')
    conversations = json.loads(check.json()['content'])['conversations']
    if (not conversations or conversations[-1]['heard_text'] != ' '.join(args.heard_text.split())
            or conversations[-1]['spoken_reply'] != ' '.join(args.reply.split())):
        raise RuntimeError('Pi final conversation differs from delivered turn')
    receipt['memory_sync_s'] = round(time.perf_counter() - started, 3)
    receipt['verified_conversation_count'] = len(conversations)
    return receipt

async def execute(session, xsrf, code: str, *, timeout=55) -> dict:
    headers = {'X-XSRFToken': xsrf, 'Content-Type': 'application/json'}
    resp = session.post(BASE + '/api/kernels', headers=headers,
                        json={'name': 'python3'}, timeout=8)
    resp.raise_for_status()
    kernel = resp.json()['id']
    msg_id = str(uuid.uuid4())
    cookie = '; '.join(f'{c.name}={c.value}' for c in session.cookies)
    message = {'header': {'msg_id': msg_id, 'username': 'gladis',
               'session': str(uuid.uuid4()), 'msg_type': 'execute_request', 'version':'5.3'},
               'parent_header': {}, 'metadata': {},
               'content': {'code': code, 'silent': False, 'store_history': False,
                           'user_expressions': {}, 'allow_stdin': False,
                           'stop_on_error': True}, 'channel': 'shell', 'buffers': []}
    output = []
    try:
        async with websockets.connect(f'ws://{HOST}:8888/api/kernels/{kernel}/channels',
                    additional_headers={'Cookie': cookie}, open_timeout=8,
                    ping_interval=None) as ws:
            await ws.send(json.dumps(message))
            while True:
                msg = json.loads(await asyncio.wait_for(ws.recv(), timeout=timeout))
                if msg.get('parent_header', {}).get('msg_id') != msg_id:
                    continue
                if msg.get('msg_type') == 'stream':
                    output.append(msg['content'].get('text', ''))
                if msg.get('msg_type') == 'error':
                    raise RuntimeError('remote relay failed: ' +
                                       msg.get('content', {}).get('evalue', 'unknown error')[:240])
                if msg.get('msg_type') == 'execute_reply':
                    if msg.get('content', {}).get('status') != 'ok':
                        raise RuntimeError('remote relay execution failed')
                    return json.loads(''.join(output).strip())
    finally:
        session.delete(BASE + '/api/kernels/' + kernel, headers=headers, timeout=8).raise_for_status()

def relay(args) -> dict:
    if args.read_context:
        session, xsrf = login()
        payload = {'mode': 'read', 'person_id': args.person_id}
        return asyncio.run(execute(session, xsrf, remote_code(payload)))
    validate_speech_route(args)
    if args.sink == 'telegram_voice':
        receipt = {}
        speak_turn(SemanticMemory(HOST_MEMORY), args, report=receipt.update)
        return receipt
    session, xsrf = login()
    return direct_turn(session, xsrf, args)

def remote_code(payload: dict) -> str:
    if payload.get('mode') != 'read':
        raise ValueError('Jupyter relay is read-context only')
    encoded = base64.b64encode(json.dumps(payload, ensure_ascii=False).encode()).decode()
    return '''import base64,json,subprocess,sys
p=json.loads(base64.b64decode(%r))
a=[sys.executable,%r,'--memory-file',%r]
if p.get('person_id'):a+=['--person-id',p['person_id']]
a+=['--read-context']
r=subprocess.run(a,capture_output=True,text=True,timeout=48)
if r.returncode:raise RuntimeError('Pi social CLI rejected turn: '+r.stderr[-240:])
result=json.loads(r.stdout.strip())
print(json.dumps(result,ensure_ascii=False))
''' % (encoded, PI_SCRIPT, PI_MEMORY)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--read-context', action='store_true')
    mode.add_argument('--speak', action='store_true')
    p.add_argument('--heard-text')
    p.add_argument('--reply')
    p.add_argument('--memory-updates-json')
    p.add_argument('--person-id')
    p.add_argument('--speaker-gain', type=float, default=3.0)
    p.add_argument('--language', default='en',
                   help='Reply language code or locale (en, de, es, fr, zh, pt-BR...); no automatic translation')
    p.add_argument('--tts-voice', help='Optional Edge Neural voice in the selected language')
    p.add_argument('--bridge-url', help='Direct bridge audio over HTTP; Jupyter syncs semantic memory only')
    add_turn_options(p)
    args = p.parse_args()
    if args.speak:
        try:
            validate_speech_route(args)
            if not math.isfinite(args.speaker_gain):
                raise ValueError('speaker gain must be finite')
            args.speaker_gain = max(1.0, min(8.0, args.speaker_gain))
            args.tts_voice = voice_for_language(args.language, args.tts_voice)
        except ValueError as exc:
            p.error(str(exc))
    elif any((args.sink, args.turn_id, args.bridge_url, args.telegram_audio_out,
              *(getattr(args, key) is not None for key in UPSTREAM_STAMPS))):
        p.error('voice routing and timing fields require --speak')
    receipt = relay(args)
    print(json.dumps(receipt, ensure_ascii=False))
    if args.speak and receipt['state'] not in ('replied', 'telegram_voice_prepared', 'duplicate_turn'):
        raise SystemExit('audio delivery was not confirmed; semantic turn not committed')

if __name__=='__main__':
    main()
