#!/usr/bin/env python3
"""Fixture replay, passive live observation, or an opt-in one-shot wave."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from beep_agent.life_loop import ShadowLifeLoop  # noqa: E402


def main() -> None:
    parser=argparse.ArgumentParser(description=__doc__)
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--shadow',action='store_true',help='offline fixture replay (default)')
    modes.add_argument('--live-observe-only',action='store_true',
                       help='read-only bridge observer; never controls a mission')
    modes.add_argument('--supervised-wave',action='store_true',
                       help='one operator-triggered wave + audio + stand; never automatic')
    parser.add_argument('--fixture',type=Path,
        default=ROOT/'tests'/'fixtures'/'life_loop_shadow_events.json')
    parser.add_argument('--output-root',type=Path,required=True,
                        help='local checkpoint and trace directory')
    parser.add_argument('--split-at',type=int,default=4,
                        help='simulate process restart before this event')
    parser.add_argument('--bridge-url',default=None)
    parser.add_argument('--poll-interval',type=float,default=.5,
                        help='live observe interval in seconds')
    parser.add_argument('--max-polls',type=int,default=None,
                        help='exit after this many passive live polls (default: continuous)')
    parser.add_argument('--memory-file',type=Path,default=None)
    parser.add_argument('--no-cloud-vision',action='store_true',
                        help='explicit privacy latch; shadow and supervised-wave never use cloud images')
    strategy=parser.add_mutually_exclusive_group()
    strategy.add_argument('--hermes-strategy', action='store_true', help='legacy opt-in Hermes/Codex one-shot comparison')
    strategy.add_argument('--gemini-strategy', action='store_true', help='opt in to direct Gemini ER 2 advisory proposals')
    strategy.add_argument('--gemini-er2-streaming', action='store_true', help='opt in to Gemini ER 2 Live snapshot proposals')
    parser.add_argument('--hermes-model', default=None, help='Codex model for the isolated strategic turn')
    parser.add_argument('--hermes-profile', default=None, help='Hermes profile for the strategic turn (default: active)')
    parser.add_argument('--gemini-er2-camera', action='store_true',
                        help='opt in to screened snapshot uploads to Gemini Robotics ER 2')
    parser.add_argument('--person-id',default=None,
                        help='exact operator-confirmed memory ID; no visual recognition')
    parser.add_argument('--audio-file',type=Path,default=None,
                        help='optional pre-rendered MP3/WAV greeting')
    parser.add_argument('--physical-confirmed',action='store_true',
                        help='nearby operator has confirmed stable standing and clear floor')
    parser.add_argument('--gain',type=float,default=3.)
    args=parser.parse_args()
    if not args.live_observe_only and any((args.gemini_strategy, args.hermes_strategy, args.hermes_model, args.hermes_profile,
                                         args.gemini_er2_camera, args.gemini_er2_streaming)):
        parser.error('provider options require --live-observe-only')
    if args.live_observe_only:
        if args.no_cloud_vision and args.gemini_er2_camera:
            parser.error('--gemini-er2-camera conflicts with --no-cloud-vision')
        if args.gemini_er2_streaming and (args.no_cloud_vision or args.gemini_er2_camera):
            parser.error('--gemini-er2-streaming conflicts with --no-cloud-vision and --gemini-er2-camera')
        if not args.hermes_strategy and any((args.hermes_model, args.hermes_profile)):
            parser.error('Hermes model and profile options require --hermes-strategy')
        if args.memory_file and not (args.hermes_strategy or args.gemini_strategy or args.gemini_er2_streaming):
            parser.error('--memory-file requires a strategy producer in live observe-only mode')
        if (not args.bridge_url or not .1 <= args.poll_interval <= 10.
                or (args.max_polls is not None and args.max_polls < 1)
                or args.physical_confirmed or args.audio_file or args.person_id):
            parser.error('--live-observe-only requires a bridge origin and cannot take speaker or motion options')
        from beep_agent.live_life_loop import LiveLifeLoop, ReadOnlyBridge
        from beep_agent.live_producers import DEFAULT_HERMES_MODEL, live_producer_factories
        import time
        try:
            bridge = ReadOnlyBridge(args.bridge_url)
        except ValueError as exc:
            parser.error(str(exc))
        factories = live_producer_factories(hermes_strategy=args.hermes_strategy, gemini_strategy=args.gemini_strategy,
            gemini_er2_camera=args.gemini_er2_camera, gemini_er2_streaming=args.gemini_er2_streaming,
            hermes_model=args.hermes_model or DEFAULT_HERMES_MODEL,
            hermes_profile=args.hermes_profile, memory_file=args.memory_file)
        with LiveLifeLoop(args.output_root, bridge, no_cloud_vision=not (args.gemini_er2_camera or args.gemini_er2_streaming),
                          factories=factories) as loop:
            try:
                while True:
                    started = time.monotonic()
                    report = loop.poll()
                    print(json.dumps(report, sort_keys=True), flush=True)
                    if report['phase'] == 'hold_unverified':
                        raise SystemExit(1)
                    if args.max_polls is not None and report['polls'] >= args.max_polls:
                        break
                    time.sleep(max(0., args.poll_interval - (time.monotonic() - started)))
            except KeyboardInterrupt:
                pass  # Drop the observer only; never stop or resume a mission.
        return
    if args.supervised_wave:
        if (not args.bridge_url or args.memory_file is None or not args.physical_confirmed
                or not 0.1 <= args.gain <= 3.):
            parser.error('--supervised-wave needs --bridge-url, --memory-file, '
                         '--physical-confirmed and gain within 0.1..3')
        from uuid import uuid4
        from beep_agent.body import BridgeBodyAdapter
        from beep_agent.memory import SemanticMemory
        from beep_agent.supervised_wave import supervised_wave_cycle, SupervisedWaveError
        from scripts.run_social_voice import bridge_playback, edge_sonia, supplied_audio
        bank=SemanticMemory(args.memory_file)
        adapter=BridgeBodyAdapter(args.bridge_url, timeout_s=20.)
        synth=(lambda _: supplied_audio(args.audio_file)) if args.audio_file else (
               lambda text: edge_sonia(text,'en-GB-SoniaNeural'))
        play=lambda audio: bridge_playback(audio,args.gain,args.bridge_url)
        try:
            result=supervised_wave_cycle(adapter,bank,event_id='operator-'+uuid4().hex,
                physical_posture_confirmed=True,synthesize=synth,play=play,
                person_id=args.person_id)
        except SupervisedWaveError as exc:
            result={**exc.report,'error':str(exc),'no_cloud_vision':args.no_cloud_vision}
            args.output_root.mkdir(parents=True,exist_ok=True)
            (args.output_root/'supervised_wave_result.json').write_text(json.dumps(result,indent=2)+'\n')
            print(json.dumps(result,sort_keys=True))
            raise SystemExit(1) from exc
        result={**result,'no_cloud_vision':args.no_cloud_vision}
        args.output_root.mkdir(parents=True,exist_ok=True)
        (args.output_root/'supervised_wave_result.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,sort_keys=True))
        return
    # The CLI accepts local fixture JSON only; URLs cannot become I/O endpoints.
    if args.fixture.suffix != '.json' or not args.fixture.is_file():
        parser.error('fixture must be an existing local JSON file')
    events=json.loads(args.fixture.read_text())
    if not isinstance(events,list) or not 0<args.split_at<len(events):
        parser.error('fixture must be a list with a valid restart boundary')
    boot=events[0]['boot_id']
    runner=ShadowLifeLoop(args.output_root,session_id='offline-life-loop',boot_id=boot)
    trace=[runner.process(item) for item in events[:args.split_at]]
    runner=ShadowLifeLoop(args.output_root,boot_id=boot,restore=True)
    trace.extend(runner.process(item) for item in events[args.split_at:])
    if runner.http_paths or any(t['dispatch_performed'] or t['motor_authority'] for t in trace):
        raise RuntimeError('shadow-only invariant violated')
    summary={'mode':'synthetic_shadow_only','fixture':args.fixture.name,
        'no_cloud_vision':args.no_cloud_vision,
        'events':len(trace),'session_id':runner.session.session_id,
        'selected_goal':trace[-1]['selected_goal'],
        'selected_drive':trace[-1]['selected_drive'],
        'goal_revision':runner.session.strategy['goal_revision'],
        'policy_allowed':sum(1 for t in trace if t['policy_allowed']),
        'blocked_reasons':[t['blocked_reason'] for t in trace if t['blocked_reason']],
        'http_paths':runner.http_paths,'dispatch_performed':False,
        'checkpoint':str(runner.checkpoint),'trace':str(runner.journal),
        'restart_replayed':True}
    print(json.dumps(summary,sort_keys=True,indent=2))


if __name__=='__main__':main()
