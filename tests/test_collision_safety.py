import math
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from beep_bridge import beep_bridge as bridge


WALL_CONTACT = {
    "front": 0.127,
    "front_left": 0.128,
    "front_right": 0.157,
    "left": 0.192,
    "right": 1.125,
    "rear": 1.038,
}
FRONT_BLOCKED_REAR_CLEAR = dict(WALL_CONTACT, left=0.55, right=0.70, rear=1.038)


class CollisionSafetyTests(unittest.TestCase):
    def setUp(self):
        bridge._reset_motion_state_for_tests()

    def tearDown(self):
        bridge._reset_motion_state_for_tests()

    def test_guarded_turn_uses_a_primitive_timeout_reason(self):
        now = [0.0]
        clock = SimpleNamespace(time=lambda: 10_000.0 + now[0], monotonic=lambda: now[0],
                                sleep=lambda delay: now.__setitem__(0, now[0] + delay))
        status = {"scan_seen": True, "scan_age_s": 0.01,
                  "sectors": dict.fromkeys(("front", "front_left", "front_right", "left", "right", "rear"), 1.0),
                  "pose": {"yaw": 0.0}, "slam": {"usable": True, "pose_valid": True}}
        # A slow mocked vendor dispatch consumes the primitive budget. The
        # production turn and settling logic still run; no motor I/O occurs.
        with patch.object(bridge, "time", clock), \
                patch.object(bridge, "snapshot", return_value=status), \
                patch.object(bridge, "motor_send", side_effect=lambda *a, **k: clock.sleep(1.0)), \
                patch.object(bridge, "stop_burst"):
            turn = bridge.guarded_slam_turn(degrees=20, max_duration=1.0)
        self.assertFalse(turn["ok"])
        self.assertEqual(turn["reason"], "turn_timeout")

    def test_outer_deadline_uses_monotonic_time_and_does_not_eat_a_guard_trip(self):
        sectors = dict.fromkeys(("front", "front_left", "front_right", "left", "right", "rear"), 2.0)
        status = {"scan_seen": True, "scan_age_s": 0.01, "sectors": sectors,
                  "pose": {"yaw": 0.0}, "moving": False}
        for trip in (False, True):
            with self.subTest(guard_trip=trip):
                now = [0.0]
                clock = SimpleNamespace(time=lambda: 10_000.0 - now[0], monotonic=lambda: now[0],
                                        sleep=lambda delay: now.__setitem__(0, now[0] + delay))

                def last_window(*_):
                    # The last in-flight guard decides exactly at the outer deadline.
                    # A second call would expose reliance on the regressing wall clock.
                    if now[0] >= 5.0:
                        raise AssertionError("walk attempted another window after its deadline")
                    now[0] = 5.0
                    return {"ok": not trip, "elapsed_s": 0.5,
                            "reason": "obstacle_during_lidar_walk" if trip else "window_complete"}

                with patch.object(bridge, "time", clock), \
                        patch.object(bridge, "snapshot", return_value=status), \
                        patch.object(bridge, "pose_copy", return_value=status["pose"]), \
                        patch.object(bridge, "apply_navigation_course", return_value=("forward", True)), \
                        patch.object(bridge, "supervise_lidar_forward", side_effect=last_window), \
                        patch.object(bridge, "stop_burst", return_value=None):
                    walk = bridge.lidar_walk(max_duration=5, save=False)
                self.assertEqual(walk["ok"], not trip)
                self.assertGreaterEqual(walk["elapsed_s"], 5.0)
                if trip:
                    self.assertEqual(walk["cause"], "primitive_failed")
                    self.assertEqual(walk["primitive_reason"], "obstacle_during_lidar_walk")
                else:
                    self.assertEqual(walk["cause"], "deadline_reached")
                    self.assertEqual(walk["reason"], "max_duration")

    def test_room_scale_defaults_and_backpack_pose_are_not_boxed_in(self):
        self.assertEqual((bridge.HARD_CLEARANCE_M, bridge.FOOTPRINT_SIDE_M,
                          bridge.TURN_SWEEP_M, bridge.TURN_START_CLEARANCE_M,
                          bridge.FOOTPRINT_REAR_M, bridge.FOOTPRINT_DIAGONAL_M,
                          bridge.FOOTPRINT_FRONT_M, bridge.FORWARD_CORRIDOR_M,
                          bridge.SIDE_STEER_M, bridge.ROBOT_FOOTPRINT_RADIUS_M),
                         (0.20, 0.24, 0.28, 0.28, 0.28, 0.30, 0.38, 0.45, 0.36, 0.28))
        sectors = {"front": 0.634, "front_left": 0.532, "front_right": 2.169,
                   "left": 0.376, "right": 2.723, "rear": 1.644}
        self.assertEqual(bridge.choose_explore_action(sectors)[0], "forward")
        self.assertEqual(bridge.choose_fluent_steering(sectors), "curveright")
        status = {"scan_seen": True, "scan_age_s": 0.01, "sectors": sectors}
        lease = bridge.begin_motion("test", max_duration=5)
        try:
            with patch.object(bridge, "snapshot", return_value=status):
                bridge.app_packet_guard("forward", lease, lease.deadline)
        finally:
            bridge.end_motion(lease)

    def test_table_trace_pivots_away_before_front_left_shoulder_closes(self):
        # Recorded approach: front-left fell while the right-hand side stayed open.
        trace = ((.729, .741, .562), (.834, .551, .570),
                 (.769, .496, .602), (.616, .404, .399),
                 (.491, .312, .524), (.443, .285, .291),
                 (.443, .278, .289))
        for front, front_left, left in trace:
            sectors = {'front': front, 'front_left': front_left,
                       'front_right': 1.1, 'left': left, 'right': 1.8,
                       'rear': .75}
            action, _, why = bridge.choose_explore_action(sectors)
            if front_left >= .53:
                self.assertEqual(action, 'forward')
            else:
                reason = ('front_diagonal_recovery_right' if front_left < .30
                          else 'early_diagonal_avoidance_right')
                self.assertEqual((action, why), ('turnright', reason))
                self.assertTrue(bridge.motion_clearance_ok(action, sectors))
                self.assertFalse(bridge.can_continue_in_gait_curve(action, 'curveright', sectors))

    def test_early_diagonal_turn_is_symmetric_and_requires_opposite_room(self):
        clear = {'front': .80, 'front_left': .84, 'front_right': .51,
                 'left': 1.0, 'right': .60, 'rear': .70}
        self.assertEqual(bridge.choose_explore_action(clear)[0], 'turnleft')
        self.assertEqual(bridge.choose_explore_action(dict(clear, left=.30))[0], 'stop')

    def test_recovery_turn_has_distinct_start_and_in_motion_floors(self):
        sectors = {'front': .44, 'front_left': .278, 'front_right': 1.1,
                   'left': .289, 'right': 1.8, 'rear': .9}
        self.assertEqual(bridge.RECOVERY_TURN_START_M, .22)
        self.assertEqual(bridge.RECOVERY_TURN_SWEEP_M, .20)
        self.assertEqual(bridge.choose_explore_action(sectors)[0], 'turnright')
        self.assertTrue(bridge.motion_clearance_ok('turnright', sectors))
        self.assertFalse(bridge.motion_clearance_ok('turnright', dict(sectors, front_left=.199)))
        self.assertNotEqual(bridge.choose_explore_action(dict(sectors, front_left=.219))[0], 'turnright')

    def test_guarded_turn_aborts_only_below_recovery_sweep_floor(self):
        steps = iter((.278, .278, .199))
        sent = []
        stopped = []
        def sample():
            near = next(steps, .199)
            sectors = {'front': .44, 'front_left': near, 'front_right': 1.1,
                       'left': .289, 'right': 1.8, 'rear': .9}
            return {'scan_seen': True, 'scan_age_s': .01, 'sectors': sectors,
                    'pose': {'yaw': 0.0}, 'slam': {'usable': True, 'pose_valid': True}}
        with patch.object(bridge, 'snapshot', side_effect=sample), \
                patch.object(bridge, 'motor_send', side_effect=lambda action, step=None: sent.append(action)), \
                patch.object(bridge, 'stop_burst', side_effect=lambda n=3: stopped.append(n)), \
                patch.object(bridge.time, 'sleep', return_value=None):
            result = bridge.guarded_slam_turn(turn='right', degrees=20, max_duration=.5)
        self.assertEqual(sent, ['turnright'])
        self.assertEqual(stopped, [3])
        self.assertEqual(result['reason'], 'clearance_too_close:0.199')
        self.assertFalse(result['ok'])

    def test_turn_preserves_guard_scan_and_separate_settled_pose(self):
        now = [0.0]
        clock = SimpleNamespace(time=lambda: 10_000.0 + now[0], monotonic=lambda: now[0],
                                sleep=lambda delay: now.__setitem__(0, now[0] + delay))
        clear = dict.fromkeys(('front', 'front_left', 'front_right', 'left', 'right', 'rear'), 1.0)
        def sample(i, yaw, sectors, moving):
            return {'scan_seen': True, 'scan_age_s': .01, 'sectors': sectors, 'scan_count': i,
                    'robot_monotonic_s': now[0], 'moving': moving,
                    'pose': {'yaw': yaw, 'source': 'guarded_cartographer_slam',
                             'timestamp_quality': 'ros_tf_header', 'stamp_ros_ns': i},
                    'slam': {'usable': True, 'pose_valid': True}}
        stopped = [False]
        sent = [False]
        def status():
            if stopped[0]:
                return sample(13 + round(now[0]*100), 0.40, clear, False)
            if sent[0]:
                return sample(12, 0.21, {**clear, 'left': .11}, True)
            return sample(11, 0.0, clear, False)
        with patch.object(bridge, 'time', clock), \
                patch.object(bridge, 'snapshot', side_effect=status), \
                patch.object(bridge, 'motor_send', side_effect=lambda *a, **k: sent.__setitem__(0, True)), \
                patch.object(bridge, 'stop_burst', side_effect=lambda n: stopped.__setitem__(0, True)):
            result = bridge.guarded_slam_turn(degrees=20, max_duration=1)
        self.assertEqual(result['reason'], 'clearance_too_close:0.110')
        guard, = result['stop_provenance']
        self.assertEqual((guard['scan_id'], guard['sectors']['left']), (12, .11))
        self.assertEqual((guard['stop_decision_yaw'], guard['settled_yaw']), (.21, .40))
        self.assertEqual(guard['pose']['timestamp_quality'], 'ros_tf_header')
        self.assertEqual(guard['pose']['stamp_ros_ns'], 12)
        self.assertIsNone(guard['scan'])  # Do not backfill a missing exact beam frame.
        self.assertIsNone(guard['timing']['pre_write_s'])
        self.assertIsNone(guard['timing']['stop_first_attempt_s'])  # The STOP transport was mocked.

    def test_live_walk_stops_curve_before_early_in_place_pivot(self):
        initial = {'front': .729, 'front_left': .741, 'front_right': 1.179,
                   'left': .562, 'right': 1.78, 'rear': .75}
        tight = dict(initial, front=.769, front_left=.496, left=.602)
        phase = [0]
        calls = []
        def status():
            return {'scan_seen': True, 'scan_age_s': .01, 'scan_count': 10,
                    'sectors': initial if phase[0] == 0 else tight,
                    'moving': phase[0] == 0, 'pose': {'yaw': 0.0},
                    'slam': {'usable': True, 'pose_valid': True,
                             'pose_age_s': .01, 'map_age_s': .01}}
        def supervise(*args, **kwargs):
            phase[0] = 1
            return {'ok': True, 'reason': 'window_complete', 'elapsed_s': .5}
        def turn(**kwargs):
            calls.append(('turn', kwargs['turn']))
            return {'ok': False, 'reason': 'clearance_too_close:0.199', 'elapsed_s': .01}
        with patch.object(bridge, 'snapshot', side_effect=status), \
                patch.object(bridge, 'apply_navigation_course', side_effect=lambda *a: (calls.append(('curve', 'right')) or ('curveright', True))), \
                patch.object(bridge, 'supervise_lidar_motion', side_effect=supervise), \
                patch.object(bridge, 'guarded_slam_turn', side_effect=turn), \
                patch.object(bridge, 'stop_burst', side_effect=lambda n=3: calls.append(('stop', n))), \
                patch.object(bridge.time, 'sleep', return_value=None):
            result = bridge.lidar_walk(max_duration=5, save=False)
        self.assertEqual(result['reason'], 'clearance_too_close:0.199')
        self.assertEqual(calls[:3], [('curve', 'right'), ('stop', 2), ('turn', 'right')])
        self.assertEqual([x['action'] for x in result['trace'][:2]], ['curveright', 'turnright'])

    def test_yield_wait_on_sudden_obstacle_resumes_without_escape_budget(self):
        clear = {'front': 1.2, 'front_left': 1.1, 'front_right': 1.2,
                 'left': .7, 'right': .7, 'rear': 1.1}
        blocked = dict(clear, front=.5)
        phase = [0]
        clock = [0.0]
        calls = []
        def status():
            return {'scan_seen': True, 'scan_age_s': .01, 'scan_count': 10,
                    'sectors': blocked if phase[0] == 1 else clear,
                    'moving': False, 'pose': {'x': 0., 'y': 0., 'yaw': 0.},
                    'slam': {'usable': True, 'pose_valid': True,
                             'pose_age_s': .01, 'map_age_s': .01}}
        def supervise(*args, **kwargs):
            if phase[0] == 0:
                phase[0] = 1
                return {'ok': True, 'reason': 'window_complete', 'elapsed_s': .5}
            return {'ok': False, 'reason': 'test_done', 'elapsed_s': .1}
        def sleep(dt):
            clock[0] += dt
            if clock[0] >= .3:
                phase[0] = 2
        with patch.object(bridge, 'snapshot', side_effect=status), \
                patch.object(bridge, 'apply_navigation_course', side_effect=lambda *a: (calls.append('forward') or ('forward', True))), \
                patch.object(bridge, 'supervise_lidar_forward', side_effect=supervise), \
                patch.object(bridge, 'stop_burst', side_effect=lambda n=3: calls.append('stop')), \
                patch.object(bridge.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(bridge.time, 'sleep', side_effect=sleep):
            result = bridge.lidar_walk(max_duration=5, save=False)
        self.assertEqual(result['reason'], 'test_done')
        self.assertEqual([x['action'] for x in result['trace'] if x['action'] == 'yield_wait'], ['yield_wait'])
        self.assertEqual(calls[:3], ['forward', 'stop', 'forward'])
        self.assertLess(clock[0], 2.5)

    def test_persistent_sudden_obstacle_yields_then_guarded_backoff(self):
        clear = {'front': 1.2, 'front_left': 1.1, 'front_right': 1.2,
                 'left': .7, 'right': .7, 'rear': 1.1}
        blocked = dict(clear, front=.5, front_left=.5)
        phase = [0]
        clock = [0.0]
        with patch.object(bridge, 'snapshot', side_effect=lambda: {
                'scan_seen': True, 'scan_age_s': .01, 'scan_count': 10,
                'sectors': clear if phase[0] == 0 else blocked,
                'moving': False, 'pose': {'x': 0., 'y': 0., 'yaw': 0.},
                'slam': {'usable': True, 'pose_valid': True,
                         'pose_age_s': .01, 'map_age_s': .01}}), \
                patch.object(bridge, 'apply_navigation_course', return_value=('forward', True)), \
                patch.object(bridge, 'supervise_lidar_forward', side_effect=lambda *a, **k: (
                    phase.__setitem__(0, 1) or {'ok': True, 'reason': 'window_complete', 'elapsed_s': .5})), \
                patch.object(bridge, 'continuous_reverse_escape', return_value={
                    'ok': False, 'reason': 'reverse_clearance_gain_not_reached', 'elapsed_s': .4}) as reverse, \
                patch.object(bridge, 'stop_burst'), \
                patch.object(bridge.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(bridge.time, 'sleep', side_effect=lambda dt: clock.__setitem__(0, clock[0] + dt)):
            result = bridge.lidar_walk(max_duration=5, save=False)
        self.assertEqual([x['action'] for x in result['trace'][:3]],
                         ['forward', 'yield_wait', 'back'])
        self.assertGreaterEqual(clock[0], 2.5)
        reverse.assert_called_once()
        self.assertNotEqual(result['reason'], 'escape_attempt_limit')

    def test_reverse_front_proximity_floor_and_two_distinct_loss_scans(self):
        baseline = {"front": 0.95, "front_left": 0.75, "front_right": 0.92,
                    "left": 0.6, "right": 0.6, "rear": 0.8}
        def state(count, front, front_left):
            return {"scan_seen": True, "scan_age_s": 0.01,
                    "scan_count": count, "slam": {"usable": True},
                    "pose": {"yaw": 0.0},
                    "sectors": dict(baseline, front=front, front_left=front_left)}
        with patch.object(bridge, "snapshot", return_value=state(1, 0.85, 0.379)):
            result = bridge.supervise_lidar_motion("back", 0.3, baseline_sectors=baseline,
                                                   baseline_pose={"yaw": 0.0})
        self.assertEqual(result["reason"], "front_clearance_worsening_during_backoff")
        samples = [state(1, 0.64, 0.62), state(1, 0.64, 0.62), state(2, 0.64, 0.62)]
        with patch.object(bridge, "snapshot", side_effect=samples):
            result = bridge.supervise_lidar_motion("back", 0.4, baseline_sectors=baseline,
                                                   baseline_pose={"yaw": 0.0})
        self.assertEqual(result["reason"], "front_clearance_worsening_during_backoff")
        stable = state(3, 0.88, 0.70)
        with patch.object(bridge, "snapshot", return_value=stable):
            result = bridge.supervise_lidar_motion("back", 0.01, baseline_sectors=baseline,
                                                   baseline_pose={"yaw": 0.0})
        self.assertEqual(result["reason"], "window_complete")

    def test_recorded_wall_contact_stops_instead_of_strafing_or_scraping(self):
        action, duration, reason = bridge.choose_explore_action(WALL_CONTACT)
        self.assertEqual((action, duration), ("stop", 0.0))
        self.assertEqual(reason, "footprint_boxed_in_stop")

    def test_front_obstacle_backs_away_only_with_full_side_and_rear_clearance(self):
        action, duration, reason = bridge.choose_explore_action(FRONT_BLOCKED_REAR_CLEAR)
        self.assertEqual(action, "back")
        self.assertEqual(duration, bridge.REVERSE_ESCAPE_MAX_S)
        self.assertEqual(reason, "open_rear_backup_before_pivot")

    def test_recorded_living_room_open_rear_backs_before_any_pivot(self):
        # Retry trace at the first ineffective right pivot, with a clear rear.
        scene = {'front': .742, 'front_left': .514, 'front_right': .715,
                 'left': .537, 'right': 1.177, 'rear': 1.65}
        self.assertEqual(bridge.choose_explore_action(scene)[0], 'back')
        self.assertEqual(bridge.choose_explore_action(
            scene, allow_open_rear_backup=False)[0], 'turnright')
        for blocked in (dict(scene, rear=.279), dict(scene, left=.239),
                        dict(scene, right=.239), dict(scene, rear=None)):
            self.assertNotEqual(bridge.choose_explore_action(blocked)[0], 'back')

    def test_incomplete_reverse_handoff_turns_before_forward_reapproach(self):
        # 0.22.18 live run: a partial backup gained ~0.07 m, below the required
        # gain, then the planner's newly clear forward result erased its turn.
        before = {'front': .499, 'front_left': .510, 'front_right': .597,
                  'left': 1.048, 'right': .570, 'rear': 1.535}
        after = {'front': .570, 'front_left': .582, 'front_right': .643,
                 'left': 1.096, 'right': .578, 'rear': 1.476}
        phase = [0]
        def status():
            return {'moving': False, 'scan_seen': True, 'scan_age_s': .01,
                    'scan_count': 10, 'sectors': after if phase[0] else before,
                    'pose': {'x': 0., 'y': 0., 'yaw': 0.},
                    'slam': {'usable': True, 'pose_valid': True,
                             'pose_age_s': .01, 'map_age_s': .01}}
        def incomplete_reverse(*args):
            phase[0] = 1
            return {'ok': False, 'reason': 'reverse_clearance_gain_not_reached',
                    'elapsed_s': 1.2}
        decisions = [('back', 1.2, 'open_rear_backup_before_pivot'),
                     ('forward', .5, 'full_body_corridor_clear'),
                     ('stop', 0., 'fixture_done')]
        with patch.object(bridge, 'snapshot', side_effect=status), \
                patch.object(bridge, 'choose_explore_action', side_effect=decisions), \
                patch.object(bridge, 'continuous_reverse_escape', side_effect=incomplete_reverse) as reverse, \
                patch.object(bridge, 'guarded_slam_turn', return_value={
                    'ok': True, 'reason': 'target_reached:20deg', 'elapsed_s': 1.0}) as turn, \
                patch.object(bridge, 'supervise_lidar_forward') as forward, \
                patch.object(bridge, 'stop_burst'):
            result = bridge.lidar_walk(max_duration=10, save=False)
        self.assertEqual(result['reason'], 'fixture_done')
        self.assertEqual([x['action'] for x in result['trace']],
                         ['back', 'stop_reassess', 'turnleft', 'stop'])
        self.assertEqual(turn.call_args.kwargs['turn'], 'left')
        reverse.assert_called_once()
        forward.assert_not_called()

    def test_reverse_packet_rejects_close_rear_or_side(self):
        scene = {'front': .742, 'front_left': .514, 'front_right': .715,
                 'left': .537, 'right': 1.177, 'rear': 1.65}
        lease = bridge.begin_motion('test', max_duration=5)
        try:
            for sec, allowed in ((scene, True), (dict(scene, rear=.279), False),
                                 (dict(scene, left=.239), False),
                                 (dict(scene, right=.239), False)):
                with patch.object(bridge, 'snapshot', return_value={
                        'scan_seen': True, 'scan_age_s': .01, 'sectors': sec,
                        'slam': {'usable': True}}):
                    if allowed:
                        bridge.app_packet_guard('back', lease, lease.deadline)
                    else:
                        with self.assertRaises(bridge.AppPacketCollisionVeto):
                            bridge.app_packet_guard('back', lease, lease.deadline)
        finally:
            bridge.end_motion(lease)

    def test_sudden_blockage_requires_clear_prior_forward_corridor(self):
        clear = {'front': 1.2, 'front_left': 1.1, 'front_right': 1.2,
                 'left': .7, 'right': .7, 'rear': 1.1}
        blocked = dict(clear, front=.50)
        self.assertTrue(bridge.sudden_forward_blockage(clear, blocked))
        self.assertFalse(bridge.sudden_forward_blockage(dict(clear, front=.4), blocked))
        self.assertFalse(bridge.sudden_forward_blockage(clear, dict(clear, front=.96)))
        self.assertFalse(bridge.sudden_forward_blockage(clear, dict(blocked, rear=None)))

    def test_forward_reset_requires_measured_translation_not_just_ok_receipt(self):
        good = {'ok': True, 'elapsed_s': .5}
        a = {'x': 0., 'y': 0., 'yaw': 0.}
        self.assertFalse(bridge.clean_forward_progress(a, a, good))
        self.assertFalse(bridge.clean_forward_progress(a, {'x': .02, 'y': 0., 'yaw': 0.}, good))
        self.assertTrue(bridge.clean_forward_progress(a, {'x': .045, 'y': 0., 'yaw': 0.}, good))
        self.assertFalse(bridge.clean_forward_progress(a, {'x': 0., 'y': .045, 'yaw': 0.}, good))
        self.assertFalse(bridge.clean_forward_progress(a, {'x': -.045, 'y': 0., 'yaw': 0.}, good))
        self.assertFalse(bridge.clean_forward_progress(a, {'x': .045, 'y': 0., 'yaw': 0.4}, good))
        self.assertFalse(bridge.clean_forward_progress(a, {'x': .045, 'y': 0., 'yaw': 0.},
                                                       {'ok': False, 'elapsed_s': .5}))
        self.assertFalse(bridge.clean_forward_progress(a, {'x': .045, 'y': 0., 'yaw': 0.},
                                                       {'ok': True, 'elapsed_s': .1}))

    def test_clean_forward_window_resets_only_consecutive_escape_budget(self):
        scene = {'front': .7, 'front_left': .5, 'front_right': .9,
                 'left': .6, 'right': 1.2, 'rear': .8}
        position = {'x': 0., 'y': 0., 'yaw': 0.}
        choices = [('turnright', .3, 'recovery')] * 3 + [
            ('forward', .5, 'clear_corridor')] + [
            ('turnright', .3, 'recovery')] * 3 + [('stop', 0., 'fixture_done')]
        def status():
            return {'scan_seen': True, 'scan_age_s': .01, 'scan_count': 10,
                    'sectors': scene, 'moving': False, 'pose': dict(position),
                    'slam': {'usable': True, 'pose_valid': True,
                             'pose_age_s': .01, 'map_age_s': .01}}
        def turn(**kwargs):
            position['yaw'] -= .2
            return {'ok': True, 'reason': 'target_reached', 'elapsed_s': .5}
        def forward(*args, **kwargs):
            position['x'] += .05 * math.cos(position['yaw'])
            position['y'] += .05 * math.sin(position['yaw'])
            return {'ok': True, 'reason': 'window_complete', 'elapsed_s': .5}
        with patch.object(bridge, 'snapshot', side_effect=status), \
                patch.object(bridge, 'choose_explore_action', side_effect=choices), \
                patch.object(bridge, 'pose_copy', side_effect=lambda: dict(position)), \
                patch.object(bridge, 'guarded_slam_turn', side_effect=turn), \
                patch.object(bridge, 'apply_navigation_course', return_value=('forward', True)), \
                patch.object(bridge, 'choose_fluent_steering', return_value='forward'), \
                patch.object(bridge, 'supervise_lidar_forward', side_effect=forward), \
                patch.object(bridge, 'stop_burst'):
            result = bridge.lidar_walk(max_duration=30, save=False)
        self.assertEqual(result['reason'], 'fixture_done')
        self.assertEqual([x['action'] for x in result['trace']],
                         ['turnright'] * 3 + ['forward'] + ['turnright'] * 3 + ['stop'])
        self.assertNotEqual(result['reason'], 'escape_attempt_limit')

    def test_committed_pivot_does_not_flip_or_back_up_mid_turn(self):
        scene = {'front': .742, 'front_left': .514, 'front_right': .715,
                 'left': .537, 'right': 1.177, 'rear': 1.65}
        status = {'scan_seen': True, 'scan_age_s': .01, 'sectors': scene,
                  'moving': False, 'pose': {'yaw': 0.},
                  'slam': {'usable': True, 'pose_valid': True}}
        choices = [('turnright', .3, 'early_diagonal_avoidance_right'),
                   ('back', .5, 'open_rear_backup_before_pivot'),
                   ('stop', 0., 'fixture_done')]
        with patch.object(bridge, 'snapshot', return_value=status), \
                patch.object(bridge, 'choose_explore_action', side_effect=choices), \
                patch.object(bridge, 'guarded_slam_turn', return_value={
                    'ok': True, 'reason': 'target_reached', 'elapsed_s': .5}) as turn, \
                patch.object(bridge, 'continuous_reverse_escape') as reverse, \
                patch.object(bridge, 'stop_burst'):
            result = bridge.lidar_walk(max_duration=10, save=False)
        self.assertEqual(result['reason'], 'fixture_done')
        self.assertEqual([x['action'] for x in result['trace']],
                         ['turnright', 'turnright', 'stop'])
        self.assertEqual([c.kwargs['turn'] for c in turn.call_args_list],
                         ['right', 'right'])
        reverse.assert_not_called()

    def test_every_required_sector_fails_closed_when_missing_or_invalid(self):
        clear = {
            "front": 1.2, "front_left": 0.8, "front_right": 0.8,
            "left": 0.7, "right": 0.7, "rear": 0.7,
        }
        for name in clear:
            with self.subTest(sector=name):
                incomplete = dict(clear)
                incomplete.pop(name)
                self.assertEqual(
                    bridge.choose_explore_action(incomplete),
                    ("stop", 0.0, "lidar_sector_missing_or_invalid"),
                )
        for invalid in (None, 0.0, -1.0, float("nan"), "not-a-range"):
            with self.subTest(invalid=invalid):
                self.assertEqual(bridge.choose_explore_action(dict(clear, front=invalid))[0], "stop")

    def test_boxed_in_state_stops_instead_of_guessing(self):
        sectors = dict(WALL_CONTACT, rear=0.30, right=0.31)
        action, duration, reason = bridge.choose_explore_action(sectors)
        self.assertEqual((action, duration), ("stop", 0.0))
        self.assertEqual(reason, "footprint_boxed_in_stop")

    def test_side_footprint_breach_stops_even_when_lidar_centerline_is_open(self):
        sectors = {
            "front": 1.2, "front_left": 0.8, "front_right": 0.8,
            "left": 0.23, "right": 1.0, "rear": 1.0,
        }
        action, duration, reason = bridge.choose_explore_action(sectors)
        self.assertEqual((action, duration), ("stop", 0.0))
        self.assertEqual(reason, "side_footprint_breach_stop")

    def test_forward_requires_conservative_full_body_corridor(self):
        clear = {
            "front": 1.2, "front_left": 0.8, "front_right": 0.8,
            "left": 0.7, "right": 0.7, "rear": 0.7,
        }
        self.assertEqual(bridge.choose_explore_action(clear)[0], "forward")
        self.assertEqual(bridge.choose_explore_action(dict(clear, front_left=0.27))[0], "turnright")

    def test_backoff_progress_requires_real_front_clearance_gain(self):
        stalled = dict(FRONT_BLOCKED_REAR_CLEAR, front=0.13, front_left=0.13)
        improved = dict(FRONT_BLOCKED_REAR_CLEAR, front=0.24, front_left=0.24, front_right=0.24)
        self.assertFalse(bridge.escape_made_progress("back", FRONT_BLOCKED_REAR_CLEAR, stalled))
        self.assertTrue(bridge.escape_made_progress("back", FRONT_BLOCKED_REAR_CLEAR, improved))
        self.assertGreaterEqual(bridge.ESCAPE_CLEARANCE_GAIN_M, 0.08)

    def test_turn_progress_requires_heading_change_and_safe_sweep(self):
        sectors = {
            "front": 0.56, "front_left": 0.48, "front_right": 0.52,
            "left": 0.48, "right": 0.72, "rear": 0.60,
        }
        before_pose = {"yaw": 0.0}
        self.assertFalse(bridge.escape_made_progress(
            "turnright", sectors, sectors, before_pose, {"yaw": -0.05}
        ))
        self.assertTrue(bridge.escape_made_progress(
            "turnright", sectors, sectors, before_pose, {"yaw": -math.radians(18)}
        ))
        self.assertFalse(bridge.escape_made_progress(
            "turnright", sectors, dict(sectors, front_left=0.20),
            before_pose, {"yaw": -math.radians(18)}
        ))

    def test_sweep_clear_in_former_turn_deadband_can_start_turn(self):
        marginal = {
            "front": 0.43, "front_left": 0.65, "front_right": 0.46,
            "left": 0.58, "right": 0.43, "rear": 0.8,
        }
        self.assertEqual(bridge.TURN_START_CLEARANCE_M, bridge.TURN_SWEEP_M)
        action, _, reason = bridge.choose_explore_action(marginal)
        self.assertEqual((action, reason), ("turnleft", "footprint_sweep_left"))

    def test_backoff_only_when_turn_sweep_is_actually_blocked(self):
        blocked = {"front": 0.43, "front_left": 0.65, "front_right": 0.46,
                   "left": 0.58, "right": 0.27, "rear": 1.0}
        self.assertEqual(bridge.choose_explore_action(blocked),
                         ("back", bridge.REVERSE_ESCAPE_MAX_S, "turn_sweep_blocked_backoff"))

    def test_front_breach_in_former_start_margin_band_turns(self):
        marginal = {"front": 0.44, "front_left": 0.48, "front_right": 0.49,
                    "left": 0.58, "right": 0.47, "rear": 0.8}
        self.assertEqual(bridge.choose_explore_action(marginal)[0], "turnleft")

    def test_exact_sweep_floor_can_start_turn_but_below_floor_backs_off(self):
        marginal = {"front": 0.43, "front_left": 0.65, "front_right": 0.50,
                    "left": 0.70, "right": bridge.TURN_SWEEP_M, "rear": 1.0}
        self.assertEqual(bridge.choose_explore_action(marginal)[0], "turnleft")
        blocked = dict(marginal, right=bridge.TURN_SWEEP_M - 0.001)
        self.assertEqual(bridge.choose_explore_action(blocked)[0], "back")

    def test_front_breach_prefers_guarded_turn_when_full_start_margin_exists(self):
        recoverable = {
            "front": 0.37, "front_left": 0.54, "front_right": 0.51,
            "left": 0.62, "right": 0.55, "rear": 0.8,
        }
        action, _, reason = bridge.choose_explore_action(recoverable)
        self.assertEqual(action, "turnleft")
        self.assertEqual(reason, "front_breach_sweep_left")


    def test_front_breach_uses_bounded_right_shift_to_open_turn_margin(self):
        constrained_left = {
            "front": 0.38, "front_left": 0.29, "front_right": 0.49,
            "left": 0.21, "right": 0.57, "rear": 1.0,
        }
        action, duration, reason = bridge.choose_explore_action(constrained_left)
        self.assertEqual((action, duration, reason),
                         ("right", 0.35, "bounded_lateral_turn_setup"))
        self.assertEqual(bridge.explore_step_for(action), 5)

    def test_bounded_right_shift_requires_measured_left_clearance_gain(self):
        before = {
            "front": 0.38, "front_left": 0.29, "front_right": 0.49,
            "left": 0.27, "right": 0.57, "rear": 1.0,
        }
        improved = dict(before, left=0.422, right=0.55)
        stalled = dict(before, left=0.274, right=0.55)
        self.assertTrue(bridge.escape_made_progress("right", before, improved))
        self.assertFalse(bridge.escape_made_progress("right", before, stalled))

    def test_guarded_turn_progress_window_fails_stalled_motion(self):
        self.assertFalse(bridge.turn_window_stalled(0.50, math.radians(0.0)))
        self.assertTrue(bridge.turn_window_stalled(0.75, math.radians(4.0)))
        self.assertFalse(bridge.turn_window_stalled(0.75, math.radians(12.0)))

    def test_local_exploration_keeps_one_direction_without_front_range_gain(self):
        state = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "moving": False,
            "sectors": {
                "front": 0.43, "front_left": 0.65, "front_right": 0.46,
                "left": 0.58, "right": 0.50, "rear": 0.7,
            },
            "pose": {"yaw": 0.0},
            "slam": {"usable": True, "pose_valid": True},
        }
        guarded_result = {"ok": True, "reason": "target_reached:20.0deg", "elapsed_s": 0.8}
        with patch.object(bridge, "snapshot", return_value=state), \
                patch.object(bridge, "guarded_slam_turn", return_value=guarded_result) as turn, \
                patch.object(bridge, "motor_send") as motor, \
                patch.object(bridge, "stop_burst"):
            result = bridge.lidar_walk(max_duration=1.2, save=False)
        self.assertEqual(result["reason"], "repeated_escape_action_stop")
        self.assertEqual(turn.call_count, 3)
        turns = [call.kwargs["turn"] for call in turn.call_args_list]
        self.assertEqual(turns, ["left", "left", "left"])
        for call in turn.call_args_list:
            kwargs = call.kwargs
            self.assertEqual((kwargs["degrees"], kwargs["step"]), (20.0, 30))
            self.assertGreaterEqual(kwargs["max_duration"], 1.0)
            self.assertLessEqual(kwargs["max_duration"], 1.2)
        motor.assert_not_called()

    def test_wrong_direction_turn_stops_instead_of_alternating(self):
        sectors = {"front": .43, "front_left": .60, "front_right": .55,
                   "left": .65, "right": .60, "rear": .80}
        def status():
            return {"scan_seen": True, "scan_age_s": .01, "moving": False,
                    "fall_suspected": False, "sectors": dict(sectors),
                    "pose": {"yaw": 0.0},
                    "slam": {"usable": True, "pose_valid": True,
                             "pose_age_s": .01, "map_age_s": .01}}
        outcomes = [{"ok": False, "reason": "wrong_direction:-16.0deg", "elapsed_s": .4},
                    {"ok": True, "reason": "target_reached:20.0deg", "elapsed_s": .7}]
        def guarded(**kwargs):
            result = outcomes.pop(0)
            if result["ok"]:
                sectors["front"] = .60
                sectors["front_left"] = .67
                sectors["front_right"] = .68
            return result
        decisions = [("turnleft", .3, "test_turn"),
                     ("turnleft", .3, "planner_repeats"),
                     ("forward", .5, "corridor_clear"),
                     ("stop", 0., "test_done")]
        with patch.object(bridge, "snapshot", side_effect=status), \
                patch.object(bridge, "choose_explore_action", side_effect=decisions), \
                patch.object(bridge, "guarded_slam_turn", side_effect=guarded) as turn, \
                patch.object(bridge, "pose_copy", return_value={"yaw": 0.0}), \
                patch.object(bridge, "apply_navigation_course", return_value=("forward", True)), \
                patch.object(bridge, "supervise_lidar_forward", return_value={
                    "ok": True, "reason": "window_complete", "elapsed_s": .5}), \
                patch.object(bridge, "stop_burst") as stop, \
                patch.object(bridge.time, "sleep", return_value=None):
            result = bridge.lidar_walk(max_duration=5, save=False)
        self.assertEqual(result["reason"], "wrong_direction:-16.0deg")
        self.assertEqual([c.kwargs["turn"] for c in turn.call_args_list], ["left"])
        self.assertEqual([x["action"] for x in result["trace"]], ["turnleft"])
        self.assertGreaterEqual(stop.call_count, 1)

    def test_curve_continuation_does_not_override_guarded_turn(self):
        clear = {"front": 0.8, "front_left": 0.7, "front_right": 0.7,
                 "left": 0.7, "right": 0.8, "rear": 0.8}
        self.assertTrue(bridge.can_continue_in_gait_curve("forward", "curveright", clear))
        near = dict(clear, front=0.374, front_right=0.5)
        action, _, _ = bridge.choose_explore_action(near)
        self.assertEqual(action, "turnright")
        self.assertFalse(bridge.can_continue_in_gait_curve(action, "curveright", near))
        self.assertFalse(bridge.can_continue_in_gait_curve("forward", "curveright", near))
        self.assertFalse(bridge.can_continue_in_gait_curve("back", "curveright", clear))

    def test_packet_veto_replans_into_reverse_without_cancelling_walk(self):
        clear = {"front": 0.95, "front_left": 0.8, "front_right": 0.8,
                 "left": 0.7, "right": 0.7, "rear": 0.9}
        blocked = dict(clear, front=0.27)
        opened = dict(clear, front=0.68)
        def status(sectors, scan_seen=True):
            return {"scan_seen": scan_seen, "scan_age_s": 0.01,
                    "scan_count": 4, "sectors": sectors, "pose": {"yaw": 0.0},
                    "slam": {"usable": True, "pose_valid": True,
                             "pose_age_s": 0.01, "map_age_s": 0.01}}
        veto = bridge.AppPacketCollisionVeto("forward", blocked, 4)
        with patch.object(bridge, "snapshot", side_effect=[
                status(clear), status(clear), status(blocked), status(blocked),
                status(opened), status(opened, scan_seen=False), status(opened)]), \
                patch.object(bridge, "apply_navigation_course", side_effect=veto), \
                patch.object(bridge, "continuous_reverse_escape", return_value={
                    "ok": True, "reason": "reverse_clearance_gain_reached", "elapsed_s": 0.5}) as reverse, \
                patch.object(bridge, "pose_copy", return_value={"yaw": 0.0}), \
                patch.object(bridge, "stop_burst") as stop, \
                patch.object(bridge.time, "sleep"):
            result = bridge.lidar_walk(max_duration=5, save=False)
        self.assertEqual(result["reason"], "scan_stale_or_missing")
        self.assertEqual(result["trace"][0]["why"], "app_packet_collision_veto")
        self.assertEqual(result["trace"][1]["action"], "back")
        reverse.assert_called_once()
        self.assertGreaterEqual(stop.call_count, 1)

    def test_lateral_right_packet_fence_matches_supervised_room_scale_envelope(self):
        # The live 0.22.9 veto had left=0.279, below TURN_SWEEP_M=0.28
        # but above SIDE_M=0.24; only an in-place turn needs the full sweep.
        sec = {"front": 1.682, "front_left": 0.292, "front_right": 1.625,
               "left": 0.279, "right": 1.631, "rear": 1.322}
        lease = bridge.begin_motion("test", max_duration=5)
        try:
            def check(action, values):
                status = {"scan_seen": True, "scan_age_s": 0.01,
                          "scan_count": 866, "sectors": values, "slam": {"usable": True}}
                with patch.object(bridge, "snapshot", return_value=status):
                    bridge.app_packet_guard(action, lease, lease.deadline)
            check("right", sec)
            check("right", dict(sec, left=0.200, right=0.50))
            check("right", dict(sec, left=0.279, right=0.50))
            check("right", dict(sec, left=0.279, right=0.24))
            for breached in (dict(sec, left=0.199), dict(sec, front_left=0.279),
                             dict(sec, right=0.239), dict(sec, rear=0.279)):
                with self.assertRaises(bridge.AppPacketCollisionVeto):
                    check("right", breached)
            # The opposite shift uses the exact symmetric destination/away floors.
            check("left", dict(sec, left=0.24, right=0.20))
            for breached in (dict(sec, left=0.239), dict(sec, left=0.50, right=0.199)):
                with self.assertRaises(bridge.AppPacketCollisionVeto):
                    check("left", breached)
            check("turnright", sec)  # Recovery pivot, but a forward curve still needs 0.28 m.
            with self.assertRaises(bridge.AppPacketCollisionVeto):
                check("curveright", sec)
            with self.assertRaises(bridge.AppPacketCollisionVeto):
                check("turnright", dict(sec, left=0.199))
        finally:
            bridge.end_motion(lease)

    def test_planner_actions_share_packet_admission_on_same_scan(self):
        clear = {"front": 0.60, "front_left": 0.50, "front_right": 0.55,
                 "left": 0.60, "right": 0.70, "rear": 0.90}
        cases = [clear,
                 dict(clear, front=0.37), dict(clear, front=0.44),
                 dict(clear, front_left=0.29, left=0.205, right=0.50),
                 dict(clear, front_left=0.27),
                 dict(clear, right=0.279),
                 dict(clear, right=0.23),
                 dict(clear, rear=0.27)]
        lease = bridge.begin_motion("test", max_duration=5)
        try:
            for sec in cases:
                action, _, _ = bridge.choose_explore_action(sec)
                if action == "stop":
                    continue
                with self.subTest(action=action, sec=sec), patch.object(
                        bridge, "snapshot", return_value={
                            "scan_seen": True, "scan_age_s": 0.01,
                            "sectors": sec, "slam": {"usable": True}}):
                    self.assertTrue(bridge.motion_clearance_ok(action, sec))
                    bridge.app_packet_guard(action, lease, lease.deadline)
        finally:
            bridge.end_motion(lease)

    def test_packet_guard_preserves_rear_side_and_turn_envelope(self):
        clear = {"front": 0.3, "front_left": 0.2, "front_right": 0.2,
                 "left": 0.7, "right": 0.7, "rear": 0.9}
        status = {"scan_seen": True, "scan_age_s": 0.01,
                  "scan_count": 6, "sectors": clear, "slam": {"usable": True}}
        lease = bridge.begin_motion("test", max_duration=5)
        try:
            with patch.object(bridge, "snapshot", return_value=status):
                bridge.app_packet_guard("back", lease, lease.deadline)
                bridge.app_packet_guard("turnleft", lease, lease.deadline)
            with patch.object(bridge, "snapshot", return_value=dict(status,
                    sectors=dict(clear, front_left=0.199))):
                with self.assertRaises(bridge.AppPacketCollisionVeto):
                    bridge.app_packet_guard("turnleft", lease, lease.deadline)
            # A close front is not a reverse veto, but a rear breach is.
            with patch.object(bridge, "snapshot", return_value=dict(status,
                    sectors=dict(clear, rear=0.27))):
                with self.assertRaises(bridge.AppPacketCollisionVeto):
                    bridge.app_packet_guard("back", lease, lease.deadline)
        finally:
            bridge.end_motion(lease)

    def test_prewrite_packet_veto_preserves_lease_but_partial_write_cancels(self):
        clear = {"front": 0.62, "front_left": 0.8, "front_right": 0.8,
                 "left": 0.7, "right": 0.7, "rear": 0.9}
        packet = bridge.pkt(0x11, [0, 100])
        lease = bridge.begin_motion("test", max_duration=5)
        try:
            with patch.object(bridge, "app_packet_guard", side_effect=
                    bridge.AppPacketCollisionVeto("forward", clear, 7)):
                with self.assertRaises(bridge.AppPacketCollisionVeto):
                    bridge.app_transaction("forward", [(packet, 0)])
            self.assertFalse(lease.cancel_event.is_set())
            socket = MagicMock()
            socket.__enter__.return_value = socket
            socket.recv.return_value = b""
            socket.send.return_value = len(packet)
            veto = bridge.AppPacketCollisionVeto("forward", clear, 8)
            with patch.object(bridge.socket, "create_connection", return_value=socket), \
                    patch.object(bridge, "app_packet_guard", side_effect=[None, None, None, None, veto]):
                with self.assertRaises(bridge.AppPacketCollisionVeto) as caught:
                    bridge.app_transaction("forward", [(packet, 0)])
            self.assertEqual(caught.exception.sent_bytes, len(packet))
            self.assertTrue(lease.cancel_event.is_set())
            socket.send.assert_called_once_with(packet)
        finally:
            bridge.end_motion(lease)

    def test_legacy_forward_endpoint_delegates_to_six_sector_guard(self):
        guarded = {"ok": False, "reason": "footprint_clearance_rejected_before_start"}
        with patch.object(bridge, "forward_continuous_until", return_value=guarded) as continuous:
            result = bridge.forward_until(target_front=0.10, max_duration=2.0)

        continuous.assert_called_once_with(target_front=0.38, max_duration=2.0, min_target=0.38)
        self.assertEqual(result["controller"], "forward_continuous_until")
        self.assertEqual(result["mode"], "forward_until")
        self.assertFalse(result["ok"])
        self.assertFalse(hasattr(bridge, "_forward_until_legacy_disabled"))

    def test_forward_supervisor_enforces_corridor_threshold_while_moving(self):
        state = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "sectors": {
                "front": 0.44, "front_left": 0.80, "front_right": 0.80,
                "left": 0.70, "right": 0.70, "rear": 0.70,
            },
        }
        with patch.object(bridge, "snapshot", return_value=state):
            result = bridge.supervise_lidar_motion("forward", 1.0)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "forward_footprint_breach")

    def test_continuous_approach_rejects_front_below_autonomous_floor(self):
        state = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "slam": {"active": True, "pose_valid": True, "usable": True,
                     "pose_age_s": 0.01, "map_age_s": 0.01},
            "pose": {"yaw": 0.0},
            "sectors": {
                "front": 0.37, "front_left": 0.80, "front_right": 0.80,
                "left": 0.70, "right": 0.70, "rear": 0.70,
            },
        }
        with patch.object(bridge, "snapshot", return_value=state), \
                patch.object(bridge, "motor_send") as motor:
            result = bridge.forward_continuous_until(target_front=0.25, max_duration=1.0)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "footprint_clearance_rejected_before_start")
        motor.assert_not_called()

    def test_continuous_approach_aborts_if_front_floor_is_crossed(self):
        safe = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "slam": {"active": True, "pose_valid": True, "usable": True,
                     "pose_age_s": 0.01, "map_age_s": 0.01},
            "pose": {"yaw": 0.0},
            "sectors": {
                "front": 0.80, "front_left": 0.80, "front_right": 0.80,
                "left": 0.70, "right": 0.70, "rear": 0.70,
            },
        }
        breached = dict(safe, sectors=dict(safe["sectors"], front=0.37))
        with patch.object(bridge, "snapshot", side_effect=[safe, breached]), \
                patch.object(bridge, "motor_send") as motor, \
                patch.object(bridge, "stop_burst"):
            result = bridge.forward_continuous_until(target_front=0.38, max_duration=1.0)
        self.assertFalse(result["ok"])
        self.assertTrue(result["reason"].startswith("footprint_clearance_breach:front=0.370"))
        motor.assert_called_once_with("forward", step=None)

    def test_backward_supervisor_stops_when_rear_clearance_closes(self):
        state = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "slam": {"usable": True},
            "sectors": {
                "front": 0.20, "front_left": 0.22, "front_right": 0.24,
                "left": 0.5, "right": 0.5, "rear": 0.27,
            },
        }
        with patch.object(bridge, "snapshot", return_value=state):
            result = bridge.supervise_lidar_motion("back", 1.0)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "rear_clearance_breach")

    def test_backward_supervisor_stops_before_side_envelope_is_lost(self):
        state = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "slam": {"usable": True},
            "sectors": dict(FRONT_BLOCKED_REAR_CLEAR, left=0.23),
        }
        with patch.object(bridge, "snapshot", return_value=state):
            result = bridge.supervise_lidar_motion("back", 1.0)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "side_clearance_breach_during_backoff")

    def test_backward_supervisor_stops_when_front_clearance_worsens(self):
        baseline = dict(FRONT_BLOCKED_REAR_CLEAR, front=0.87, front_left=0.412, front_right=0.719)
        worsened = dict(baseline, front=0.54, front_left=0.37, front_right=0.69)
        state = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "slam": {"usable": True},
            "sectors": worsened,
            "pose": {"yaw": 0.01},
            "scan_count": 101,
        }
        with patch.object(bridge, "snapshot", side_effect=[state, dict(state, scan_count=101),
                                                           dict(state, scan_count=102)]):
            result = bridge.supervise_lidar_motion(
                "back", 0.30, baseline_sectors=baseline, baseline_pose={"yaw": 0.0})
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "front_clearance_worsening_during_backoff")

    def test_backward_supervisor_ignores_one_worsening_scan_then_recovers(self):
        baseline = dict(FRONT_BLOCKED_REAR_CLEAR, front=0.87, front_left=0.62, front_right=0.72)
        bad = dict(baseline, front=0.57, front_left=0.56, front_right=0.69)
        def sample(count, sectors):
            return {"scan_seen": True, "scan_age_s": 0.01, "scan_count": count,
                    "slam": {"usable": True}, "sectors": sectors, "pose": {"yaw": 0.0}}
        states = [sample(1, bad), sample(1, bad), sample(2, baseline)]
        with patch.object(bridge, "snapshot", side_effect=states):
            result = bridge.supervise_lidar_motion(
                "back", 0.21, baseline_sectors=baseline, baseline_pose={"yaw": 0.0})
        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "window_complete")

    def test_post_backoff_turn_requires_safe_settled_envelope(self):
        reason = {"ok": False, "reason": "front_clearance_worsening_during_backoff"}
        status = {"moving": False, "scan_seen": True, "scan_age_s": 0.01,
                  "slam": {"usable": True},
                  "sectors": dict(FRONT_BLOCKED_REAR_CLEAR, front=0.55,
                                  front_left=0.51, front_right=0.50, left=0.8,
                                  right=0.55, rear=0.9)}
        self.assertEqual(bridge.turn_after_stopped_backoff(reason, status), "turnleft")
        self.assertEqual(bridge.turn_after_stopped_backoff(
            reason, dict(status, sectors=dict(status["sectors"], front_right=0.43))), "turnleft")
        self.assertIsNone(bridge.turn_after_stopped_backoff(
            reason, dict(status, sectors=dict(status["sectors"], front_right=0.279))))
        self.assertIsNone(bridge.turn_after_stopped_backoff(
            reason, dict(status, moving=None)))
        self.assertIsNone(bridge.turn_after_stopped_backoff(
            reason, dict(status, fall_suspected=True)))
        self.assertIsNone(bridge.turn_after_stopped_backoff(
            {"ok": False, "reason": "scan_stale_during_lidar_walk"}, status))

    def test_multiple_stopped_backoff_handoffs_and_forward_reset(self):
        for actions, expected_counts in (
                (["back", "stop", "back", "stop", "stop"], [1, 2]),
                (["back", "stop", "forward", "back", "stop", "stop"], [1, 1])):
            with self.subTest(actions=actions):
                sector = {"front": 0.456, "front_left": 0.456, "front_right": 0.456,
                          "left": 0.6, "right": 0.8, "rear": 0.9}
                def status():
                    return {"moving": False, "scan_seen": True, "scan_age_s": .01,
                            "sectors": dict(sector), "pose": {"yaw": 0.0},
                            "slam": {"usable": True, "pose_valid": True,
                                     "pose_age_s": .01, "map_age_s": .01}}
                def turn(**kwargs):
                    sector["front"] += .1
                    sector["front_left"] += .1
                    sector["front_right"] += .1
                    return {"ok": True, "reason": "target_reached:20deg", "elapsed_s": 1.0}
                decisions = [(a, 1.0, "test") if a != "stop" else
                             ("stop", 0.0, "test_done") for a in actions]
                with patch.object(bridge, "snapshot", side_effect=status), \
                        patch.object(bridge, "choose_explore_action", side_effect=decisions), \
                        patch.object(bridge, "continuous_reverse_escape", return_value={
                            "ok": False, "reason": "front_clearance_worsening_during_backoff",
                            "elapsed_s": .4}), \
                        patch.object(bridge, "guarded_slam_turn", side_effect=turn), \
                        patch.object(bridge, "apply_navigation_course", return_value=("forward", True)), \
                        patch.object(bridge, "supervise_lidar_forward", return_value={
                            "ok": True, "reason": "window_complete", "elapsed_s": .5}), \
                        patch.object(bridge, "pose_copy", return_value={"yaw": 0.0}), \
                        patch.object(bridge, "clean_forward_progress", return_value=True), \
                        patch.object(bridge, "stop_burst"), patch.object(bridge.time, "sleep"):
                    result = bridge.lidar_walk(max_duration=5, save=False)
                handoffs = [x["consecutive_handoffs"] for x in result["trace"]
                            if x.get("next_turn")]
                self.assertEqual(handoffs, expected_counts)
                self.assertEqual(result["reason"], "test_done")

    def test_backward_supervisor_tolerates_sub_eight_cm_triplet_change(self):
        baseline = dict(FRONT_BLOCKED_REAR_CLEAR, front=0.87, front_left=0.412, front_right=0.719)
        worsened = dict(baseline, front=0.84, front_left=0.40, front_right=0.719)
        state = {"scan_seen": True, "scan_age_s": 0.01,
                 "slam": {"usable": True}, "sectors": worsened,
                 "pose": {"yaw": 0.0}}
        with patch.object(bridge, "snapshot", return_value=state):
            result = bridge.supervise_lidar_motion(
                "back", 0.01, baseline_sectors=baseline, baseline_pose={"yaw": 0.0})
        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "window_complete")

    def test_supervised_reverse_and_exploration_use_captured_app_scale(self):
        self.assertEqual(bridge.BACKOFF_MAX_FRONT_LOSS_M, 0.12)
        self.assertEqual(math.degrees(bridge.BACKOFF_MAX_HEADING_DRIFT_RAD), 20.0)
        self.assertEqual(bridge.REVERSE_ESCAPE_STEP, 10)
        self.assertEqual(bridge.app_joystick_percent(bridge.REVERSE_ESCAPE_STEP), 100)
        self.assertEqual(bridge.explore_step_for("backward"), bridge.REVERSE_ESCAPE_STEP)
        state = {"sectors": FRONT_BLOCKED_REAR_CLEAR, "pose": {"yaw": 0.0}}
        with patch.object(bridge, "snapshot", return_value=state), \
                patch.object(bridge, "motor_send") as send, \
                patch.object(bridge, "supervise_lidar_motion", return_value={"ok": True, "reason": "window_complete"}), \
                patch.object(bridge, "stop_burst"):
            bridge.run_supervised_calibration("backward", 0.3)
        send.assert_called_once_with("backward", step=bridge.REVERSE_ESCAPE_STEP)

    def test_backward_supervisor_stops_on_unexpected_yaw(self):
        baseline = dict(FRONT_BLOCKED_REAR_CLEAR, front=0.87, front_left=0.412, front_right=0.719)
        state = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "slam": {"usable": True},
            "sectors": baseline,
            "pose": {"yaw": math.radians(21.0)},
        }
        with patch.object(bridge, "snapshot", return_value=state):
            result = bridge.supervise_lidar_motion(
                "back", 0.30, baseline_sectors=baseline, baseline_pose={"yaw": 0.0})
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "heading_drift_during_backoff")
        self.assertGreater(result["heading_drift_degrees"], 20.0)

    def test_backward_supervisor_stops_as_soon_as_clearance_gain_is_reached(self):
        baseline = dict(FRONT_BLOCKED_REAR_CLEAR, front=0.50, front_left=0.50, front_right=0.50)
        improved = dict(baseline, front=0.59, front_left=0.59, front_right=0.59)
        state = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "slam": {"usable": True},
            "sectors": improved,
            "pose": {"yaw": 0.0},
        }
        with patch.object(bridge, "snapshot", return_value=state):
            result = bridge.supervise_lidar_motion(
                "back", bridge.REVERSE_ESCAPE_MAX_S,
                baseline_sectors=baseline, baseline_pose={"yaw": 0.0},
                stop_on_front_gain_m=bridge.ESCAPE_CLEARANCE_GAIN_M)
        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "reverse_clearance_gain_reached")
        self.assertGreaterEqual(result["front_clearance_gain_m"], 0.08)
        self.assertLess(result["elapsed_s"], bridge.REVERSE_ESCAPE_MAX_S)

    def test_reverse_recovery_uses_one_continuous_command(self):
        baseline = {
            "front": 0.64, "front_left": 0.63, "front_right": 0.48,
            "left": 0.57, "right": 0.44, "rear": 1.12,
        }

        def state(sectors, yaw):
            return {
                "scan_seen": True, "scan_age_s": 0.01, "sectors": sectors,
                "pose": {"yaw": yaw},
                "slam": {"usable": True, "pose_valid": True,
                         "pose_age_s": 0.01, "map_age_s": 0.01},
            }

        gained = dict(baseline, front=0.73, front_left=0.72, front_right=0.56)
        segment_results = [
            {"ok": True, "reason": "reverse_clearance_gain_reached", "elapsed_s": 0.8,
             "front_clearance_gain_m": bridge.ESCAPE_CLEARANCE_GAIN_M},
        ]
        turn_result = {"ok": True, "reason": "target_reached:5.1deg", "elapsed_s": 0.5}
        with patch.object(bridge, "snapshot", side_effect=[
                state(baseline, 0.0), state(gained, 0.0),
                ]), \
                patch.object(bridge, "supervise_lidar_motion", side_effect=segment_results), \
                patch.object(bridge, "guarded_slam_turn", return_value=turn_result) as correction, \
                patch.object(bridge, "motor_send") as motor, \
                patch.object(bridge, "stop_burst"):
            result = bridge.continuous_reverse_escape(baseline, {"yaw": 0.0})
        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "reverse_clearance_gain_reached")
        self.assertEqual(result["control"], "single_continuous_reverse")
        self.assertEqual(motor.call_count, 1)
        self.assertEqual(motor.call_args.args, ("back",))
        self.assertEqual(motor.call_args.kwargs["step"], bridge.REVERSE_ESCAPE_STEP)
        correction.assert_not_called()

    def test_reverse_worsening_aborts_without_turn_retry(self):
        baseline = {
            "front": 0.62, "front_left": 0.62, "front_right": 0.50,
            "left": 0.57, "right": 0.43, "rear": 1.0,
        }
        opened = {
            "front": 0.54, "front_left": 0.52, "front_right": 0.56,
            "left": 0.60, "right": 0.50, "rear": 1.0,
        }
        before = {
            "scan_seen": True, "scan_age_s": 0.01, "sectors": baseline,
            "pose": {"yaw": 0.0}, "slam": {"usable": True, "pose_valid": True},
        }
        after = {
            "scan_seen": True, "scan_age_s": 0.01, "sectors": opened,
            "pose": {"yaw": 0.0}, "slam": {"usable": True, "pose_valid": True},
        }
        turn_result = {"ok": True, "reason": "target_reached:16.0deg",
                       "elapsed_s": 1.0, "status": after}
        with patch.object(bridge, "snapshot", side_effect=[before, after]), \
                patch.object(bridge, "supervise_lidar_motion", return_value={
                    "ok": False, "reason": "front_clearance_worsening_during_backoff",
                    "elapsed_s": 0.4}), \
                patch.object(bridge, "guarded_slam_turn", return_value=turn_result) as turn, \
                patch.object(bridge, "motor_send"), patch.object(bridge, "stop_burst"):
            result = bridge.continuous_reverse_escape(baseline, {"yaw": 0.0})
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "front_clearance_worsening_during_backoff")
        turn.assert_not_called()

    def test_autonomous_mission_refuses_boxed_in_preflight(self):
        status = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "sectors": dict(WALL_CONTACT, rear=0.30, right=0.31),
            "slam": {"active": True, "pose_valid": True, "usable": True,
                     "pose_age_s": 0.01, "map_age_s": 0.01},
        }
        with patch.object(bridge, "snapshot", return_value=status):
            result = bridge.start_autonomous_mission(mode="local", duration_s=30)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "footprint_clearance_rejected_before_start")
        self.assertEqual(result["safety_reason"], "footprint_boxed_in_stop")

    def test_autonomous_mission_refuses_missing_sector_without_reverse_command(self):
        status = {
            "scan_seen": True,
            "scan_age_s": 0.01,
            "slam": {"usable": True},
            "sectors": {
                "front_left": 0.8, "front_right": 0.8,
                "left": 0.7, "right": 0.7, "rear": 0.7,
            },
            "slam": {"active": True, "pose_valid": True, "usable": True,
                     "pose_age_s": 0.01, "map_age_s": 0.01},
        }
        with patch.object(bridge, "snapshot", return_value=status), \
                patch.object(bridge, "motor_send") as motor:
            result = bridge.start_autonomous_mission(mode="local", duration_s=30)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "footprint_clearance_rejected_before_start")
        self.assertEqual(result["safety_reason"], "lidar_sector_missing_or_invalid")
        motor.assert_not_called()


if __name__ == "__main__":
    unittest.main()
