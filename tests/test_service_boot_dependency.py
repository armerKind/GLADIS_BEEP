"""Prevent BEEP's boot-time vendor/bridge ordering cycle."""
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

from beep_bridge import beep_bridge as bridge
from scripts.beep_sensor_boot import BootScans, wait_for_scans

ROOT = Path(__file__).resolve().parents[1]


class ServiceBootDependencyTests(unittest.TestCase):
    def test_vendor_app_does_not_wait_for_oled_after_multi_user(self):
        # The installed Yahboom OLED unit has After=multi-user.target.
        # Both vendor and bridge are WantedBy=multi-user.target, so waiting
        # for OLED would cause systemd to drop boot jobs to break the cycle.
        vendor = (ROOT / 'systemd/beep-vendor-app.service').read_text()
        bridge = (ROOT / 'systemd/beep-bridge.service').read_text()
        order = [line.split('=', 1)[1].split() for line in vendor.splitlines()
                 if line.startswith('After=')]
        self.assertEqual(len(order), 1)
        self.assertNotIn('yahboom_oled.service', order[0])
        self.assertNotIn('multi-user.target', order[0])
        self.assertIn('network-online.target', order[0])
        self.assertIn('DOGZILLA_SKIP_STARTUP_ACTION=1', vendor)
        self.assertIn('WantedBy=multi-user.target', vendor)
        self.assertIn('WantedBy=multi-user.target', bridge)

    def test_mapper_waits_for_sensor_data_notification_not_process_activity(self):
        unit = (ROOT / 'systemd/YahboomStart.service.d/beep-sensors.conf').read_text()
        mapper = (ROOT / 'systemd/beep-cartographer.service.d/sensor-ready.conf').read_text()
        self.assertIn('Type=notify', unit)
        self.assertIn('NotifyAccess=main', unit)
        self.assertIn('Requires=YahboomStart.service', mapper)
        self.assertIn('After=YahboomStart.service', mapper)
        launch = (ROOT / 'scripts/beep_sensor_stack.launch.py').read_text()
        self.assertIn('ms200_scan.launch.py', launch)
        self.assertIn('robot_state_publisher', launch)
        for forbidden in ('yahboom_base', 'yahboom_dog_joint_state', 'DOGZILLA'):
            self.assertNotIn(forbidden, launch)

    def test_bridge_has_explicit_udp_only_profile_without_touching_sensor_services(self):
        unit = (ROOT / 'systemd/beep-bridge.service.d/ros-transport.conf').read_text()
        self.assertIn('FASTRTPS_DEFAULT_PROFILES_FILE=/home/pi/beep_bridge/config/beep_bridge_fastdds.xml', unit)
        profile = ElementTree.parse(ROOT / 'config/beep_bridge_fastdds.xml')
        namespace = {'f': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
        self.assertEqual(profile.findtext('.//f:transport_descriptor/f:type', namespaces=namespace), 'UDPv4')
        self.assertEqual(profile.findtext('.//f:rtps/f:useBuiltinTransports', namespaces=namespace), 'false')

    def test_app_startup_waits_for_vendor_stop_and_does_not_adjust_posture(self):
        with (patch.dict(bridge.state, posture='standing', posture_uncertain=True, sectors={}, moving=False),
              patch.object(bridge, '_idle_gesture_preflight', None), patch.object(bridge, '_latest_mission', None),
              patch.object(bridge, 'MOTOR_BACKEND', 'app'),
              patch.object(bridge, 'app_send', side_effect=[ConnectionRefusedError(), None]) as app,
              patch.object(bridge, 'sdk_send') as sdk, patch.object(bridge.time, 'sleep')):
            self.assertTrue(bridge.initialize_app_startup())
            self.assertEqual([call.args for call in app.call_args_list], [('stop',), ('stop',)])
            sdk.assert_not_called()
            self.assertIs(bridge.state['startup_app_stop_confirmed'], True)
            data = bridge.mission_readback_with_preflight(for_audio=True)
            self.assertEqual(data['status']['posture'], 'standing')
            self.assertIs(data['status']['posture_uncertain'], False)
            self.assertIs(data['status']['posture_action_acknowledged'], False)
            self.assertIs(data['audio_stationary_admission'], True)
            self.assertEqual(data['stationary_preflight']['boot_id'], bridge.BOOT_ID)
            self.assertTrue(data['stationary_preflight']['token'])

    def test_suspected_fall_with_successful_app_stop_does_not_admit_audio(self):
        with (patch.dict(bridge.state, posture_uncertain=True, sectors={'front': .08, 'rear': .09}),
              patch.object(bridge, 'MOTOR_BACKEND', 'app'), patch.object(bridge, 'app_send'),
              patch.object(bridge.time, 'sleep')):
            self.assertTrue(bridge.initialize_app_startup())
            data = bridge.mission_readback_with_preflight(for_audio=True)
            self.assertIs(data['status']['fall_suspected'], True)
            self.assertIs(data['status']['posture_uncertain'], True)
            self.assertIsNone(data['stationary_preflight'])

    def test_unavailable_app_boot_fails_closed_but_active_stop_fallback_is_unchanged(self):
        with (patch.dict(bridge.state, posture_uncertain=True, sectors={}), patch.object(bridge, 'MOTOR_BACKEND', 'app'),
              patch.object(bridge, 'app_send', side_effect=ConnectionRefusedError()) as app,
              patch.object(bridge, 'sdk_send') as sdk, patch.object(bridge.time, 'sleep')):
            self.assertFalse(bridge.initialize_app_startup())
            self.assertEqual(app.call_count, 6)
            sdk.assert_not_called()
            with self.assertRaisesRegex(bridge.MotionBusy, 'startup'):
                bridge.begin_motion('posture', allow_posture=True)
            self.assertIsNone(bridge.stop_burst(1))
            sdk.assert_called_once_with('stop')
            self.assertIs(bridge.state['startup_app_stop_confirmed'], False)
            self.assertIs(bridge.state['posture_uncertain'], True)
            app.side_effect = None
            self.assertIsNone(bridge.stop_burst(1))
            self.assertIs(bridge.state['startup_app_stop_confirmed'], True)
            self.assertIs(bridge.state['posture_uncertain'], True)
            self.assertIsNone(bridge.mission_readback_with_preflight(for_audio=True)['stationary_preflight'])

    def test_three_distinct_recent_scans_not_graph_presences_release_gate(self):
        def scan(seq, frame='laser_frame', distance=1.):
            return SimpleNamespace(header=SimpleNamespace(frame_id=frame,
                stamp=SimpleNamespace(sec=1, nanosec=seq)), ranges=[distance] * 30,
                range_min=.05, range_max=20.)

        scans = BootScans()
        for i in range(3):
            scans.observe(scan(1), i * .1)
        self.assertFalse(scans.ready(.2))
        scans.observe(scan(2, 'wrong_frame'), .3)
        scans.observe(scan(3, distance=float('inf')), .4)
        for i in range(5, 8):
            scans.observe(scan(i), i * .1)
        self.assertTrue(scans.ready(.75))
        self.assertFalse(scans.ready(1.4))

    def test_silent_publisher_has_bounded_startup_and_no_readiness(self):
        clock = [0.]
        proc = SimpleNamespace(poll=lambda: None)

        def spin(duration):
            clock[0] += duration

        self.assertFalse(wait_for_scans(proc, spin, lambda: clock[0], BootScans(), timeout_s=1.))
        self.assertEqual(clock[0], 1.)


if __name__ == '__main__':
    unittest.main()
