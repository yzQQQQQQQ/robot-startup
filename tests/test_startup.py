"""Test launch ordering and the checks that keep startup from duplicating hardware."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import robot_startup as startup


class StartupChecks(unittest.TestCase):
    def setUp(self):
        profiles = startup.ROOT / 'profiles'
        self.x5 = startup.read_profile(profiles/'x5.example.json', bound=False)
        self.orin = startup.read_profile(profiles/'orin.example.json', bound=False)

    def test_board_plan_and_opt_in(self):
        self.assertEqual([name for name, _ in startup.service_plan(self.x5, 'off')],
                         ['base', 'lidar', 'pan_tilt', 'tts', 'localization', 'navigation'])
        default = startup.service_plan(self.orin, 'off')
        self.assertEqual([name for name, _ in default], ['head', 'wrists'])
        self.assertIn('enable_frame_sync:=true', default[0][1].args)
        self.assertTrue(startup.service_plan(self.orin, 'planning')[-1][1].args[-1].endswith('arm_services.launch.py'))
        self.assertIn('hardware:=can', startup.service_plan(self.orin, 'real')[-1][1].args)
        with self.assertRaisesRegex(ValueError, 'runs on Orin'):
            startup.service_plan(self.x5, 'real')

    def test_missing_nav_dependency(self):
        self.x5['components'].remove('lidar')
        with self.assertRaisesRegex(ValueError, 'localization requires'):
            startup.service_plan(self.x5, 'off')

    def test_duplicate_and_partial_groups(self):
        wrists = startup.service_plan(self.orin, 'off')[-1][1]
        self.assertEqual(startup.graph_status(wrists, {'nodes': ['/right/camera'], 'duplicates': []}), 'partial')
        with tempfile.TemporaryDirectory() as temp, patch.object(startup, 'ROOT', Path(temp)), \
                patch.object(startup, 'probe', return_value={'nodes': ['/right/camera'], 'duplicates': []}), \
                patch.object(startup.subprocess, 'Popen') as popen:
            with self.assertRaisesRegex(RuntimeError, 'partial'):
                startup.start(self.orin, [('wrists', wrists)], {}, 'off', None)
            popen.assert_not_called()
        with self.assertRaisesRegex(RuntimeError, 'Duplicate'):
            startup.graph_status(wrists, {'nodes': list(wrists.nodes), 'duplicates': ['/right/camera']})

    def test_active_stack_reused_and_planning_state_distinguished(self):
        group = startup.service_plan(self.orin, 'off')[0][1]
        graph = {'nodes': list(group.nodes), 'duplicates': []}
        with tempfile.TemporaryDirectory() as temp, patch.object(startup, 'ROOT', Path(temp)), \
                patch.object(startup, 'probe', return_value=graph), patch.object(startup.subprocess, 'Popen') as popen:
            startup.start(self.orin, [('head', group)], {}, 'off', None)
            popen.assert_not_called()
        arm = startup.service_plan(self.orin, 'real')[-1][1]
        state = {'nodes': list(arm.nodes), 'duplicates': [], 'hardware': [{'state': 'unconfigured'}],
                 'execution': False}
        self.assertTrue(startup.ready('arm', arm, state, 'planning', None))
        self.assertFalse(startup.ready('arm', arm, state, 'real', None))

    def test_active_but_wrong_map_is_rejected(self):
        map_group = dict(startup.service_plan(self.x5, 'off'))['localization']
        state = {'nodes': list(map_group.nodes), 'duplicates': [], 'map_server': 'active',
                 'amcl': 'active', 'map_file': '/var/map/old.yaml'}
        with self.assertRaisesRegex(RuntimeError, 'expected'):
            startup.ready('localization', map_group, state, 'off', Path('/var/map/new.yaml').resolve())

    def test_bound_profile_does_not_follow_new_board(self):
        with tempfile.TemporaryDirectory() as temp:
            identity = Path(temp)/'machine-id'
            identity.write_text('different-robot-id')
            file = startup.ROOT/'profiles/orin.example.json'
            with patch.object(startup, 'MACHINE_ID', identity), self.assertRaisesRegex(ValueError, 'not enrolled'):
                startup.read_profile(file)

    def test_can_setup_rejects_live_driver_or_faulted_up_interface(self):
        with patch.object(startup, 'processes', return_value=iter([['/tmp/ros2_control_node']])), \
                patch.object(startup.subprocess, 'run') as change:
            with self.assertRaisesRegex(RuntimeError, 'controller is running'):
                startup.configure_can('orin')
            change.assert_not_called()
        fault = 'can0: <NOARP,UP,LOWER_UP> mtu 72\n can <FD> state ERROR-PASSIVE\n bitrate 1000000\n dbitrate 5000000'
        with patch.object(startup, 'processes', return_value=iter([])), \
                patch.object(startup, 'ip_details', return_value=fault), patch.object(startup.subprocess, 'run') as change:
            with self.assertRaisesRegex(RuntimeError, 'already up'):
                startup.configure_can('x5')
            change.assert_not_called()
        self.assertTrue(startup.can_matches('can0', startup.can_settings('x5')['can0'],
                                            fault.replace('ERROR-PASSIVE', 'ERROR-ACTIVE')))

    def test_x5_navigation_skips_lift_can_when_not_selected(self):
        with patch.object(startup, 'ip_details') as inspect, patch.object(startup, 'configure_can') as configure:
            startup.configure_startup_can(self.x5, 'off')
            inspect.assert_not_called()
            configure.assert_not_called()

            self.x5['components'].append('lift')
            inspect.return_value = 'can0: <NOARP,DOWN> mtu 72'
            startup.configure_startup_can(self.x5, 'off')
            inspect.assert_called_once_with('can0')
            configure.assert_called_once_with('x5')

    def test_only_combined_start_skips_the_home_prompt(self):
        arm = startup.service_plan(self.orin, 'real')[-1][1]
        graph = {'nodes': [], 'duplicates': []}
        with tempfile.TemporaryDirectory() as temp, patch.object(startup, 'ROOT', Path(temp)), \
                patch.object(startup, 'probe', return_value=graph), \
                patch.object(startup, 'launch_present', return_value=False), \
                patch.object(startup, 'arm_process_present', return_value=False), \
                patch.object(startup, 'require_can') as can, patch.object(startup, 'wait_ready') as ready, \
                patch.object(startup.sys.stdin, 'isatty', return_value=True), \
                patch('builtins.input', return_value='') as confirm, \
                patch.object(startup.subprocess, 'Popen') as popen:
            with self.assertRaisesRegex(RuntimeError, 'cancelled'):
                startup.start(self.orin, [('arm', arm)], {}, 'real', None)
            confirm.assert_called_once()
            popen.assert_not_called()
            confirm.reset_mock()
            can.reset_mock()

            startup.start(self.orin, [('arm', arm)], {}, 'real', None, confirm_home=False)
            confirm.assert_not_called()
            popen.assert_called_once()
            ready.assert_called_once()
            self.assertEqual(can.call_count, 3)


if __name__ == '__main__':
    unittest.main()
