"""Check clock recovery and that failed preflight prevents hardware startup."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

import start_all


GOOD = 1796994000.0


def sample(system, rtc=None, controllers=()):
    return dict(system=system, rtc=rtc, controllers=list(controllers))


class StartupClockChecks(unittest.TestCase):
    def test_both_clocks_at_epoch_need_a_real_reference(self):
        bad = sample(200, 300), 100
        with self.assertRaisesRegex(ValueError, 'Both board clocks and RTCs are unset'):
            start_all.choose_clock_reference(bad, bad)
        self.assertEqual(start_all.choose_clock_reference(bad, bad, (GOOD, 100))[:2], (GOOD, 100))
        with self.assertRaisesRegex(ValueError, 'timezone'):
            start_all.parse_reference('2026-12-11T21:00:00')

    def test_invalid_system_uses_orin_rtc_and_corrects_both(self):
        wrong = sample(200, GOOD)
        corrected = sample(GOOD, GOOD)
        peer = start_all.DEFAULT_PEER
        with patch.object(start_all.time, 'monotonic', return_value=100), \
                patch.object(start_all, 'read_board_clock', side_effect=[wrong, corrected]), \
                patch.object(start_all, 'read_x5_clock', side_effect=[(wrong, 100), (wrong, 100), (corrected, 100)]), \
                patch.object(start_all.subprocess, 'run', return_value=SimpleNamespace(returncode=0)), \
                patch.object(start_all, 'set_board_clock') as set_local, \
                patch.object(start_all, 'peer_command') as set_remote:
            start_all.synchronize_clocks(peer, None)
        set_local.assert_called_once_with(GOOD)
        set_remote.assert_called_once_with(peer, f'clock-set:{GOOD:.6f}')

    def test_running_controllers_prevent_clock_step_on_either_board(self):
        with patch.object(start_all.time, 'monotonic', return_value=100), \
                patch.object(start_all, 'read_board_clock', return_value=sample(0, GOOD)), \
                patch.object(start_all, 'read_x5_clock', return_value=(sample(10, None, ['wheeltec_robot_']), 100)), \
                patch.object(start_all, 'set_board_clock') as command:
            with self.assertRaisesRegex(ValueError, 'X5 clock needs correction'):
                start_all.synchronize_clocks(start_all.DEFAULT_PEER, None)
        command.assert_not_called()

    def test_clock_check_precedes_startup_and_can_abort_it(self):
        with patch.object(start_all, 'profile_domain', return_value='42'), \
                patch.object(start_all, 'peer_command', return_value=SimpleNamespace(stdout='42\n')) as remote, \
                patch.object(start_all, 'synchronize_clocks', side_effect=ValueError('bad clock')), \
                patch.object(start_all.subprocess, 'run') as local:
            with self.assertRaisesRegex(ValueError, 'bad clock'):
                start_all.run_both(start_all.DEFAULT_PEER, 'start')
        remote.assert_called_once_with(start_all.DEFAULT_PEER, 'domain', capture=True)
        local.assert_not_called()


if __name__ == '__main__':
    unittest.main()
