"""Offline tests for stopping axis1 and cleaning up closed-loop tests."""

from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import m2006_axis1_idle as idle
from test_axis1_calibration import settings


class IdleTests(unittest.TestCase):
    def make_axis(self):
        return NS(current_state=1, controller=NS(input_vel=2, input_torque=1),
                  encoder=NS(pos_estimate=3.5), config=NS(startup_closed_loop_control=False))

    def test_stop_and_zero_setpoints(self):
        axis = self.make_axis()
        with patch.object(idle, 'wait_for_state', return_value=True):
            idle.set_axis_idle(axis)
        self.assertEqual(axis.requested_state, 1)
        self.assertEqual((axis.controller.input_vel, axis.controller.input_torque,
                          axis.controller.input_pos), (0, 0, 3.5))

    def test_timeout_does_not_write_setpoints_while_armed(self):
        axis = self.make_axis()
        with patch.object(idle, 'wait_for_state', return_value=False), \
                patch.object(idle, 'axis_errors', return_value='fault'):
            with self.assertRaises(RuntimeError):
                idle.set_axis_idle(axis)
        self.assertEqual(axis.requested_state, 1)
        self.assertEqual(axis.controller.input_vel, 2)

    def test_successful_closed_loop_test_cleans_up_without_enabling_startup(self):
        axis = self.make_axis()
        with patch.object(settings, 'wait_for_state', return_value=True), \
                patch.object(settings, 'set_axis_idle') as stop, \
                patch('builtins.input', return_value='Y'):
            settings.close_loop(axis)
        stop.assert_called_once_with(axis)
        self.assertFalse(axis.config.startup_closed_loop_control)

    def test_interrupted_closed_loop_test_also_cleans_up(self):
        axis = self.make_axis()
        with patch.object(settings, 'wait_for_state', return_value=True), \
                patch.object(settings, 'set_axis_idle') as stop, \
                patch('builtins.input', side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                settings.close_loop(axis)
        stop.assert_called_once_with(axis)


if __name__ == '__main__':
    unittest.main()
