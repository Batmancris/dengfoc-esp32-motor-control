"""Offline signed-Iq trial checks; no connected hardware."""

import tempfile
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import m2006_axis1_iq_test as iq_test
from test_axis1_tune import Clock, fake_axis


class IqTests(unittest.TestCase):
    def simulate(self, target, fail_read=False, bandwidth=None, phase_shift=0):
        axis = fake_axis()
        axis.motor.config.torque_constant = 0.007
        axis.controller.config.torque_ramp_rate = 0.01
        axis.controller.config.vel_limit = 5.0
        axis.controller.config.enable_current_mode_vel_limit = True
        axis.motor.current_control.Iq_setpoint = target
        axis.motor.current_control.Iq_measured = target * 0.95
        commands = []
        axis.watchdog_feed = lambda: commands.append(axis.controller.input_torque)

        def wait(axis, state, timeout_s=5):
            axis.current_state = state
            return True

        real_read = iq_test.read_foc_telemetry
        calls = []

        def read(axis):
            calls.append(1)
            if fail_read and len(calls) > 1:
                raise RuntimeError('telemetry failed')
            return real_read(axis)

        with tempfile.TemporaryDirectory() as directory, \
                patch.object(iq_test, '__file__', str(Path(directory) / 'trial.py')), \
                patch.object(iq_test, 'time', Clock()), \
                patch.object(iq_test, 'connect_device', return_value=NS(axis1=axis)), \
                patch.object(iq_test, 'check_axis'), \
                patch.object(iq_test, 'axis_errors', return_value=''), \
                patch.object(iq_test, 'wait_for_state', side_effect=wait), \
                patch.object(iq_test, 'read_foc_telemetry', side_effect=read):
            summary = iq_test.run_iq_trial(target, bandwidth, phase_shift)
        self.assertEqual(axis.current_state, 1)
        self.assertEqual(axis.controller.input_torque, 0)
        self.assertEqual(axis.controller.config.control_mode, 2)
        self.assertEqual(axis.controller.config.vel_limit, 5)
        self.assertFalse(axis.config.enable_watchdog)
        self.assertEqual(axis.motor.config.current_control_bandwidth, 1000)
        self.assertEqual(axis.encoder.config.offset, 50)
        return summary, commands

    def test_positive_and_negative_commands(self):
        for target in (0.5, -0.5):
            with self.subTest(target=target):
                result, commands = self.simulate(target)
                self.assertEqual(result['result'], 'completed')
                self.assertTrue(any(command * target > 0 for command in commands))

    def test_missing_motion_at_current_limit_stops_early(self):
        result, _ = self.simulate(1.0)
        self.assertIn('without effective motion', result['result'])

    def test_telemetry_failure_still_disarms(self):
        result, _ = self.simulate(0.5, fail_read=True)
        self.assertIn('telemetry failed', result['result'])

    def test_out_of_range_rejected_without_connection(self):
        with patch.object(iq_test, 'connect_device') as connect:
            with self.assertRaises(ValueError):
                iq_test.run_iq_trial(1.1)
        connect.assert_not_called()

    def test_temporary_bandwidth_is_restored(self):
        result, _ = self.simulate(0.5, bandwidth=200)
        self.assertEqual(result['current_bandwidth'], 200)

    def test_temporary_bandwidth_is_restored_on_error(self):
        result, _ = self.simulate(0.5, fail_read=True, bandwidth=200)
        self.assertIn('telemetry failed', result['result'])

    def test_phase_shift_is_restored(self):
        result, _ = self.simulate(0.5, phase_shift=90)
        self.assertEqual(result['restored_encoder_offset'], 50)

    def test_phase_shift_is_restored_on_error(self):
        result, _ = self.simulate(0.5, fail_read=True, phase_shift=-90)
        self.assertIn('telemetry failed', result['result'])


if __name__ == '__main__':
    unittest.main()
