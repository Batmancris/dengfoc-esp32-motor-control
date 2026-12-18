"""Run the diagnostic trial against a fake axis only."""

import csv
import tempfile
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import m2006_axis1_tune as tune


class Clock:
    now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, duration):
        self.now += duration


def fake_axis():
    return NS(
        current_state=1, config=NS(enable_watchdog=False, watchdog_timeout=0),
        watchdog_feed=lambda: None,
        controller=NS(config=NS(vel_gain=0.01, vel_integrator_gain=0,
                               control_mode=2, input_mode=2, vel_ramp_rate=0.6, inertia=0)),
        encoder=NS(pos_estimate=0.0, vel_estimate=0.0, phase=0.25, pos_abs=100,
                   spi_error_rate=0, config=NS(offset=50, offset_float=0.5, cpr=16384)),
        motor=NS(config=NS(current_lim=1, pole_pairs=7, direction=1,
                           phase_resistance=0.28, phase_inductance=0.00003,
                           current_control_bandwidth=1000),
                 current_control=NS(Iq_setpoint=0.8, Iq_measured=0.75,
                                    Id_setpoint=0, Id_measured=0.02,
                                    v_current_control_integral_d=0.01,
                                    v_current_control_integral_q=0.2)),
    )


class TuneTests(unittest.TestCase):
    def run_fake(self, axis):
        clock = Clock()

        def wait(axis, state, timeout_s=5):
            axis.current_state = state
            return True

        with tempfile.TemporaryDirectory() as directory, \
                patch.object(tune, '__file__', str(Path(directory) / 'trial.py')), \
                patch.object(tune, 'time', clock), \
                patch.object(tune, 'connect_device', return_value=NS(axis1=axis)), \
                patch.object(tune, 'check_axis'), \
                patch.object(tune, 'axis_errors', return_value=''), \
                patch.object(tune, 'wait_for_state', side_effect=wait):
            result = tune.run_trial(0.01, 0)
            with Path(result['log']).open(encoding='utf-8-sig') as handle:
                rows = list(csv.DictReader(handle))
            return result, rows

    def test_records_foc_data_and_finishes_idle(self):
        axis = fake_axis()
        result, rows = self.run_fake(axis)
        self.assertEqual(result['result'], 'completed')
        self.assertAlmostEqual(result['mean_abs_Id_A'], 0.02)
        self.assertEqual(result['hold_output_travel_degree'], 0)
        self.assertEqual(float(rows[0]['encoder_phase_rad']), 0.25)
        self.assertEqual(float(rows[0]['Iq_measured_A']), 0.75)
        self.assertEqual(float(rows[0]['voltage_integrator_q_V']), 0.2)
        self.assertEqual(axis.current_state, 1)
        self.assertEqual(axis.controller.input_vel, 0)
        self.assertFalse(axis.config.enable_watchdog)

    def test_missing_telemetry_fails_before_arming(self):
        axis = fake_axis()
        del axis.motor.current_control.Id_measured
        with self.assertRaises(AttributeError):
            self.run_fake(axis)
        self.assertFalse(hasattr(axis, 'requested_state'))


if __name__ == '__main__':
    unittest.main()
