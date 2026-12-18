"""Offline regression tests; no board connections or motor commands."""

import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch


spec = importlib.util.spec_from_file_location(
    "axis1_settings", Path(__file__).with_name("2006_axis1_AS5047_SPI.py")
)
settings = importlib.util.module_from_spec(spec)
spec.loader.exec_module(settings)


class Clock:
    now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, duration):
        self.now += duration


class Axis:
    def __init__(self, clock, start=0.06, finish=0.16):
        self.clock, self.start, self.finish = clock, start, finish
        self.requests = []
        self.controller = NS(error=0)
        self.motor = NS(error=0, is_calibrated=True, config=NS(
            pre_calibrated=True, direction=1, pole_pairs=7,
            phase_resistance=0.23, phase_inductance=0.00003))
        self.encoder = NS(error=0, is_ready=True,
                          calib_scan_response=8 * 16384 / 7,
                          config=NS(mode=257, pre_calibrated=True, cpr=16384,
                                    calib_scan_distance=16 * math.pi,
                                    calib_scan_omega=4 * math.pi,
                                    calib_range=0.2, offset=100, offset_float=0.5))
        self.config = NS(startup_motor_calibration=False)
        self.error = 0

    @property
    def current_state(self):
        if not self.requests or self.requests[-1] == settings.AXIS_STATE_IDLE:
            return settings.AXIS_STATE_IDLE
        if self.start <= self.clock.now < self.finish:
            return self.requests[-1]
        return settings.AXIS_STATE_IDLE

    @property
    def requested_state(self):
        return self.requests[-1] if self.requests else 0

    @requested_state.setter
    def requested_state(self, value):
        self.requests.append(value)


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.axis = Axis(self.clock)
        self.patcher = patch.object(settings, "time", self.clock)
        self.patcher.start()
        self.addCleanup(self.patcher.stop)

    def test_delayed_start_must_be_observed_before_success(self):
        settings.calibrate_motor(self.axis)
        self.assertGreaterEqual(self.clock.now, self.axis.finish)
        self.assertFalse(self.axis.config.startup_motor_calibration)
        self.assertTrue(self.axis.motor.config.pre_calibrated)

    def test_old_ready_flag_cannot_make_unstarted_encoder_succeed(self):
        self.axis.start = float('inf')
        with self.assertRaisesRegex(RuntimeError, '3.0'):
            settings.calibrate_encoder(self.axis)
        self.assertEqual(self.axis.requests[-1], settings.AXIS_STATE_IDLE)
        self.assertFalse(self.axis.encoder.config.pre_calibrated)

    def test_running_timeout_cancels_calibration(self):
        self.axis.finish = float('inf')
        with self.assertRaises(RuntimeError):
            settings.run_calibration(self.axis, settings.AXIS_STATE_MOTOR_CALIBRATION,
                                     'test', timeout_s=0.1)
        self.assertEqual(self.axis.requests[-1], settings.AXIS_STATE_IDLE)

    def test_fault_during_scan_cancels_calibration(self):
        with patch.object(settings, 'axis_errors', side_effect=lambda a:
                          'ENCODER_ERROR_NO_RESPONSE' if self.clock.now >= 0.1 else ''):
            with self.assertRaisesRegex(RuntimeError, 'NO_RESPONSE'):
                settings.calibrate_encoder(self.axis)
        self.assertFalse(self.axis.encoder.config.pre_calibrated)
        self.assertEqual(self.axis.requests[-1], settings.AXIS_STATE_IDLE)

    def test_interrupt_cancels_calibration(self):
        with patch.object(self.clock, 'sleep', side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                settings.calibrate_encoder(self.axis)
        self.assertEqual(self.axis.requests[-1], settings.AXIS_STATE_IDLE)
        self.assertFalse(self.axis.encoder.config.pre_calibrated)

    def test_zero_scan_response_does_not_enable_precalibration(self):
        self.axis.encoder.calib_scan_response = 0
        with self.assertRaises(RuntimeError):
            settings.calibrate_encoder(self.axis)
        self.assertFalse(self.axis.encoder.config.pre_calibrated)

    def test_valid_encoder_scan_enables_precalibration_after_completion(self):
        settings.calibrate_encoder(self.axis)
        self.assertGreaterEqual(self.clock.now, self.axis.finish)
        self.assertTrue(self.axis.encoder.config.pre_calibrated)

    def test_uncalibrated_motor_blocks_encoder_request(self):
        self.axis.motor.is_calibrated = False
        with self.assertRaises(RuntimeError):
            settings.calibrate_encoder(self.axis)
        self.assertEqual(self.axis.requests, [])

    def test_motor_result_must_be_calibrated(self):
        self.axis.motor.is_calibrated = False
        with self.assertRaises(RuntimeError):
            settings.calibrate_motor(self.axis)
        self.assertFalse(self.axis.config.startup_motor_calibration)
        self.assertFalse(self.axis.motor.config.pre_calibrated)


if __name__ == '__main__':
    unittest.main()
