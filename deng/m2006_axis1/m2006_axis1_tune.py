"""Bounded axis1 velocity PI trial: 1 A, 1 output rpm, 3.5 seconds.

Does not save board configuration. Each invocation runs exactly one trial.
"""

import argparse
import csv
import json
import time
from datetime import datetime
from pathlib import Path

from m2006_axis1_control import (
    AXIS_STATE_IDLE, AXIS_STATE_CLOSED_LOOP_CONTROL,
    CONTROL_MODE_VELOCITY_CONTROL, INPUT_MODE_VEL_RAMP,
    axis_errors, check_axis, connect_device, wait_for_state,
)


LOG_FIELDS = [
    'elapsed_s', 'target_output_rpm', 'position_rotor_turn',
    'velocity_output_rpm', 'Iq_setpoint_A', 'Iq_measured_A', 'state', 'kp', 'ki',
    'Id_setpoint_A', 'Id_measured_A', 'encoder_phase_rad', 'encoder_pos_abs_count',
    'spi_error_rate', 'voltage_integrator_d_V', 'voltage_integrator_q_V',
    'sample_read_duration_s',
]


def read_foc_telemetry(axis):
    current = axis.motor.current_control
    return [
        float(current.Id_setpoint), float(current.Id_measured),
        float(axis.encoder.phase), int(axis.encoder.pos_abs),
        float(axis.encoder.spi_error_rate),
        float(current.v_current_control_integral_d),
        float(current.v_current_control_integral_q),
    ]


def run_trial(kp, ki):
    if not (0 < kp <= 0.015 and 0 <= ki <= 0.02):
        raise ValueError('Trial gain outside allowed range')
    board = connect_device()
    axis = board.axis1
    if axis.current_state != AXIS_STATE_IDLE:
        raise RuntimeError('axis1 must already be IDLE')
    check_axis(axis)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    path = Path(__file__).with_name('m2006_axis1_PI_{}.csv'.format(stamp))
    original = {
        'vel_gain': axis.controller.config.vel_gain,
        'vel_integrator_gain': axis.controller.config.vel_integrator_gain,
        'current_lim': axis.motor.config.current_lim,
        'control_mode': axis.controller.config.control_mode,
        'input_mode': axis.controller.config.input_mode,
        'vel_ramp_rate': axis.controller.config.vel_ramp_rate,
        'inertia': axis.controller.config.inertia,
        'enable_watchdog': axis.config.enable_watchdog,
        'watchdog_timeout': axis.config.watchdog_timeout,
        'encoder_offset': axis.encoder.config.offset,
        'encoder_offset_float': axis.encoder.config.offset_float,
        'encoder_cpr': axis.encoder.config.cpr,
        'motor_pole_pairs': axis.motor.config.pole_pairs,
        'motor_direction': axis.motor.config.direction,
        'phase_resistance': axis.motor.config.phase_resistance,
        'phase_inductance': axis.motor.config.phase_inductance,
        'current_control_bandwidth': axis.motor.config.current_control_bandwidth,
    }
    # Fail before arming if the firmware cannot supply the required diagnostics.
    read_foc_telemetry(axis)
    path.with_suffix('.json').write_text(json.dumps(original, indent=2), encoding='utf-8')
    rows = []
    reason = 'completed'
    print('Trial kp={} ki={} current<=1A target=1 output rpm'.format(kp, ki), flush=True)
    try:
        axis.controller.input_vel = 0.0
        axis.controller.input_torque = 0.0
        axis.motor.config.current_lim = min(1.0, original['current_lim'])
        axis.controller.config.vel_gain = kp
        axis.controller.config.vel_integrator_gain = ki
        axis.controller.config.control_mode = CONTROL_MODE_VELOCITY_CONTROL
        axis.controller.config.input_mode = INPUT_MODE_VEL_RAMP
        axis.controller.config.vel_ramp_rate = 0.6
        axis.controller.config.inertia = 0.0
        axis.config.watchdog_timeout = 0.5
        axis.watchdog_feed()
        axis.config.enable_watchdog = True
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        if not wait_for_state(axis, AXIS_STATE_CLOSED_LOOP_CONTROL, timeout_s=0.3):
            raise RuntimeError('Closed loop failed: ' + axis_errors(axis))
        axis.controller.input_vel = 0.6
        start = time.monotonic()
        with path.open('w', newline='', encoding='utf-8-sig') as handle:
            writer = csv.writer(handle)
            writer.writerow(LOG_FIELDS)
            while True:
                elapsed = time.monotonic() - start
                if elapsed >= 3.5:
                    break
                axis.watchdog_feed()
                state = axis.current_state
                errors = axis_errors(axis)
                if state != AXIS_STATE_CLOSED_LOOP_CONTROL or errors:
                    raise RuntimeError('Unexpected state {}: {}'.format(state, errors))
                if elapsed >= 2.5:
                    axis.controller.input_vel = 0.0
                read_start = time.monotonic()
                pos = float(axis.encoder.pos_estimate)
                vel = float(axis.encoder.vel_estimate) * 60 / 36
                iq_set = float(axis.motor.current_control.Iq_setpoint)
                iq_meas = float(axis.motor.current_control.Iq_measured)
                # USB properties are read sequentially, not as a simultaneous ADC snapshot.
                foc = read_foc_telemetry(axis)
                row = [elapsed, 1.0 if elapsed < 2.5 else 0.0, pos, vel, iq_set, iq_meas,
                       state, kp, ki] + foc + [time.monotonic() - read_start]
                writer.writerow(row)
                handle.flush()
                rows.append(row)
                if abs(vel) > 3.0:
                    raise RuntimeError('Trial speed exceeded 3 output rpm')
                if elapsed > 1.75 and elapsed < 2.5:
                    recent = [r for r in rows if r[0] >= elapsed - 0.75]
                    span = recent[-1][0] - recent[0][0]
                    travel = recent[-1][2] - recent[0][2]
                    if span >= 0.65 and abs(travel) < 0.03 and sum(abs(r[4]) >= 0.9 for r in recent) / len(recent) > 0.7:
                        raise RuntimeError('Current saturated with negligible motion; stopped')
                if pos - rows[0][2] < -0.1:
                    raise RuntimeError('Motion opposite to command; stopped')
                time.sleep(0.04)
    except BaseException as exc:
        reason = '{}: {}'.format(type(exc).__name__, exc)
    finally:
        # Disarm first so later communication failures cannot retain a live command.
        axis.requested_state = AXIS_STATE_IDLE
        axis.controller.input_vel = 0.0
        axis.controller.input_torque = 0.0
        if not wait_for_state(axis, AXIS_STATE_IDLE, timeout_s=1.0):
            raise RuntimeError('Failed to confirm IDLE; watchdog remains enabled')
        axis.config.enable_watchdog = original['enable_watchdog']
        axis.config.watchdog_timeout = original['watchdog_timeout']
    hold = [r for r in rows if 1.1 <= r[0] < 2.5]
    summary = {'result': reason, 'log': str(path), 'samples': len(rows),
               'final_state': axis.current_state, 'errors': axis_errors(axis)}
    if len(hold) > 1:
        summary.update({
            'hold_position_rpm': (hold[-1][2] - hold[0][2]) / (hold[-1][0] - hold[0][0]) * 60 / 36,
            'mean_abs_Iq_A': sum(abs(r[5]) for r in hold) / len(hold),
            'saturation_fraction': sum(abs(r[4]) >= 0.95 for r in hold) / len(hold),
            'mean_abs_Id_A': sum(abs(r[10]) for r in hold) / len(hold),
            'hold_output_travel_degree': (hold[-1][2] - hold[0][2]) * 360 / 36,
            'max_spi_error_rate': max(r[13] for r in rows),
        })
    print(json.dumps(summary, indent=2), flush=True)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--kp', type=float, required=True)
    parser.add_argument('--ki', type=float, default=0.0)
    args = parser.parse_args()
    run_trial(args.kp, args.ki)
