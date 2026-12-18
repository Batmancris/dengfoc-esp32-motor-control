"""One bounded signed-Iq trial on axis1; 1 A maximum, no saved config."""

import argparse
import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path

from odrive.enums import CONTROL_MODE_TORQUE_CONTROL, INPUT_MODE_TORQUE_RAMP
from m2006_axis1_control import (
    AXIS_STATE_IDLE, AXIS_STATE_CLOSED_LOOP_CONTROL, axis_errors,
    check_axis, connect_device, wait_for_state,
)
from m2006_axis1_tune import read_foc_telemetry


def run_iq_trial(target_iq, current_bandwidth=None, phase_shift_deg=0.0):
    if not math.isfinite(target_iq) or not 0 < abs(target_iq) <= 1:
        raise ValueError('Iq must be nonzero and within +/-1 A')
    if current_bandwidth is not None and (
            not math.isfinite(current_bandwidth) or not 100 <= current_bandwidth <= 1000):
        raise ValueError('Diagnostic current bandwidth must be within 100..1000')
    if not math.isfinite(phase_shift_deg) or abs(phase_shift_deg) > 90:
        raise ValueError('Diagnostic electrical phase shift must be within +/-90 degrees')
    board = connect_device()
    axis = board.axis1
    if axis.current_state != AXIS_STATE_IDLE:
        raise RuntimeError('axis1 must already be IDLE')
    check_axis(axis)
    kt = float(axis.motor.config.torque_constant)
    direction = int(axis.motor.config.direction)
    limit = min(1.0, float(axis.motor.config.current_lim))
    if not math.isfinite(kt) or kt <= 0 or direction not in (-1, 1) or abs(target_iq) > limit:
        raise RuntimeError('Invalid torque constant/direction/current limit')
    read_foc_telemetry(axis)
    fields = ('control_mode', 'input_mode', 'torque_ramp_rate', 'vel_limit',
              'enable_current_mode_vel_limit')
    original = {name: getattr(axis.controller.config, name) for name in fields}
    original.update(current_lim=axis.motor.config.current_lim,
                    current_control_bandwidth=axis.motor.config.current_control_bandwidth,
                    encoder_offset=axis.encoder.config.offset,
                    enable_watchdog=axis.config.enable_watchdog,
                    watchdog_timeout=axis.config.watchdog_timeout)
    if current_bandwidth is not None and current_bandwidth > original['current_control_bandwidth']:
        raise ValueError('This diagnostic only lowers current bandwidth')
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    path = Path(__file__).with_name('m2006_axis1_Iq_{}.csv'.format(stamp))
    path.with_suffix('.json').write_text(json.dumps(original, indent=2), encoding='utf-8')
    ramp_s = abs(target_iq) / 0.5
    stop_at = ramp_s + 0.75
    duration = stop_at + ramp_s + 0.1
    rows, result = [], 'completed'
    print('Signed-Iq trial: target={} A, limit={} A, duration<={:.2f}s'.format(
        target_iq, limit, duration), flush=True)
    if current_bandwidth is not None:
        print('Temporary current bandwidth: {}'.format(current_bandwidth), flush=True)
    offset_delta = round(phase_shift_deg * axis.encoder.config.cpr
                         / (360 * axis.motor.config.pole_pairs))
    if phase_shift_deg:
        print('Temporary electrical phase shift: {} degrees (offset delta={})'.format(
            phase_shift_deg, offset_delta), flush=True)
    try:
        axis.controller.input_vel = 0.0
        axis.controller.input_torque = 0.0
        axis.motor.config.current_lim = limit
        if current_bandwidth is not None:
            axis.motor.config.current_control_bandwidth = current_bandwidth
        if phase_shift_deg:
            axis.encoder.config.offset = original['encoder_offset'] + offset_delta
        axis.controller.config.control_mode = CONTROL_MODE_TORQUE_CONTROL
        axis.controller.config.input_mode = INPUT_MODE_TORQUE_RAMP
        axis.controller.config.torque_ramp_rate = kt * 0.5
        axis.controller.config.vel_limit = min(float(original['vel_limit']), 1.8)
        axis.controller.config.enable_current_mode_vel_limit = True
        axis.config.watchdog_timeout = 0.5
        axis.watchdog_feed()
        axis.config.enable_watchdog = True
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        if not wait_for_state(axis, AXIS_STATE_CLOSED_LOOP_CONTROL, timeout_s=0.3):
            raise RuntimeError('Closed loop failed: ' + axis_errors(axis))
        axis.controller.input_torque = target_iq * kt * direction
        start = time.monotonic()
        with path.open('w', newline='', encoding='utf-8-sig') as handle:
            writer = csv.writer(handle)
            writer.writerow(['elapsed_s', 'phase', 'target_Iq_A', 'position_rotor_turn',
                             'velocity_output_rpm', 'Iq_setpoint_A', 'Iq_measured_A',
                             'Id_setpoint_A', 'Id_measured_A', 'encoder_phase_rad',
                             'encoder_pos_abs_count', 'spi_error_rate',
                             'voltage_integrator_d_V', 'voltage_integrator_q_V'])
            while time.monotonic() - start < duration:
                elapsed = time.monotonic() - start
                axis.watchdog_feed()
                if axis.current_state != AXIS_STATE_CLOSED_LOOP_CONTROL or axis_errors(axis):
                    raise RuntimeError('Unexpected state/fault: ' + axis_errors(axis))
                stopping = elapsed >= stop_at
                if stopping:
                    axis.controller.input_torque = 0.0
                pos = float(axis.encoder.pos_estimate)
                velocity = float(axis.encoder.vel_estimate) * 60 / 36
                iq_set = float(axis.motor.current_control.Iq_setpoint)
                iq = float(axis.motor.current_control.Iq_measured)
                row = [elapsed, 'down' if stopping else 'up_hold',
                       0.0 if stopping else target_iq, pos, velocity, iq_set, iq]
                row += read_foc_telemetry(axis)
                rows.append(row)
                writer.writerow(row)
                handle.flush()
                if abs(velocity) > 3.0 or abs(pos - rows[0][3]) > 1.8:
                    raise RuntimeError('Trial speed/travel limit reached')
                if (pos - rows[0][3]) * target_iq * direction < -0.1 * abs(target_iq):
                    raise RuntimeError('Motion opposite to command')
                if ramp_s + 0.5 < elapsed < stop_at and abs(target_iq) >= 0.9:
                    recent = [r for r in rows if r[0] >= elapsed - 0.5]
                    if len(recent) > 2 and abs(recent[-1][3] - recent[0][3]) < 0.03:
                        raise RuntimeError('Near-limit Iq without effective motion; stopped')
                time.sleep(0.04)
    except BaseException as exc:
        result = '{}: {}'.format(type(exc).__name__, exc)
    finally:
        axis.requested_state = AXIS_STATE_IDLE
        if not wait_for_state(axis, AXIS_STATE_IDLE, timeout_s=1):
            raise RuntimeError('Cannot confirm IDLE; watchdog remains enabled')
        axis.controller.input_vel = 0.0
        axis.controller.input_torque = 0.0
        # Restore only while disarmed; keep the conservative current cap.
        for name in fields:
            setattr(axis.controller.config, name, original[name])
        if current_bandwidth is not None:
            axis.motor.config.current_control_bandwidth = original['current_control_bandwidth']
        if phase_shift_deg:
            axis.encoder.config.offset = original['encoder_offset']
        axis.config.enable_watchdog = original['enable_watchdog']
        axis.config.watchdog_timeout = original['watchdog_timeout']
    hold = [r for r in rows if ramp_s + 0.1 <= r[0] < stop_at]
    summary = {'target_Iq_A': target_iq, 'result': result, 'log': str(path),
               'samples': len(rows), 'final_state': axis.current_state, 'errors': axis_errors(axis)}
    summary['current_bandwidth'] = (original['current_control_bandwidth']
                                    if current_bandwidth is None else current_bandwidth)
    summary['phase_shift_deg'] = phase_shift_deg
    summary['restored_encoder_offset'] = axis.encoder.config.offset
    if rows:
        summary.update(output_net_degree=(rows[-1][3] - rows[0][3]) * 10,
                       output_span_degree=(max(r[3] for r in rows) - min(r[3] for r in rows)) * 10,
                       max_abs_output_rpm=max(abs(r[4]) for r in rows))
    if hold:
        summary.update(mean_Iq_A=sum(r[6] for r in hold) / len(hold),
                       mean_abs_Id_A=sum(abs(r[8]) for r in hold) / len(hold))
    print(json.dumps(summary, indent=2), flush=True)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--iq', type=float, required=True)
    parser.add_argument('--current-bandwidth', type=float, default=None,
                        help='Temporarily lower current-loop bandwidth; restored on exit')
    parser.add_argument('--phase-shift-deg', type=float, default=0.0,
                        help='Temporary electrical offset comparison within +/-90 degrees')
    args = parser.parse_args()
    run_iq_trial(args.iq, args.current_bandwidth, args.phase_shift_deg)
