"""Timestamped axis1 torque capture for later merge with the SH force-gauge export.

Keep the SH gauge software recording its force curve. This program logs the
ODrive command and telemetry; it does not open or take over the gauge's COM port.
"""
import csv
import json
import math
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from odrive.enums import CONTROL_MODE_TORQUE_CONTROL, INPUT_MODE_TORQUE_RAMP
from m2006_dual_control import (
    AXIS_STATE_IDLE, AXIS_STATE_CLOSED_LOOP_CONTROL,
    GEAR_RATIO, INITIAL_IQ_LIMIT_A, axis_errors, connect_device,
    validate_axis, wait_for_state,
)

IQ_RAMP_A_PER_S = 0.15
SAMPLE_PERIOD_S = 0.05
ZERO_SPEED_OUTPUT_RPM = 0.10
ZERO_STABLE_S = 1.0
STABLE_HOLD_S = 3.0
SETTLE_TIMEOUT_S = 8.0
MAX_OUTPUT_SPEED_RPM = 1.0
MAX_OUTPUT_DRIFT_DEG = 10.0
FORCE_GAUGE_MAX_N = 100.0

FIELDS = [
    "wall_time_iso", "monotonic_s", "axis", "step", "phase",
    "target_motor_torque_Nm", "odrive_input_torque_Nm", "estimated_Iq_A",
    "Iq_setpoint_A", "Iq_measured_A", "position_rotor_turn",
    "position_output_deg_from_step_start", "velocity_rotor_turn_s",
    "velocity_output_rpm", "state", "axis_errors",
]


def run_capture():
    device = connect_device()
    axis = device.axis1
    if int(device.axis0.current_state) != AXIS_STATE_IDLE:
        raise RuntimeError("axis0 must remain IDLE during this axis1-only test")
    validate_axis(axis, "1")

    config_fields = ("control_mode", "input_mode", "torque_ramp_rate", "vel_limit",
                     "enable_current_mode_vel_limit")
    original = {name: getattr(axis.controller.config, name) for name in config_fields}
    original.update(enable_watchdog=axis.config.enable_watchdog,
                    watchdog_timeout=axis.config.watchdog_timeout)
    # The operator may spend time positioning the force gauge and starting its
    # recorder. Suspend a pre-existing watchdog while the axis is validated IDLE
    # so human interaction cannot latch AXIS_ERROR_WATCHDOG_TIMER_EXPIRED.
    ready_to_run = False
    if original["enable_watchdog"]:
        axis.watchdog_feed()
        axis.config.enable_watchdog = False

    try:
        lever_mm = float(input("Effective lever arm to line-of-action in mm [5.0]: ").strip() or "5.0")
        if not math.isfinite(lever_mm) or lever_mm <= 0:
            raise ValueError("Lever arm must be positive")
        lever_m = lever_mm / 1000.0
        kt = float(axis.motor.config.torque_constant)
        direction = int(axis.motor.config.direction)
        if not math.isfinite(kt) or kt <= 0 or direction not in (-1, 1):
            raise RuntimeError("Invalid motor torque constant or direction")

        current_cap = min(INITIAL_IQ_LIMIT_A,
                          float(axis.motor.effective_current_lim),
                          float(axis.motor.config.current_lim))
        max_motor_torque = current_cap * kt
        print("Enter ODrive motor-side torque setpoints in Nm; estimated limit is +/-{:.6f} Nm ({} A cap).".format(
            max_motor_torque, current_cap))
        raw = input("Same-direction setpoints in Nm [0.001,0.002,0.003]: ").strip()
        if not raw:
            raw = "0.001,0.002,0.003"
        targets = [float(x.strip()) for x in raw.split(",") if x.strip()]
        if not targets or any(not math.isfinite(x) or x == 0 for x in targets):
            raise ValueError("Enter finite, nonzero torque targets")
        if any(x * targets[0] < 0 for x in targets):
            raise ValueError("One taut line can measure one torque direction per setup; reroute it to measure the other direction")
        for target in targets:
            iq_est = abs(target) / kt
            ideal_output_nm = abs(target) * GEAR_RATIO
            predicted_force_n = ideal_output_nm / lever_m
            if iq_est > current_cap:
                raise ValueError("Target {:.6f} Nm requires {:.3f} A, over the {:.2f} A test cap".format(
                    target, iq_est, current_cap))
            if predicted_force_n * 1.5 > FORCE_GAUGE_MAX_N:
                raise ValueError("Target {:.6f} Nm may exceed the SH-100N range at this lever arm".format(target))

        stable_hold_s = float(input("Stable-zero recording window seconds [3]: ").strip() or STABLE_HOLD_S)
        if not 1.0 <= stable_hold_s <= 10.0:
            raise ValueError("Stable window must be 1..10 seconds")
        print("Fixture must hold the output arm against the force gauge; line taut without preload; gauge tared.")
        if input("Confirm fixture secure and people clear; type STATIC: ").strip().upper() != "STATIC":
            print("Cancelled; no motor command sent.")
            return
        print("Start PC curve recording in the SH software now.")
        if input("When the force curve is recording, type Y here to begin: ").strip().upper() != "Y":
            print("Cancelled; no motor command sent.")
            return
        ready_to_run = True
    finally:
        # On cancel or invalid input, restore the user's original watchdog
        # immediately. On success the operation's cleanup restores it at exit.
        if not ready_to_run:
            axis.config.watchdog_timeout = original["watchdog_timeout"]
            axis.config.enable_watchdog = original["enable_watchdog"]

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    base = Path(__file__).with_name("m2006_axis1_torque_capture_{}".format(stamp))
    csv_path = base.with_suffix(".csv")
    json_path = base.with_suffix(".json")
    windows = []
    start_mono = time.monotonic()
    start_wall = datetime.now().astimezone().isoformat(timespec="milliseconds")
    result = "completed"

    def log_row(writer, step, phase, target, step_pos0):
        now = time.monotonic()
        pos = float(axis.encoder.pos_estimate)
        vel = float(axis.encoder.vel_estimate)
        out_rpm = vel * 60.0 / GEAR_RATIO
        row = {
            "wall_time_iso": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "monotonic_s": "{:.6f}".format(now - start_mono),
            "axis": 1, "step": step, "phase": phase,
            "target_motor_torque_Nm": "{:.8f}".format(target),
            "odrive_input_torque_Nm": "{:.8f}".format(target * direction),
            "estimated_Iq_A": "{:.6f}".format(target / kt),
            "Iq_setpoint_A": "{:.6f}".format(float(axis.motor.current_control.Iq_setpoint)),
            "Iq_measured_A": "{:.6f}".format(float(axis.motor.current_control.Iq_measured)),
            "position_rotor_turn": "{:.8f}".format(pos),
            "position_output_deg_from_step_start": "{:.6f}".format((pos-step_pos0)*360.0/GEAR_RATIO),
            "velocity_rotor_turn_s": "{:.8f}".format(vel),
            "velocity_output_rpm": "{:.6f}".format(out_rpm),
            "state": int(axis.current_state),
            "axis_errors": axis_errors(axis) or "",
        }
        writer.writerow(row)
        return now, out_rpm, pos

    try:
        axis.controller.input_vel = 0.0
        axis.controller.input_torque = 0.0
        axis.controller.config.control_mode = CONTROL_MODE_TORQUE_CONTROL
        axis.controller.config.input_mode = INPUT_MODE_TORQUE_RAMP
        axis.controller.config.torque_ramp_rate = kt * IQ_RAMP_A_PER_S
        axis.controller.config.vel_limit = min(float(original["vel_limit"]), 1.8)
        axis.controller.config.enable_current_mode_vel_limit = True
        # Start with margin for Windows/Fibre scheduling. Feed immediately after
        # setting the timeout and before enabling it, matching the ODrive v3
        # watchdog setup sequence used in the local driver tests.
        axis.config.watchdog_timeout = 5.0
        axis.watchdog_feed()
        axis.config.enable_watchdog = True
        with csv_path.open("w", newline="", encoding="utf-8-sig") as handle:
            writer = csv.DictWriter(handle, fieldnames=FIELDS)
            writer.writeheader()
            for step, target in enumerate(targets, 1):
                axis.watchdog_feed()
                errors = axis_errors(axis)
                if errors:
                    raise RuntimeError("axis1 fault before step: {}".format(errors))
                step_pos0 = float(axis.encoder.pos_estimate)
                command_time = datetime.now().astimezone().isoformat(timespec="milliseconds")
                axis.watchdog_feed()
                axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
                if not wait_for_state(axis, AXIS_STATE_CLOSED_LOOP_CONTROL, timeout_s=1.0):
                    raise RuntimeError("axis1 failed to enter closed loop: {}".format(axis_errors(axis)))
                axis.controller.input_torque = target * direction
                print("Step {}/{}: target motor torque={:.6f} Nm; waiting for stable near-zero speed.".format(
                    step, len(targets), target), flush=True)
                settle_deadline = time.monotonic() + SETTLE_TIMEOUT_S
                stable_since = None
                stable_start_wall = None
                stable_rows = []
                position_history = deque()
                while time.monotonic() < settle_deadline:
                    axis.watchdog_feed()
                    errors = axis_errors(axis)
                    if axis.current_state != AXIS_STATE_CLOSED_LOOP_CONTROL or errors:
                        raise RuntimeError("axis1 fault/state change: {}".format(errors or axis.current_state))
                    now, speed_rpm, pos = log_row(writer, step, "settling", target, step_pos0)
                    handle.flush()
                    drift = abs(pos-step_pos0)*360.0/GEAR_RATIO
                    if drift > MAX_OUTPUT_DRIFT_DEG:
                        raise RuntimeError("Output drift exceeded {:.1f} degrees; torque removed".format(MAX_OUTPUT_DRIFT_DEG))
                    if abs(speed_rpm) > MAX_OUTPUT_SPEED_RPM:
                        stable_since = None
                    else:
                        position_history.append((now, pos))
                        while position_history and now - position_history[0][0] > 1.0:
                            position_history.popleft()
                        if position_history and now-position_history[0][0] >= 0.8:
                            window_s = now-position_history[0][0]
                            stable_speed_rpm = ((pos-position_history[0][1]) * 60.0
                                                / (GEAR_RATIO * window_s))
                            if abs(stable_speed_rpm) <= ZERO_SPEED_OUTPUT_RPM:
                                if stable_since is None:
                                    stable_since = now
                                    stable_start_wall = datetime.now().astimezone().isoformat(timespec="milliseconds")
                                stable_rows.append((now, stable_speed_rpm))
                                if now - stable_since >= ZERO_STABLE_S:
                                    break
                            else:
                                stable_since = None
                                stable_rows = []
                        else:
                            stable_since = None
                            stable_rows = []
                    time.sleep(SAMPLE_PERIOD_S)
                else:
                    raise TimeoutError("axis1 did not settle near zero speed; torque removed")

                stable_start_mono = stable_since - start_mono
                print("Near-zero speed stable; recording force-gauge window for {:.1f} s.".format(stable_hold_s), flush=True)
                hold_end = time.monotonic() + stable_hold_s
                hold_speeds = []
                while time.monotonic() < hold_end:
                    axis.watchdog_feed()
                    errors = axis_errors(axis)
                    if errors:
                        raise RuntimeError("axis1 fault during stable window: {}".format(errors))
                    now, speed_rpm, pos = log_row(writer, step, "stable_zero_hold", target, step_pos0)
                    handle.flush()
                    if abs(speed_rpm) > MAX_OUTPUT_SPEED_RPM:
                        raise RuntimeError("Speed rose during stable window; torque removed")
                    if abs(pos-step_pos0)*360.0/GEAR_RATIO > MAX_OUTPUT_DRIFT_DEG:
                        raise RuntimeError("Output drift rose during stable window; torque removed")
                    hold_speeds.append(speed_rpm)
                    time.sleep(SAMPLE_PERIOD_S)
                stable_end_wall = datetime.now().astimezone().isoformat(timespec="milliseconds")
                windows.append({"step": step, "target_motor_torque_Nm": target,
                                "command_time_iso": command_time,
                                "stable_window_start_iso": stable_start_wall,
                                "stable_window_end_iso": stable_end_wall,
                                "stable_zero_threshold_output_rpm": ZERO_SPEED_OUTPUT_RPM,
                                "mean_velocity_output_rpm": sum(hold_speeds)/max(1,len(hold_speeds)),
                                "ideal_output_torque_Nm": target*GEAR_RATIO,
                                "ideal_force_kgf_at_lever": target*GEAR_RATIO/(lever_m*9.80665)})
                axis.controller.input_torque = 0.0
                ramp_down_s = abs(target)/(kt*IQ_RAMP_A_PER_S)
                end_ramp = time.monotonic() + min(8.0, max(0.2, ramp_down_s+0.3))
                while time.monotonic() < end_ramp:
                    axis.watchdog_feed()
                    log_row(writer, step, "ramp_down", 0.0, step_pos0)
                    handle.flush()
                    if abs(float(axis.motor.current_control.Iq_measured)) < 0.03:
                        break
                    time.sleep(SAMPLE_PERIOD_S)
                axis.requested_state = AXIS_STATE_IDLE
                if not wait_for_state(axis, AXIS_STATE_IDLE, timeout_s=2.0):
                    raise RuntimeError("axis1 did not return to IDLE between steps")
                axis.controller.input_torque = 0.0
                print("Step {} done; use the marked stable time window when merging the force-gauge export.".format(step), flush=True)
    except BaseException as exc:
        result = "{}: {}".format(type(exc).__name__, exc)
        raise
    finally:
        try:
            axis.controller.input_torque = 0.0
            axis.controller.input_vel = 0.0
            axis.requested_state = AXIS_STATE_IDLE
            if not wait_for_state(axis, AXIS_STATE_IDLE, timeout_s=2.0):
                raise RuntimeError("Could not confirm axis1 returned to IDLE")
        finally:
            for name in config_fields:
                setattr(axis.controller.config, name, original[name])
            axis.config.enable_watchdog = original["enable_watchdog"]
            axis.config.watchdog_timeout = original["watchdog_timeout"]

    summary = {"axis": 1, "result": result, "force_gauge_file": "export from SH PC software",
               "force_gauge_max_N": FORCE_GAUGE_MAX_N, "lever_arm_m": lever_m,
               "gear_ratio": GEAR_RATIO, "motor_torque_constant_Nm_per_A": kt,
               "pc_start_wall_time": start_wall, "stable_windows": windows,
               "motor_csv": str(csv_path)}
    json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2), flush=True)
    print("Export the SH force curve after the run; its samples can be matched to stable_windows.", flush=True)
    return summary


if __name__ == "__main__":
    run_capture()
