"""Static output-torque calibration for axis1 using a force gauge and lever arm.

The operator reads the SH-100N force gauge during each hold and enters its signed kgf value.
The test never saves configuration and returns the axis to IDLE after every run.
"""
import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path

from odrive.enums import CONTROL_MODE_TORQUE_CONTROL, INPUT_MODE_TORQUE_RAMP
from m2006_dual_control import (
    AXIS_STATE_IDLE, AXIS_STATE_CLOSED_LOOP_CONTROL,
    GEAR_RATIO, INITIAL_IQ_LIMIT_A, axis_errors, connect_device,
    validate_axis, wait_for_state,
)

FORCE_GAUGE_MAX_N = 100.0
FORCE_GAUGE_MAX_KGF = FORCE_GAUGE_MAX_N / 9.80665
IQ_RAMP_A_PER_S = 0.15
DEFAULT_HOLD_S = 4.0
MAX_OUTPUT_DRIFT_DEG = 5.0
MAX_OUTPUT_SPEED_RPM = 0.5


def linear_fit(points):
    if len(points) < 2:
        return None
    xs = [float(p[0]) for p in points]
    ys = [float(p[1]) for p in points]
    xbar = sum(xs) / len(xs)
    ybar = sum(ys) / len(ys)
    denom = sum((x - xbar) ** 2 for x in xs)
    if denom <= 1e-12:
        return None
    slope = sum((x - xbar) * (y - ybar) for x, y in zip(xs, ys)) / denom
    intercept = ybar - slope * xbar
    rmse = math.sqrt(sum((y - (slope * x + intercept)) ** 2 for x, y in zip(xs, ys)) / len(xs))
    return {"actual_output_torque_vs_ideal_slope": slope,
            "intercept_Nm": intercept, "rmse_Nm": rmse, "points": len(points)}


def wait_and_sample(axis, target_iq, kt, direction, lever_m, phase, duration_s, rows):
    start = time.monotonic()
    pos0 = float(axis.encoder.pos_estimate)
    current_sum = 0.0
    vel_sum = 0.0
    n = 0
    while time.monotonic() - start < duration_s:
        axis.watchdog_feed()
        errors = axis_errors(axis)
        if axis.current_state != AXIS_STATE_CLOSED_LOOP_CONTROL or errors:
            raise RuntimeError("Axis left closed loop or faulted: {}".format(errors or axis.current_state))
        pos = float(axis.encoder.pos_estimate)
        vel = float(axis.encoder.vel_estimate)
        drift_deg = abs(pos - pos0) * 360.0 / GEAR_RATIO
        speed_rpm = vel * 60.0 / GEAR_RATIO
        if drift_deg > MAX_OUTPUT_DRIFT_DEG:
            raise RuntimeError("Static-fixture drift exceeded {:.1f} output degrees".format(MAX_OUTPUT_DRIFT_DEG))
        if abs(speed_rpm) > MAX_OUTPUT_SPEED_RPM:
            raise RuntimeError("Output speed exceeded {:.2f} rpm; torque command aborted".format(MAX_OUTPUT_SPEED_RPM))
        iq = float(axis.motor.current_control.Iq_measured)
        current_sum += iq
        vel_sum += speed_rpm
        n += 1
        rows.append({"elapsed_s": time.monotonic() - start,
                     "phase": phase,
                     "target_Iq_A": target_iq,
                     "target_motor_torque_Nm": target_iq * kt * direction,
                     "ideal_output_torque_Nm": target_iq * kt * direction * GEAR_RATIO,
                     "position_output_deg_from_phase_start": (pos - pos0) * 360.0 / GEAR_RATIO,
                     "velocity_output_rpm": speed_rpm,
                     "Iq_measured_A": iq,
                     "force_kgf": "", "force_N": "", "actual_output_torque_Nm": ""})
        time.sleep(0.05)
    if n == 0:
        return 0.0, 0.0
    return current_sum / n, vel_sum / n


def run_calibration():
    device = connect_device()
    axis = device.axis1
    if int(device.axis0.current_state) != AXIS_STATE_IDLE:
        raise RuntimeError("axis0 must be IDLE during this single-axis test")
    validate_axis(axis, "1")

    lever_mm = float(input("Effective perpendicular lever arm length (mm): "))
    if not math.isfinite(lever_mm) or lever_mm <= 0:
        raise ValueError("Lever arm must be a positive number")
    lever_m = lever_mm / 1000.0
    steps_text = input("Iq steps in A [0.1,0.2,0.3] (one direction only): ").strip()
    if not steps_text:
        steps_text = "0.1,0.2,0.3"
    steps = [float(x.strip()) for x in steps_text.split(",") if x.strip()]
    if not steps or any(not math.isfinite(x) or x == 0 for x in steps):
        raise ValueError("Enter finite, nonzero Iq steps")
    if any(x * steps[0] < 0 for x in steps):
        raise ValueError("A tension-only line measures one torque direction per setup; reroute it and run the opposite direction separately")
    current_limit = min(INITIAL_IQ_LIMIT_A,
                        float(axis.motor.effective_current_lim),
                        float(axis.motor.config.current_lim))
    if any(abs(x) > current_limit for x in steps):
        raise ValueError("Iq exceeds the conservative {:.2f} A test cap".format(current_limit))
    hold_s = float(input("Stable hold window seconds [4]: ").strip() or DEFAULT_HOLD_S)
    if not 1.0 <= hold_s <= 10.0:
        raise ValueError("Hold window must be 1..10 seconds")

    kt = float(axis.motor.config.torque_constant)
    direction = int(axis.motor.config.direction)
    if not math.isfinite(kt) or kt <= 0 or direction not in (-1, 1):
        raise RuntimeError("Invalid motor torque constant or direction")
    for iq in steps:
        ideal_nm = iq * kt * direction * GEAR_RATIO
        estimated_force_n = abs(ideal_nm) / lever_m
        if estimated_force_n * 1.5 > FORCE_GAUGE_MAX_N:
            raise ValueError("Step {} A could exceed SH-100N range with margin; reduce Iq or increase lever arm".format(iq))

    print("SH-100N range: {:.3f} kgf ({:.1f} N); readings are entered as signed kgf.".format(
        FORCE_GAUGE_MAX_KGF, FORCE_GAUGE_MAX_N))
    print("One axis only: axis1. Iq cap={:.2f} A; fixture drift stop={:.1f} deg; speed stop={:.2f} output rpm.".format(
        current_limit, MAX_OUTPUT_DRIFT_DEG, MAX_OUTPUT_SPEED_RPM))
    print("Secure the output arm against the force gauge. Keep the force line perpendicular to the measured lever arm.")
    print("Tension-only line: remove slack without preloading the motor, tare the gauge, and test one torque direction per setup.")
    if input("Confirm rigid fixture, sensor zeroed, people clear, and ready? Type Y: ").strip().upper() != "Y":
        print("Cancelled; no motor command was sent.")
        return

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    base = Path(__file__).with_name("m2006_axis1_static_torque_{}".format(stamp))
    csv_path = base.with_suffix(".csv")
    json_path = base.with_suffix(".json")
    config_fields = ("control_mode", "input_mode", "torque_ramp_rate", "vel_limit",
                     "enable_current_mode_vel_limit")
    original = {name: getattr(axis.controller.config, name) for name in config_fields}
    original.update(enable_watchdog=axis.config.enable_watchdog,
                    watchdog_timeout=axis.config.watchdog_timeout)
    data = []
    samples = []
    result = "completed"
    kt_nm_per_a = kt
    try:
        axis.controller.input_vel = 0.0
        axis.controller.input_torque = 0.0
        axis.controller.config.control_mode = CONTROL_MODE_TORQUE_CONTROL
        axis.controller.config.input_mode = INPUT_MODE_TORQUE_RAMP
        axis.controller.config.torque_ramp_rate = kt * IQ_RAMP_A_PER_S
        axis.controller.config.vel_limit = min(float(original["vel_limit"]), 1.8)
        axis.controller.config.enable_current_mode_vel_limit = True
        axis.config.watchdog_timeout = 0.5
        axis.config.enable_watchdog = True
        for index, iq_target in enumerate(steps, 1):
            print("Step {}/{}: commanding Iq={:.3f} A; watch the SH-100N reading during the stable hold.".format(
                index, len(steps), iq_target), flush=True)
            axis.watchdog_feed()
            axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
            if not wait_for_state(axis, AXIS_STATE_CLOSED_LOOP_CONTROL, timeout_s=1.0):
                raise RuntimeError("axis1 failed to enter closed loop: {}".format(axis_errors(axis)))
            axis.controller.input_torque = iq_target * kt_nm_per_a * direction
            wait_and_sample(axis, iq_target, kt_nm_per_a, direction, lever_m,
                            "ramp_up", abs(iq_target) / IQ_RAMP_A_PER_S, samples)
            print("Stable hold for {:.1f} s; record the signed kgf shown by the gauge now.".format(hold_s), flush=True)
            mean_iq, mean_vel = wait_and_sample(axis, iq_target, kt_nm_per_a, direction,
                                                lever_m, "hold", hold_s, samples)
            axis.controller.input_torque = 0.0
            wait_and_sample(axis, 0.0, kt_nm_per_a, direction, lever_m,
                            "ramp_down", abs(iq_target) / IQ_RAMP_A_PER_S, samples)
            axis.requested_state = AXIS_STATE_IDLE
            if not wait_for_state(axis, AXIS_STATE_IDLE, timeout_s=2.0):
                raise RuntimeError("axis1 did not return to IDLE between steps")
            force_kgf = float(input("Enter signed average gauge reading during hold, kgf: "))
            if not math.isfinite(force_kgf) or abs(force_kgf) > FORCE_GAUGE_MAX_KGF:
                raise ValueError("Force reading outside SH-100N range")
            force_n = force_kgf * 9.80665
            actual_nm = force_n * lever_m
            ideal_nm = iq_target * kt_nm_per_a * direction * GEAR_RATIO
            data.append({"step": index, "target_Iq_A": iq_target,
                         "mean_Iq_measured_A": mean_iq, "mean_velocity_output_rpm": mean_vel,
                         "target_motor_torque_Nm": iq_target * kt_nm_per_a * direction,
                         "ideal_output_torque_Nm": ideal_nm,
                         "force_kgf_signed": force_kgf, "force_N_signed": force_n,
                         "lever_arm_m": lever_m, "actual_output_torque_Nm": actual_nm})
            print("Measured output torque = {:.5f} N*m; ideal estimate = {:.5f} N*m".format(actual_nm, ideal_nm), flush=True)
            with csv_path.open("w", newline="", encoding="utf-8-sig") as handle:
                fields = ["step", "target_Iq_A", "mean_Iq_measured_A", "mean_velocity_output_rpm",
                          "target_motor_torque_Nm", "ideal_output_torque_Nm", "force_kgf_signed",
                          "force_N_signed", "lever_arm_m", "actual_output_torque_Nm"]
                writer = csv.DictWriter(handle, fieldnames=fields)
                writer.writeheader()
                writer.writerows(data)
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

    points = [(row["ideal_output_torque_Nm"], row["actual_output_torque_Nm"]) for row in data]
    positive_points = [point for point in points if point[0] > 0]
    negative_points = [point for point in points if point[0] < 0]
    summary = {"axis": 1, "result": result, "force_gauge": "SH-100N",
               "force_gauge_range_N": FORCE_GAUGE_MAX_N, "lever_arm_m": lever_m,
               "gear_ratio": GEAR_RATIO, "motor_torque_constant_Nm_per_A": kt_nm_per_a,
               "points": data,
               "fit_all_directions": linear_fit(points),
               "fit_positive_direction": linear_fit(positive_points),
               "fit_negative_direction": linear_fit(negative_points),
               "csv": str(csv_path)}
    json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2), flush=True)
    return summary


if __name__ == "__main__":
    run_calibration()
