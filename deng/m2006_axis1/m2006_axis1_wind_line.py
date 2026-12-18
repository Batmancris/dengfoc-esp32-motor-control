"""Simple axis1 speed jog to take up line slack; Enter stops the motor."""
import threading
import time

from odrive.enums import CONTROL_MODE_VELOCITY_CONTROL, INPUT_MODE_VEL_RAMP
from m2006_dual_control import (
    AXIS_STATE_CLOSED_LOOP_CONTROL, AXIS_STATE_IDLE, GEAR_RATIO,
    INITIAL_IQ_LIMIT_A, axis_errors, connect_device, validate_axis, wait_for_state,
)


def run():
    device = connect_device()
    axis = device.axis1
    if int(device.axis0.current_state) != AXIS_STATE_IDLE:
        raise RuntimeError("axis0 must stay IDLE")
    validate_axis(axis, "1")

    rpm = float(input("输出轴速度 rpm（正负选方向）[18]: ").strip() or "18")
    accel = float(input("加速度 rpm/s [6]: ").strip() or "6")
    duration = float(input("最长运行秒 [60]: ").strip() or "60")
    if rpm == 0 or abs(rpm) > 18 or accel <= 0 or duration <= 0:
        raise ValueError("速度绝对值不能超过 18 rpm；加速度和运行时间需大于 0")

    cfg = axis.controller.config
    saved = (float(cfg.vel_ramp_rate), float(cfg.vel_limit),
             float(axis.motor.config.current_lim), float(axis.config.watchdog_timeout),
             bool(axis.config.enable_watchdog))
    motor_rps = rpm * GEAR_RATIO / 60.0
    motor_accel = accel * GEAR_RATIO / 60.0
    current_limit = min(INITIAL_IQ_LIMIT_A, float(axis.motor.effective_current_lim), saved[2])
    stop = threading.Event()

    def wait_for_enter():
        input("\n线刚好绷直时按 Enter 停止：")
        stop.set()

    try:
        cfg.vel_ramp_rate = motor_accel
        cfg.vel_limit = max(saved[1], abs(motor_rps) * 1.25)
        axis.motor.config.current_lim = current_limit
        cfg.control_mode = CONTROL_MODE_VELOCITY_CONTROL
        cfg.input_mode = INPUT_MODE_VEL_RAMP
        axis.controller.input_vel = 0.0
        axis.controller.input_torque = 0.0
        # ODrive v3 watchdog setup order: timeout, feed, enable.
        axis.config.watchdog_timeout = 5.0
        axis.watchdog_feed()
        axis.config.enable_watchdog = True
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        if not wait_for_state(axis, AXIS_STATE_CLOSED_LOOP_CONTROL, timeout_s=2.0):
            raise RuntimeError("axis1 未进入闭环：{}".format(axis_errors(axis) or "无错误位"))
        axis.watchdog_feed()
        axis.controller.input_vel = motor_rps

        threading.Thread(target=wait_for_enter, daemon=True).start()
        print("收线中：目标 {:.3f} rpm，限流 {:.2f} A，Enter 停止，最长 {:.0f} 秒。".format(
            rpm, current_limit, duration), flush=True)
        end = time.monotonic() + duration
        next_print = 0.0
        while not stop.is_set() and time.monotonic() < end:
            axis.watchdog_feed()
            errors = axis_errors(axis)
            if errors or int(axis.current_state) != AXIS_STATE_CLOSED_LOOP_CONTROL:
                raise RuntimeError("axis1 停止：{}".format(errors or axis.current_state))
            now = time.monotonic()
            if now >= next_print:
                speed = float(axis.encoder.vel_estimate) * 60.0 / GEAR_RATIO
                iq = float(axis.motor.current_control.Iq_measured)
                print("\r速度={:+.2f} rpm  Iq={:+.2f} A".format(speed, iq), end="", flush=True)
                next_print = now + 0.25
            stop.wait(0.05)
    finally:
        try:
            # Slow the target gently on startup, but stop quickly when Enter is pressed.
            cfg.vel_ramp_rate = 36.0 * GEAR_RATIO / 60.0
            axis.controller.input_vel = 0.0
            # Let the configured velocity ramp slow the output before disarming.
            deadline = time.monotonic() + min(8.0, abs(rpm) / accel + 1.5)
            while (int(axis.current_state) == AXIS_STATE_CLOSED_LOOP_CONTROL
                   and time.monotonic() < deadline):
                axis.watchdog_feed()
                if abs(float(axis.encoder.vel_estimate)) < 0.1:
                    break
                time.sleep(0.05)
            axis.controller.input_torque = 0.0
            axis.config.enable_watchdog = False
            axis.requested_state = AXIS_STATE_IDLE
            if not wait_for_state(axis, AXIS_STATE_IDLE, timeout_s=2.0):
                raise RuntimeError("axis1 未回到 IDLE")
        finally:
            cfg.vel_ramp_rate = saved[0]
            cfg.vel_limit = saved[1]
            axis.motor.config.current_lim = saved[2]
            axis.config.watchdog_timeout = saved[3]
            axis.config.enable_watchdog = saved[4]

    print("\naxis1 已停止并回到 IDLE。")


if __name__ == "__main__":
    run()
