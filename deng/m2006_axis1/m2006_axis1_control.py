"""M2006 P36 + AS5047P SPI, single-axis bench control (axis1 only).

Run after the axis1 motor and encoder have been configured/calibrated with
2006_axis1_AS5047_SPI.py. This script does not save configuration to the board.
Velocity inputs are expressed as gearbox output rpm; encoder telemetry is rotor-side.
"""

import argparse
import csv
import inspect
import os
import time
from datetime import datetime

import odrive
from odrive import enums
from odrive.enums import (
    AXIS_STATE_CLOSED_LOOP_CONTROL,
    AXIS_STATE_IDLE,
    CONTROL_MODE_TORQUE_CONTROL,
    CONTROL_MODE_VELOCITY_CONTROL,
    CONTROL_MODE_POSITION_CONTROL,
    ENCODER_MODE_SPI_ABS_AMS,
    INPUT_MODE_PASSTHROUGH,
    INPUT_MODE_TORQUE_RAMP,
    INPUT_MODE_TRAP_TRAJ,
    INPUT_MODE_VEL_RAMP,
)


GEAR_RATIO = 36.0
M2006_OUTPUT_TORQUE_CONSTANT_NM_PER_A = 0.18
INITIAL_IQ_LIMIT_A = 1.0
IQ_RAMP_A_PER_S = 0.25
SAMPLE_PERIOD_S = 0.05
MAX_POSITION_MOVE_OUTPUT_TURNS = 1.0
MIN_RUNTIME_VEL_LIMIT_TURN_S = 21.6  # 36 output rpm at a 36:1 gearbox
STARTUP_VEL_GAIN = 0.005
STARTUP_VEL_INTEGRATOR_GAIN = 0.02
STARTUP_ACCEL_OUTPUT_RPM_S = 1.0


def connect_device(timeout_s=10.0):
    # Legacy Fibre can block on the CDC/ASCII interface before discovering Native.
    # libusb-win32 exposes the two interfaces as separate USB devices on Windows.
    path_default = inspect.signature(odrive.find_any).parameters["path"].default
    if path_default == "usb":
        import usb.core

        paths = []
        unreadable = []
        try:
            devices = list(usb.core.find(find_all=True))
        except usb.core.USBError as exc:
            raise RuntimeError("USB 枚举失败；请检查连接、接口驱动及其他程序是否占用设备") from exc
        for dev in devices:
            try:
                if (dev.idVendor, dev.idProduct) not in (
                    (0x1209, 0x0D31), (0x1209, 0x0D32), (0x1209, 0x0D33)
                ):
                    continue
                cfg = dev.get_active_configuration()
                if any(i.bInterfaceClass == 0 and i.bInterfaceSubClass == 1 for i in cfg):
                    paths.append("usb:{}:{}".format(dev.bus, dev.address))
            except usb.core.USBError:
                # A stale or inaccessible CDC device must not hide a working Native device.
                unreadable.append("{}:{}".format(dev.bus, dev.address))
                continue
        if not paths:
            if unreadable:
                raise RuntimeError(
                    "检测到 USB 设备，但无法读取接口（{}），尚未连接驱动器。"
                    "设备可能离线、被占用或存在驱动问题；请检查 USB 连接和 Native Interface 2 驱动。".format(
                        ", ".join(unreadable)
                    )
                )
            raise RuntimeError("未找到 ODrive Native USB 接口；请检查供电、USB 连接和 Interface 2 驱动")
        device = odrive.find_any(path=",".join(paths), timeout=timeout_s)
    else:
        device = odrive.find_any(timeout=timeout_s)
    if device is None:
        raise RuntimeError("连接超时（{} 秒）；请检查 Native USB 接口是否被其他程序占用".format(timeout_s))
    return device


def axis_errors(axis):
    parts = []
    for label, component, prefix in (
        ("axis", axis, "AXIS_ERROR_"),
        ("motor", axis.motor, "MOTOR_ERROR_"),
        ("encoder", axis.encoder, "ENCODER_ERROR_"),
        ("controller", axis.controller, "CONTROLLER_ERROR_"),
    ):
        error = int(component.error)
        if error:
            names = [name for name, value in vars(enums).items()
                     if name.startswith(prefix) and isinstance(value, int)
                     and value > 0 and value & (value - 1) == 0 and error & value]
            parts.append("{}=0x{:X} ({})".format(label, error, ", ".join(names) or "未知错误"))
    return "; ".join(parts)


def diagnose_axis(axis):
    print("axis1 状态={}；电机已校准={}；编码器就绪={}；mode={}；CPR={}".format(
        axis.current_state, axis.motor.is_calibrated, axis.encoder.is_ready,
        axis.encoder.config.mode, axis.encoder.config.cpr,
    ))
    print("axis1 故障：{}".format(axis_errors(axis) or "无"))
    print("转子速度={:.4f} 转/秒；vel_limit={:.3f} 转/秒".format(
        float(axis.encoder.vel_estimate), velocity_limit_motor_turn_s(axis),
    ))


def wait_for_state(axis, state, timeout_s=5.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if axis.current_state == state:
            return True
        time.sleep(0.05)
    return axis.current_state == state


def check_axis(axis):
    errors = axis_errors(axis)
    if errors:
        raise RuntimeError("axis1 有错误：{}；请先排查故障原因".format(errors))
    if axis.encoder.config.mode != ENCODER_MODE_SPI_ABS_AMS:
        raise RuntimeError("axis1 编码器不是 AS5047P/AMS SPI 模式")
    if axis.encoder.config.cpr != 2 ** 14:
        raise RuntimeError("axis1 SPI 编码器 CPR 不是 16384，请先核对配置")
    if not axis.encoder.is_ready:
        raise RuntimeError("axis1 编码器尚未就绪，请先完成偏置校准并保存")
    if axis.current_state == AXIS_STATE_CLOSED_LOOP_CONTROL:
        print("axis1 上电后已自动进入闭环。接管时会把速度/力矩指令归零并退出闭环。")
        rotor_vel = float(axis.encoder.vel_estimate)
        print("编码器估算速度：{:.4f} 转/秒（输出轴约 {:.3f} rpm）".format(
            rotor_vel, rotor_vel * 60.0 / GEAR_RATIO
        ))
        if input("确认电机机械上已停稳，且可以释放保持力？输入 Y 继续: ").strip().upper() != "Y":
            raise RuntimeError("已取消；axis1 保持当前状态")
        axis.controller.input_vel = 0.0
        axis.controller.input_torque = 0.0
        axis.controller.input_pos = float(axis.encoder.pos_estimate)
        axis.requested_state = AXIS_STATE_IDLE
        if not wait_for_state(axis, AXIS_STATE_IDLE):
            raise RuntimeError("axis1 未能切到 IDLE，请检查错误状态")
    elif axis.current_state != AXIS_STATE_IDLE:
        raise RuntimeError(
            "axis1 当前状态不支持本程序；请先处理状态={}。".format(
                axis.current_state
            )
        )


def make_log_file():
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "m2006_axis1_{}.csv".format(stamp),
    )


class CsvLogger:
    def __init__(self, axis):
        self.path = make_log_file()
        self.file = open(self.path, "w", newline="", encoding="utf-8-sig")
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            "elapsed_s",
            "mode",
            "command",
            "position_rotor_turn",
            "velocity_rotor_turn_s",
            "velocity_output_rpm",
            "Iq_setpoint_A",
            "Iq_measured_A",
            "motor_torque_estimate_Nm",
            "output_torque_estimate_DJI_Kt_Nm",
        ])
        self.axis = axis
        self.start = time.monotonic()

    def sample(self, mode, command):
        motor = self.axis.motor
        current = motor.current_control
        rotor_vel = float(self.axis.encoder.vel_estimate)
        iq = float(current.Iq_measured)
        kt = float(motor.config.torque_constant)
        elapsed = time.monotonic() - self.start
        self.writer.writerow([
            "{:.3f}".format(elapsed),
            mode,
            "{:.6f}".format(command),
            "{:.6f}".format(float(self.axis.encoder.pos_estimate)),
            "{:.6f}".format(rotor_vel),
            "{:.3f}".format(rotor_vel * 60.0 / GEAR_RATIO),
            "{:.6f}".format(float(current.Iq_setpoint)),
            "{:.6f}".format(iq),
            "{:.6f}".format(iq * kt),
            "{:.6f}".format(iq * M2006_OUTPUT_TORQUE_CONSTANT_NM_PER_A),
        ])
        self.file.flush()

    def close(self):
        self.file.close()


def collect(axis, logger, mode, command, duration_s):
    deadline = time.monotonic() + duration_s
    while time.monotonic() < deadline:
        if axis.error != 0:
            raise RuntimeError(
                "axis1 fault during operation: {}".format(
                    axis_errors(axis) or "no error bits read"
                )
            )
        logger.sample(mode, command)
        time.sleep(SAMPLE_PERIOD_S)


def enter_closed_loop(axis, control_mode, input_mode):
    axis.controller.input_vel = 0.0
    axis.controller.input_torque = 0.0
    axis.controller.config.control_mode = control_mode
    axis.controller.config.input_mode = input_mode
    axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
    if not wait_for_state(axis, AXIS_STATE_CLOSED_LOOP_CONTROL):
        axis.requested_state = AXIS_STATE_IDLE
        raise RuntimeError("axis1 未能进入闭环，请检查错误状态和校准结果")


def leave_closed_loop(axis):
    # Remove both possible setpoints before disarming, regardless of the mode used.
    axis.controller.input_vel = 0.0
    axis.controller.input_torque = 0.0
    axis.requested_state = AXIS_STATE_IDLE
    wait_for_state(axis, AXIS_STATE_IDLE)


def velocity_limit_motor_turn_s(axis):
    return abs(float(axis.controller.config.vel_limit))


def run_constant_speed(axis, logger):
    output_rpm = float(input("恒速目标（减速箱输出轴 rpm，建议先 1-3 rpm）: "))
    duration_s = float(input("保持时间（秒）: "))
    if duration_s <= 0.0:
        raise ValueError("保持时间必须大于 0")
    motor_turn_s = output_rpm * GEAR_RATIO / 60.0
    if abs(motor_turn_s) > velocity_limit_motor_turn_s(axis):
        raise ValueError("目标超过 axis1 当前 vel_limit；请降低目标或先核对限速配置")

    original_gains = (
        float(axis.controller.config.vel_gain),
        float(axis.controller.config.vel_integrator_gain),
        float(axis.controller.config.vel_ramp_rate),
        float(axis.controller.config.inertia),
    )
    axis.controller.config.vel_gain = STARTUP_VEL_GAIN
    axis.controller.config.vel_integrator_gain = STARTUP_VEL_INTEGRATOR_GAIN
    axis.controller.config.vel_ramp_rate = STARTUP_ACCEL_OUTPUT_RPM_S * GEAR_RATIO / 60.0
    axis.controller.config.inertia = 0.0
    try:
        enter_closed_loop(axis, CONTROL_MODE_VELOCITY_CONTROL, INPUT_MODE_VEL_RAMP)
        axis.controller.input_vel = motor_turn_s
        collect(axis, logger, "constant_speed", output_rpm, duration_s)
    finally:
        try:
            leave_closed_loop(axis)
        finally:
            (axis.controller.config.vel_gain,
             axis.controller.config.vel_integrator_gain,
             axis.controller.config.vel_ramp_rate,
             axis.controller.config.inertia) = original_gains


def run_velocity_ramp(axis, logger):
    output_rpm = float(input("目标输出轴转速（rpm，建议先 1-3 rpm）: "))
    accel_rpm_s = abs(float(input("加/减速度（输出轴 rpm/s；固件使用同一个斜坡值）: ")))
    hold_s = float(input("目标转速保持时间（秒）: "))
    if accel_rpm_s <= 0.0 or hold_s <= 0.0:
        raise ValueError("加/减速度和保持时间必须大于 0")
    motor_turn_s = output_rpm * GEAR_RATIO / 60.0
    if abs(motor_turn_s) > velocity_limit_motor_turn_s(axis):
        raise ValueError("目标超过 axis1 当前 vel_limit；请降低目标或先核对限速配置")

    motor_accel_turn_s2 = accel_rpm_s * GEAR_RATIO / 60.0
    axis.controller.config.vel_ramp_rate = motor_accel_turn_s2
    # No inertia feed-forward until the load inertia has been measured.
    axis.controller.config.inertia = 0.0
    enter_closed_loop(axis, CONTROL_MODE_VELOCITY_CONTROL, INPUT_MODE_VEL_RAMP)
    try:
        axis.controller.input_vel = motor_turn_s
        ramp_time_s = abs(motor_turn_s) / motor_accel_turn_s2
        collect(axis, logger, "velocity_ramp_up", output_rpm, ramp_time_s + hold_s)
        axis.controller.input_vel = 0.0
        stop_deadline = time.monotonic() + max(5.0, ramp_time_s + 2.0)
        while time.monotonic() < stop_deadline:
            logger.sample("velocity_ramp_down", output_rpm)
            if abs(float(axis.encoder.vel_estimate)) < 0.02:
                break
            if axis.error != 0:
                raise RuntimeError("减速时 axis1 报错：{}".format(axis_errors(axis)))
            time.sleep(SAMPLE_PERIOD_S)
    finally:
        leave_closed_loop(axis)


def run_iq_steps(axis, logger):
    values = [float(item.strip()) for item in input(
        "Iq 目标序列（A，逗号分隔；初次建议 0.2,0.4,0.6）: "
    ).split(",") if item.strip()]
    hold_s = float(input("每档保持时间（秒，建议 1-3 秒）: "))
    if hold_s <= 0.0:
        raise ValueError("保持时间必须大于 0")
    kt = float(axis.motor.config.torque_constant)
    direction = int(axis.motor.config.direction)
    current_limit = min(float(axis.motor.effective_current_lim), INITIAL_IQ_LIMIT_A)
    if kt <= 0.0:
        raise ValueError("torque_constant 必须大于 0；请先配置 M2006 转子侧参数")
    if not values:
        raise ValueError("没有输入 Iq 目标")
    for iq in values:
        if abs(iq) > current_limit:
            raise ValueError("Iq={} A 超过本脚本初测限制 {:.2f} A".format(iq, current_limit))

    print("电流档位将以 {:.2f} A/s 平滑升降。".format(IQ_RAMP_A_PER_S))
    if input("确认电机固定、测力装置就位且人员远离旋转件后输入 Y: ").strip().upper() != "Y":
        print("已取消 Iq 测量")
        return
    axis.controller.config.torque_ramp_rate = kt * IQ_RAMP_A_PER_S
    enter_closed_loop(axis, CONTROL_MODE_TORQUE_CONTROL, INPUT_MODE_TORQUE_RAMP)
    try:
        for iq in values:
            # Firmware applies motor.config.direction while converting torque to Iq.
            axis.controller.input_torque = iq * kt * direction
            ramp_up_s = abs(iq) / IQ_RAMP_A_PER_S
            collect(axis, logger, "Iq_ramp_up", iq, ramp_up_s)
            collect(axis, logger, "fixed_Iq", iq, hold_s)
            measured = float(axis.motor.current_control.Iq_measured)
            output_torque_est = measured * M2006_OUTPUT_TORQUE_CONSTANT_NM_PER_A
            print(
                "目标 Iq={:.3f} A，实测 Iq={:.3f} A，DJI Kt估算输出扭矩={:.4f} N·m".format(
                    iq, measured, output_torque_est
                )
            )
            print("若有外部扭矩计，请记录该档实测 N·m；当前日志保存电流和估算值。")
            axis.controller.input_torque = 0.0
            ramp_down_s = abs(iq) / IQ_RAMP_A_PER_S
            collect(axis, logger, "Iq_ramp_to_zero", 0.0, ramp_down_s)
    finally:
        leave_closed_loop(axis)


def run_position_step(axis, logger):
    """Move by a bounded output-shaft angle using the manual's trap trajectory mode."""
    delta_output_turns = float(input("相对目标位移（减速箱输出轴圈数，范围 ±1 圈）: "))
    if abs(delta_output_turns) > MAX_POSITION_MOVE_OUTPUT_TURNS:
        raise ValueError("位移超过脚本单次 ±1 输出轴圈的限制")
    vel_output_rpm = abs(float(input("轨迹最大输出轴速度（rpm，建议先 1-3）: ")))
    accel_output_rpm_s = abs(float(input("加/减速度（输出轴 rpm/s，建议先 1-3）: ")))
    if vel_output_rpm <= 0 or accel_output_rpm_s <= 0:
        raise ValueError("速度和加速度必须大于 0")

    current_turn = float(axis.encoder.pos_estimate)
    target_turn = current_turn + delta_output_turns * GEAR_RATIO
    max_vel_turn_s = vel_output_rpm * GEAR_RATIO / 60.0
    if max_vel_turn_s > velocity_limit_motor_turn_s(axis):
        raise ValueError("轨迹速度超过 axis1 当前 vel_limit")
    axis.trap_traj.config.vel_limit = max_vel_turn_s
    axis.trap_traj.config.accel_limit = accel_output_rpm_s * GEAR_RATIO / 60.0
    axis.trap_traj.config.decel_limit = accel_output_rpm_s * GEAR_RATIO / 60.0

    enter_closed_loop(axis, CONTROL_MODE_POSITION_CONTROL, INPUT_MODE_TRAP_TRAJ)
    try:
        axis.controller.input_pos = target_turn
        deadline = time.monotonic() + max(5.0, abs(delta_output_turns) * 60.0 / vel_output_rpm + 5.0)
        while time.monotonic() < deadline:
            if axis.error != 0:
                raise RuntimeError("位置运动中 axis1 报错：{}".format(axis_errors(axis)))
            logger.sample("position_trap", delta_output_turns)
            remaining = abs(target_turn - float(axis.encoder.pos_estimate))
            if remaining < 0.02:
                break
            time.sleep(SAMPLE_PERIOD_S)
        else:
            raise TimeoutError("位置运动超时，已请求退出闭环")
    finally:
        leave_closed_loop(axis)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diagnose", action="store_true", help="只读取连接和 axis1 状态，不发送控制指令")
    args = parser.parse_args()
    print("连接双路 Deng FOC；本程序只操作 axis1（M2006）。")
    try:
        device = connect_device()
        axis = device.axis1
        if args.diagnose:
            diagnose_axis(axis)
            return
        check_axis(axis)
    except Exception as exc:
        print("axis1 未准备好：{}".format(exc))
        return
    print("AS5047P SPI ready；CPR={}；CS GPIO{}。".format(
        axis.encoder.config.cpr, axis.encoder.config.abs_spi_cs_gpio_pin
    ))
    configured_vel_limit = float(axis.controller.config.vel_limit)
    runtime_vel_limit = max(configured_vel_limit, MIN_RUNTIME_VEL_LIMIT_TURN_S)
    if runtime_vel_limit != configured_vel_limit:
        axis.controller.config.vel_limit = runtime_vel_limit
        print("本次速度上限临时设为 {:.1f} rotor turn/s（输出轴约 {:.1f} rpm）；不保存到板上。".format(
            runtime_vel_limit, runtime_vel_limit * 60.0 / GEAR_RATIO
        ))
    print("M2006 输出速度=转子编码器速度/36；当前 vel_limit={:.3f} 转/秒。".format(
        velocity_limit_motor_turn_s(axis)
    ))
    print("固定 Iq 初测上限：{:.1f} A；最大持续输出扭矩规格：1 N·m。".format(
        min(float(axis.motor.effective_current_lim), INITIAL_IQ_LIMIT_A)
    ))

    while True:
        print("\n1 恒速；2 速度斜坡；3 Iq 力矩分档；4 位置梯形轨迹；q 退出")
        choice = input("选择: ").strip().lower()
        if choice == "q":
            break
        if choice not in ("1", "2", "3", "4"):
            print("无效选择")
            continue

        logger = CsvLogger(axis)
        try:
            if choice == "1":
                run_constant_speed(axis, logger)
            elif choice == "2":
                run_velocity_ramp(axis, logger)
            elif choice == "3":
                run_iq_steps(axis, logger)
            else:
                run_position_step(axis, logger)
        except KeyboardInterrupt:
            print("收到中断，正在把指令归零并退出闭环。")
            leave_closed_loop(axis)
        except Exception as exc:
            print("本次运行停止：{}".format(exc))
            if axis.current_state == AXIS_STATE_CLOSED_LOOP_CONTROL:
                leave_closed_loop(axis)
        finally:
            logger.close()
            print("本次数据已写入：{}".format(logger.path))


if __name__ == "__main__":
    main()
