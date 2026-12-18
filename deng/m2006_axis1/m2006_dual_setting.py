"""DengFOC dual-axis setup and control for two M2006 + AS5047P SPI encoders.

The M2006 motor values follow 2006_axis1_AS5047_SPI.py. Axis0 uses SPI CS GPIO5
and axis1 uses SPI CS GPIO6 (verify the PCB revision before applying settings).
Run parameter setup, save and reboot, then run calibration one axis at a time.
This program never clears errors automatically and never saves without asking.
"""

import math
import sys
import time

import odrive
from odrive.enums import (
    AXIS_STATE_CLOSED_LOOP_CONTROL,
    AXIS_STATE_ENCODER_OFFSET_CALIBRATION,
    AXIS_STATE_IDLE,
    AXIS_STATE_MOTOR_CALIBRATION,
    CONTROL_MODE_POSITION_CONTROL,
    CONTROL_MODE_TORQUE_CONTROL,
    CONTROL_MODE_VELOCITY_CONTROL,
    ENCODER_MODE_SPI_ABS_AMS,
    INPUT_MODE_PASSTHROUGH,
    INPUT_MODE_TORQUE_RAMP,
    INPUT_MODE_TRAP_TRAJ,
    INPUT_MODE_VEL_RAMP,
    MOTOR_TYPE_HIGH_CURRENT,
)
from odrive.utils import dump_errors

from m2006_axis1_control import axis_errors, connect_device, wait_for_state


GEAR_RATIO = 36.0
M2006_ROTOR_KV = 32.96 * GEAR_RATIO
M2006_TORQUE_CONSTANT = 8.27 / M2006_ROTOR_KV
MAX_INITIAL_IQ_A = 1.0
IQ_RAMP_A_PER_S = 0.25
SAMPLE_PERIOD_S = 0.05
MAX_POSITION_OUTPUT_TURNS = 1.0
DEFAULT_OUTPUT_ACCEL_RPM_S = 1.0

AXIS_SPECS = {
    "0": {"name": "axis0", "cs_gpio": 5},
    "1": {"name": "axis1", "cs_gpio": 6},
}

MODE_CHOICES = {
    "0": ("速度直接", CONTROL_MODE_VELOCITY_CONTROL, INPUT_MODE_PASSTHROUGH),
    "1": ("速度爬升", CONTROL_MODE_VELOCITY_CONTROL, INPUT_MODE_VEL_RAMP),
    "2": ("位置直接", CONTROL_MODE_POSITION_CONTROL, INPUT_MODE_PASSTHROUGH),
    "3": ("位置梯形轨迹", CONTROL_MODE_POSITION_CONTROL, INPUT_MODE_TRAP_TRAJ),
    "4": ("力矩直接", CONTROL_MODE_TORQUE_CONTROL, INPUT_MODE_PASSTHROUGH),
    "5": ("力矩爬升", CONTROL_MODE_TORQUE_CONTROL, INPUT_MODE_TORQUE_RAMP),
}

# Board settings copied from the M2006 single-axis file. These are global to
# the board and are only written after an explicit "b" action and confirmation.
BOARD_PARAMETER = {
    "brake_resistance": 0.0,
    "dc_max_positive_current": 25.0,
    "dc_max_negative_current": -15.0,
    "dc_bus_undervoltage_trip_level": 8.0,
    "dc_bus_overvoltage_trip_level": 30.0,
    "max_regen_current": 14.0,
}


def get_axis(device, axis_id):
    if axis_id not in AXIS_SPECS:
        raise ValueError("axis must be 0 or 1")
    return getattr(device, AXIS_SPECS[axis_id]["name"])


def describe_axis(device, axis_id):
    axis = get_axis(device, axis_id)
    return (
        "axis{} state={} errors={} motor_calibrated={} encoder_ready={} "
        "encoder_mode={} CPR={} CS_GPIO={} vel_limit={:.3f} turn/s"
    ).format(
        axis_id,
        int(axis.current_state),
        axis_errors(axis) or "none",
        bool(axis.motor.is_calibrated),
        bool(axis.encoder.is_ready),
        int(axis.encoder.config.mode),
        int(axis.encoder.config.cpr),
        int(axis.encoder.config.abs_spi_cs_gpio_pin),
        float(axis.controller.config.vel_limit),
    )


def diagnose(device):
    print("Vbus={:.3f} V; serial={}".format(
        float(device.vbus_voltage), getattr(device, "serial_number", "unknown")
    ))
    for axis_id in ("0", "1"):
        print(describe_axis(device, axis_id))
    dump_errors(device)


def require_both_axes_idle_clear(device):
    for axis_id in ("0", "1"):
        axis = get_axis(device, axis_id)
        errors = axis_errors(axis)
        if errors:
            raise RuntimeError("axis{} has latched faults: {}".format(axis_id, errors))
        if int(axis.current_state) != AXIS_STATE_IDLE:
            raise RuntimeError(
                "axis{} is not IDLE (state={}); stop both axes first".format(
                    axis_id, int(axis.current_state)
                )
            )


def configure_mode(axis, mode_id):
    label, control_mode, input_mode = MODE_CHOICES[mode_id]
    axis.controller.config.control_mode = control_mode
    axis.controller.config.input_mode = input_mode

    # Conservative M2006 defaults in rotor-side ODrive units.
    axis.controller.config.vel_ramp_rate = (
        DEFAULT_OUTPUT_ACCEL_RPM_S * GEAR_RATIO / 60.0
    )
    axis.controller.config.torque_ramp_rate = (
        float(axis.motor.config.torque_constant) * IQ_RAMP_A_PER_S
    )
    axis.trap_traj.config.vel_limit = 30.0
    axis.trap_traj.config.accel_limit = 0.6
    axis.trap_traj.config.decel_limit = 0.6
    print("已选择：{}。".format(label))


def configure_axis(device, axis_id):
    require_both_axes_idle_clear(device)
    axis = get_axis(device, axis_id)
    cs_gpio = AXIS_SPECS[axis_id]["cs_gpio"]
    print(
        "准备设置 axis{}：M2006 P36 + AS5047P SPI，CS=GPIO{}。".format(
            axis_id, cs_gpio
        )
    )
    if input("确认板卡版本的 axis{} SPI CS 确为 GPIO{}？输入 Y 继续: ".format(
        axis_id, cs_gpio
    )).strip().upper() != "Y":
        print("未修改参数。请先核对板卡版本/原理图。")
        return False
    print("按 0-5 选择该轴保存的控制/输入模式：")
    print("0 速度直接 | 1 速度爬升 | 2 位置直接 | 3 位置梯形轨迹 | "
          "4 力矩直接 | 5 力矩爬升")
    mode_id = input("模式: ").strip()
    if mode_id not in MODE_CHOICES:
        raise ValueError("无效模式；未修改参数，请重新运行并选择 0-5")

    motor = axis.motor.config
    motor.pole_pairs = 7
    motor.motor_type = MOTOR_TYPE_HIGH_CURRENT
    motor.current_lim = 3.0
    motor.calibration_current = 1.0
    motor.resistance_calib_max_voltage = 1.0
    motor.requested_current_range = 80.0
    motor.torque_constant = M2006_TORQUE_CONSTANT

    encoder = axis.encoder.config
    encoder.mode = ENCODER_MODE_SPI_ABS_AMS
    encoder.cpr = 2 ** 14
    encoder.abs_spi_cs_gpio_pin = cs_gpio
    encoder.bandwidth = 3000.0
    encoder.calib_range = 0.2

    lockin = axis.config.calibration_lockin
    lockin.current = 1.0
    lockin.ramp_distance = math.pi
    lockin.ramp_time = 0.4
    lockin.accel = 5.0
    lockin.vel = 5.0

    controller = axis.controller.config
    controller.vel_gain = 0.015
    controller.pos_gain = 20.0
    controller.vel_integrator_gain = 2.5

    # SPI calibration results are explicitly marked pre-calibrated only after
    # the c0/c1 calibration action succeeds.
    motor.pre_calibrated = False
    encoder.pre_calibrated = False
    axis.config.startup_motor_calibration = False
    axis.config.startup_encoder_offset_calibration = False

    print("参数已写入 RAM：pole_pairs=7, Kv_rotor={:.2f}, Kt={:.6f} Nm/A, "
          "current_lim=3 A, calibration_current=1 A, SPI=257, CPR=16384, "
          "CS=GPIO{}。".format(
              M2006_ROTOR_KV, M2006_TORQUE_CONSTANT, cs_gpio
          ))
    print("No fixed 5 turn/s velocity cap is written; control uses a temporary target-based threshold.")
    configure_mode(axis, mode_id)
    return True


def run_calibration(axis, state, label, timeout_s=45.0):
    require_both_axes_idle_clear(DEVICE)
    try:
        axis.requested_state = state
        if not wait_for_state(axis, state, timeout_s=3.0):
            raise RuntimeError(
                "{} 未进入校准状态；errors={}".format(
                    label, axis_errors(axis) or "none"
                )
            )
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            errors = axis_errors(axis)
            if errors:
                raise RuntimeError("{} failed: {}".format(label, errors))
            if int(axis.current_state) == AXIS_STATE_IDLE:
                return
            time.sleep(0.05)
        raise TimeoutError("{} 超时。".format(label))
    except BaseException:
        try:
            axis.requested_state = AXIS_STATE_IDLE
            wait_for_state(axis, AXIS_STATE_IDLE, timeout_s=5.0)
        except Exception as stop_error:
            print("请求 axis 回到 IDLE 时失败：{}".format(stop_error))
        raise


def calibrate_axis(device, axis_id):
    require_both_axes_idle_clear(device)
    axis = get_axis(device, axis_id)
    expected_cs = AXIS_SPECS[axis_id]["cs_gpio"]
    enc = axis.encoder.config
    if (int(enc.mode) != ENCODER_MODE_SPI_ABS_AMS or int(enc.cpr) != 2 ** 14
            or int(enc.abs_spi_cs_gpio_pin) != expected_cs):
        raise RuntimeError(
            "axis{} SPI 参数不匹配；需先设置、保存并重启（期望 mode=257, "
            "CPR=16384, CS=GPIO{}）".format(axis_id, expected_cs)
        )
    if input(
        "确认 axis{} 电机空载、轴周围无人且可安全转动；准备电机校准？输入 Y: "
        .format(axis_id)
    ).strip().upper() != "Y":
        print("已取消。")
        return False

    axis.motor.config.pre_calibrated = False
    run_calibration(axis, AXIS_STATE_MOTOR_CALIBRATION, "axis{} motor calibration".format(axis_id))
    if not axis.motor.is_calibrated:
        raise RuntimeError("axis{} 电机校准结束但 is_calibrated=False".format(axis_id))
    axis.motor.config.pre_calibrated = True
    axis.config.startup_motor_calibration = False
    print("axis{} 电机校准完成：R={:.6g} Ohm, L={:.6g} H".format(
        axis_id, float(axis.motor.config.phase_resistance),
        float(axis.motor.config.phase_inductance)
    ))

    if input(
        "准备 axis{} SPI 编码器偏置校准？这一步电机将转动；输入 Y: "
        .format(axis_id)
    ).strip().upper() != "Y":
        print("已停止在电机校准后；编码器尚未标记为已校准。")
        return True

    enc.pre_calibrated = False
    distance = float(enc.calib_scan_distance)
    omega = float(enc.calib_scan_omega)
    cpr = int(enc.cpr)
    pole_pairs = int(axis.motor.config.pole_pairs)
    tolerance = float(enc.calib_range)
    if (not all(math.isfinite(v) and v > 0 for v in (distance, omega))
            or cpr <= 0 or pole_pairs <= 0
            or not math.isfinite(tolerance) or not 0 <= tolerance < 1):
        raise RuntimeError("axis{} encoder scan/calib_range 参数无效".format(axis_id))

    timeout_s = max(45.0, 1.0 + 2.0 * distance / omega + 10.0)
    run_calibration(
        axis, AXIS_STATE_ENCODER_OFFSET_CALIBRATION,
        "axis{} SPI encoder offset calibration".format(axis_id), timeout_s,
    )
    response = float(axis.encoder.calib_scan_response)
    expected = distance * cpr / (2.0 * math.pi * pole_pairs)
    if (not axis.encoder.is_ready
            or int(axis.motor.config.direction) not in (-1, 1)
            or not math.isfinite(response) or response <= 0
            or abs(response - expected) / expected > tolerance):
        raise RuntimeError(
            "axis{} 编码器校准结果未通过检查：ready={}, response={:.3f}, "
            "expected={:.3f}, direction={}".format(
                axis_id, bool(axis.encoder.is_ready), response, expected,
                int(axis.motor.config.direction)
            )
        )
    enc.pre_calibrated = True
    axis.config.startup_encoder_offset_calibration = False
    print("axis{} SPI 校准通过：response={:.2f}, expected={:.2f}, "
          "offset={}, direction={}".format(
              axis_id, response, expected, int(enc.offset),
              int(axis.motor.config.direction)
          ))
    return True


def require_axis_ready(device, axis_id):
    require_both_axes_idle_clear(device)
    axis = get_axis(device, axis_id)
    spec = AXIS_SPECS[axis_id]
    if not axis.motor.is_calibrated or not axis.encoder.is_ready:
        raise RuntimeError("axis{} motor/encoder 尚未完成校准".format(axis_id))
    if (int(axis.encoder.config.mode) != ENCODER_MODE_SPI_ABS_AMS
            or int(axis.encoder.config.cpr) != 2 ** 14
            or int(axis.encoder.config.abs_spi_cs_gpio_pin) != spec["cs_gpio"]):
        raise RuntimeError("axis{} SPI mode/CPR/CS 不符合本脚本配置".format(axis_id))
    return axis


def enter_closed_loop(axis):
    axis.controller.input_vel = 0.0
    axis.controller.input_torque = 0.0
    axis.controller.input_pos = float(axis.encoder.pos_estimate)
    axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
    if not wait_for_state(axis, AXIS_STATE_CLOSED_LOOP_CONTROL, timeout_s=5.0):
        raise RuntimeError("未能进入闭环：{}".format(axis_errors(axis) or "no error bits"))


def leave_closed_loop(axis):
    try:
        axis.controller.input_vel = 0.0
        axis.controller.input_torque = 0.0
        axis.controller.input_pos = float(axis.encoder.pos_estimate)
        axis.requested_state = AXIS_STATE_IDLE
        if not wait_for_state(axis, AXIS_STATE_IDLE, timeout_s=5.0):
            print("停止请求后未确认回到 IDLE；当前错误：{}".format(axis_errors(axis) or "none"))
    except Exception as exc:
        print("退出闭环时遇到错误：{}".format(exc))


def monitor(axis, duration_s):
    deadline = time.monotonic() + duration_s
    while time.monotonic() < deadline:
        errors = axis_errors(axis)
        if errors:
            raise RuntimeError("运行中故障：{}".format(errors))
        time.sleep(SAMPLE_PERIOD_S)


def set_transient_velocity_limit(axis, target_turn_s):
    old_limit = float(axis.controller.config.vel_limit)
    axis.controller.config.vel_limit = max(0.5, abs(float(target_turn_s)) * 1.25)
    return old_limit


def run_velocity(axis, mode_id):
    target_rpm = float(input("输出轴目标速度 rpm（可负向）: "))
    duration_s = float(input("保持秒数: "))
    if duration_s <= 0:
        raise ValueError("保持时间必须大于 0")
    target_turn_s = target_rpm * GEAR_RATIO / 60.0
    original_vel_limit = float(axis.controller.config.vel_limit)
    accel = None
    if mode_id == "1":
        accel = abs(float(input("输出轴加速度 rpm/s（建议先 1）: ")))
        if accel <= 0:
            raise ValueError("加速度必须大于 0")
        axis.controller.config.vel_ramp_rate = accel * GEAR_RATIO / 60.0
    set_transient_velocity_limit(axis, target_turn_s)
    try:
        enter_closed_loop(axis)
        axis.controller.input_vel = target_turn_s
        monitor(axis, duration_s)
        axis.controller.input_vel = 0.0
        if mode_id == "1":
            stop_deadline = time.monotonic() + max(5.0, abs(target_rpm) / max(accel, 0.1) + 2.0)
            while time.monotonic() < stop_deadline:
                if axis_errors(axis):
                    raise RuntimeError("减速中故障：{}".format(axis_errors(axis)))
                if abs(float(axis.encoder.vel_estimate)) < 0.02:
                    break
                time.sleep(SAMPLE_PERIOD_S)
    finally:
        try:
            leave_closed_loop(axis)
        finally:
            axis.controller.config.vel_limit = original_vel_limit


def run_position(axis, mode_id):
    delta_output_turns = float(input("相对输出轴位移圈数（范围 ±1）: "))
    if abs(delta_output_turns) > MAX_POSITION_OUTPUT_TURNS or delta_output_turns == 0:
        raise ValueError("位移需在 ±1 输出轴圈以内且不能为 0")
    target_turn = float(axis.encoder.pos_estimate) + delta_output_turns * GEAR_RATIO
    if mode_id == "3":
        speed_rpm = abs(float(input("轨迹最大输出轴速度 rpm（建议 1-3）: ")))
        accel_rpm_s = abs(float(input("加/减速度 rpm/s（建议 1-3）: ")))
        if speed_rpm <= 0 or accel_rpm_s <= 0:
            raise ValueError("轨迹速度和加速度必须大于 0")
        speed_turn_s = speed_rpm * GEAR_RATIO / 60.0
        original_vel_limit = float(axis.controller.config.vel_limit)
        set_transient_velocity_limit(axis, speed_turn_s)
        axis.trap_traj.config.vel_limit = speed_turn_s
        axis.trap_traj.config.accel_limit = accel_rpm_s * GEAR_RATIO / 60.0
        axis.trap_traj.config.decel_limit = accel_rpm_s * GEAR_RATIO / 60.0
        timeout_s = abs(delta_output_turns) * 60.0 / speed_rpm + 10.0
    else:
        original_vel_limit = float(axis.controller.config.vel_limit)
        set_transient_velocity_limit(axis, 30.0)
        timeout_s = 15.0
    try:
        enter_closed_loop(axis)
        axis.controller.input_pos = target_turn
        deadline = time.monotonic() + max(5.0, timeout_s)
        while time.monotonic() < deadline:
            errors = axis_errors(axis)
            if errors:
                raise RuntimeError("位置运行故障：{}".format(errors))
            remaining = abs(target_turn - float(axis.encoder.pos_estimate))
            if remaining < 0.02:
                break
            time.sleep(SAMPLE_PERIOD_S)
        else:
            raise TimeoutError("位置运行超时")
    finally:
        try:
            leave_closed_loop(axis)
        finally:
            axis.controller.config.vel_limit = original_vel_limit


def run_torque(axis, mode_id):
    current_limit = min(float(axis.motor.effective_current_lim), MAX_INITIAL_IQ_A)
    iq_target = float(input("Iq 目标 A（初测限制在 ±{:.2f} A）: ".format(current_limit)))
    duration_s = float(input("保持秒数（建议 1-3）: "))
    if abs(iq_target) > current_limit or duration_s <= 0:
        raise ValueError("Iq 超限或保持时间无效")
    torque = iq_target * float(axis.motor.config.torque_constant) * int(axis.motor.config.direction)
    if mode_id == "5":
        axis.controller.config.torque_ramp_rate = (
            float(axis.motor.config.torque_constant) * IQ_RAMP_A_PER_S
        )
    enter_closed_loop(axis)
    try:
        axis.controller.input_torque = torque
        monitor(axis, duration_s)
    finally:
        leave_closed_loop(axis)


def control_axis(device, axis_id):
    axis = require_axis_ready(device, axis_id)
    mode_id = None
    for key, (_, control_mode, input_mode) in MODE_CHOICES.items():
        if (int(axis.controller.config.control_mode) == control_mode
                and int(axis.controller.config.input_mode) == input_mode):
            mode_id = key
            break
    if mode_id is None:
        raise RuntimeError("axis{} 当前控制/输入模式不在 0-5 选项中".format(axis_id))
    label = MODE_CHOICES[mode_id][0]
    print("将只操作 axis{}，当前模式={}；另一轴保持 IDLE。".format(axis_id, label))
    if input("确认轴周围安全且准备运动？输入 Y 启动: ").strip().upper() != "Y":
        print("已取消，没有使能电机。")
        return
    if mode_id in ("0", "1"):
        run_velocity(axis, mode_id)
    elif mode_id in ("2", "3"):
        run_position(axis, mode_id)
    else:
        run_torque(axis, mode_id)
    print("axis{} 已请求回到 IDLE。".format(axis_id))


def set_board_parameters(device):
    require_both_axes_idle_clear(device)
    print("板级参数是全局参数，将应用 M2006 单路文件中的值：")
    for key, value in BOARD_PARAMETER.items():
        print("  {} = {}".format(key, value))
    if input("确认写入并在退出时保存？输入 Y: ").strip().upper() != "Y":
        print("未修改板级参数。")
        return False
    for key, value in BOARD_PARAMETER.items():
        setattr(device.config, key, value)
    return True


def finish_session(device, changed, requires_reboot):
    if not changed:
        return
    if input("本次有未保存参数/校准结果，保存到驱动器？输入 Y: ").strip().upper() != "Y":
        print("更改未保存；退出后将丢失。")
        return
    device.save_configuration()
    print("参数已保存到驱动器。")
    if requires_reboot:
        if input("SPI 参数变更需重启后再校准；现在调用 reboot？输入 Y: ").strip().upper() == "Y":
            try:
                device.reboot()
            except Exception:
                # The USB link commonly drops as the board reboots.
                pass
            print("已发送重启请求；等待板卡启动后重新运行本脚本。")
        else:
            print("请先重启驱动器，再运行本脚本执行 c0/c1 校准。")


def main():
    global DEVICE
    parser_help = "M2006 dual-axis AS5047P SPI setup/calibration/control"
    if "--help" in sys.argv:
        print(parser_help)
        return 0
    print("连接 DengFOC 双路板；脚本分别操作 axis0/axis1，不会自动清错。")
    try:
        DEVICE = connect_device()
    except Exception as exc:
        print("连接失败：{}".format(exc))
        return 1
    print("已连接。")
    diagnose(DEVICE)
    changed = False
    requires_reboot = False
    setup_in_this_session = set()
    while True:
        print("\n b 板级参数 | s0/s1 设置 M2006+SPI | c0/c1 校准电机和编码器")
        print(" r0/r1 运行所选模式（一次只运行一路） | d 诊断 | q 退出")
        choice = input("选择: ").strip().lower()
        try:
            if choice == "q":
                break
            elif choice == "d":
                diagnose(DEVICE)
            elif choice == "b":
                changed = set_board_parameters(DEVICE) or changed
            elif choice in ("s0", "s1"):
                axis_id = choice[-1]
                if configure_axis(DEVICE, axis_id):
                    changed = True
                    requires_reboot = True
                    setup_in_this_session.add(axis_id)
            elif choice in ("c0", "c1"):
                axis_id = choice[-1]
                if axis_id in setup_in_this_session:
                    print("本次会话刚设置过该轴；请退出、保存并重启，再重新运行后校准。")
                    continue
                if calibrate_axis(DEVICE, axis_id):
                    changed = True
            elif choice in ("r0", "r1"):
                control_axis(DEVICE, choice[-1])
            else:
                print("无效选择。")
        except KeyboardInterrupt:
            print("收到中断；如在闭环中，退出请求可能已将目标归零。")
            for axis_id in ("0", "1"):
                axis = get_axis(DEVICE, axis_id)
                if int(axis.current_state) == AXIS_STATE_CLOSED_LOOP_CONTROL:
                    leave_closed_loop(axis)
        except Exception as exc:
            print("操作停止：{}".format(exc))
            print("没有自动清除故障；选择 d 查看两路状态/故障。")
    finish_session(DEVICE, changed, requires_reboot)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
