"""M2006 P36 + AS5047P SPI, dual-axis selectable bench control.

Run after both axes have been configured/calibrated with m2006_dual_setting.py.
Controls one selected axis or both simultaneously; does not save configuration.
Velocity inputs are gearbox output rpm; encoder telemetry is rotor-side.
Axis0 uses SPI CS GPIO5 and axis1 uses SPI CS GPIO6.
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


def make_log_file(axis_name):
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "m2006_{}_{}.csv".format(axis_name, stamp),
    )


class CsvLogger:
    def __init__(self, axis, axis_name):
        self.path = make_log_file(axis_name)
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
        errors = axis_errors(axis)
        if errors:
            raise RuntimeError("Fault during operation: {}".format(errors))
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


def set_transient_velocity_limit(axis, target_turn_s):
    """Raise the ODrive overspeed threshold for one command, without saving it."""
    old_limit = float(axis.controller.config.vel_limit)
    axis.controller.config.vel_limit = max(0.5, abs(float(target_turn_s)) * 1.25)
    return old_limit


def run_constant_speed(axis, logger):
    output_rpm = float(input("恒速目标（减速箱输出轴 rpm，建议先 1-3 rpm）: "))
    duration_s = float(input("保持时间（秒）: "))
    if duration_s <= 0.0:
        raise ValueError("保持时间必须大于 0")
    motor_turn_s = output_rpm * GEAR_RATIO / 60.0

    original_vel_limit = float(axis.controller.config.vel_limit)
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
        set_transient_velocity_limit(axis, motor_turn_s)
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
            axis.controller.config.vel_limit = original_vel_limit


def run_velocity_ramp(axis, logger):
    output_rpm = float(input("目标输出轴转速（rpm，建议先 1-3 rpm）: "))
    accel_rpm_s = abs(float(input("加/减速度（输出轴 rpm/s；固件使用同一个斜坡值）: ")))
    hold_s = float(input("目标转速保持时间（秒）: "))
    if accel_rpm_s <= 0.0 or hold_s <= 0.0:
        raise ValueError("加/减速度和保持时间必须大于 0")
    motor_turn_s = output_rpm * GEAR_RATIO / 60.0

    original_vel_limit = float(axis.controller.config.vel_limit)
    motor_accel_turn_s2 = accel_rpm_s * GEAR_RATIO / 60.0
    axis.controller.config.vel_ramp_rate = motor_accel_turn_s2
    # No inertia feed-forward until the load inertia has been measured.
    axis.controller.config.inertia = 0.0
    set_transient_velocity_limit(axis, motor_turn_s)
    try:
        enter_closed_loop(axis, CONTROL_MODE_VELOCITY_CONTROL, INPUT_MODE_VEL_RAMP)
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
        try:
            leave_closed_loop(axis)
        finally:
            axis.controller.config.vel_limit = original_vel_limit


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
    original_vel_limit = float(axis.controller.config.vel_limit)
    axis.trap_traj.config.vel_limit = max_vel_turn_s
    axis.trap_traj.config.accel_limit = accel_output_rpm_s * GEAR_RATIO / 60.0
    axis.trap_traj.config.decel_limit = accel_output_rpm_s * GEAR_RATIO / 60.0

    set_transient_velocity_limit(axis, max_vel_turn_s)
    try:
        enter_closed_loop(axis, CONTROL_MODE_POSITION_CONTROL, INPUT_MODE_TRAP_TRAJ)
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
        try:
            leave_closed_loop(axis)
        finally:
            axis.controller.config.vel_limit = original_vel_limit


def validate_axis(axis, axis_id):
    expected_cs = 5 if str(axis_id) == "0" else 6
    errors = axis_errors(axis)
    if errors:
        raise RuntimeError("axis{} fault: {}".format(axis_id, errors))
    if int(axis.current_state) != AXIS_STATE_IDLE:
        raise RuntimeError("axis{} is not IDLE (state={})".format(axis_id, int(axis.current_state)))
    if not axis.motor.is_calibrated or not axis.encoder.is_ready:
        raise RuntimeError("axis{} motor/encoder is not calibrated and ready".format(axis_id))
    if int(axis.encoder.config.mode) != ENCODER_MODE_SPI_ABS_AMS or int(axis.encoder.config.cpr) != 16384:
        raise RuntimeError("axis{} encoder mode/CPR mismatch".format(axis_id))
    if int(axis.encoder.config.abs_spi_cs_gpio_pin) != expected_cs:
        raise RuntimeError("axis{} SPI CS GPIO mismatch; expected GPIO{}".format(axis_id, expected_cs))


def both_sample(items, mode, command, duration):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        for aid, axis, logger in items:
            errors = axis_errors(axis)
            if errors:
                raise RuntimeError("axis{} fault: {}".format(aid, errors))
            logger.sample(mode, command)
        time.sleep(SAMPLE_PERIOD_S)


def both_enter(items, control_mode, input_mode):
    entered = []
    try:
        for aid, axis, _ in items:
            enter_closed_loop(axis, control_mode, input_mode)
            entered.append(axis)
    except Exception:
        for axis in entered:
            leave_closed_loop(axis)
        raise


def both_leave(items):
    for _aid, axis, _logger in items:
        if axis.current_state == AXIS_STATE_CLOSED_LOOP_CONTROL:
            leave_closed_loop(axis)


def run_both(items, choice):
    print("Both axes receive the same target; the ODrive velocity threshold is raised temporarily per axis.")
    if choice in ("1", "2"):
        rpm = float(input("Shared output-shaft target rpm (negative reverses): "))
        hold = float(input("Hold time seconds: ")) if choice == "1" else float(input("Target hold time seconds: "))
        accel = STARTUP_ACCEL_OUTPUT_RPM_S if choice == "1" else abs(float(input("Shared acceleration rpm/s: ")))
        if hold <= 0 or accel <= 0:
            raise ValueError("Hold time and acceleration must be positive")
        vel = rpm * GEAR_RATIO / 60.0
        old = [(a, float(a.controller.config.vel_ramp_rate), float(a.controller.config.inertia),
                float(a.controller.config.vel_limit)) for _,a,_ in items]
        try:
            for _,a,_ in items:
                set_transient_velocity_limit(a, vel)
                a.controller.config.vel_ramp_rate = accel * GEAR_RATIO / 60.0
                a.controller.config.inertia = 0.0
            both_enter(items, CONTROL_MODE_VELOCITY_CONTROL, INPUT_MODE_VEL_RAMP)
            for _,a,_ in items: a.controller.input_vel = vel
            ramp_t = abs(vel) / (accel * GEAR_RATIO / 60.0)
            both_sample(items, "both_velocity", rpm, hold if choice == "1" else ramp_t + hold)
            if choice == "2":
                for _,a,_ in items: a.controller.input_vel = 0.0
                deadline = time.monotonic() + max(5.0, ramp_t + 2.0)
                while time.monotonic() < deadline:
                    for aid,a,log in items:
                        if axis_errors(a): raise RuntimeError("axis{} fault while ramping down".format(aid))
                        log.sample("both_ramp_down", rpm)
                    if all(abs(float(a.encoder.vel_estimate)) < 0.02 for _,a,_ in items): break
                    time.sleep(SAMPLE_PERIOD_S)
        finally:
            try:
                both_leave(items)
            finally:
                for a,r,i,limit in old:
                    a.controller.config.vel_ramp_rate=r; a.controller.config.inertia=i
                    a.controller.config.vel_limit=limit
    elif choice == "3":
        vals=[float(v.strip()) for v in input("Shared Iq steps in A, comma-separated (suggest 0.2,0.4): ").split(",") if v.strip()]
        hold=float(input("Hold time per step seconds: "))
        if not vals or hold <= 0: raise ValueError("Enter Iq values and a positive hold time")
        params=[]
        for aid,a,_ in items:
            kt=float(a.motor.config.torque_constant); direction=int(a.motor.config.direction)
            cap=min(float(a.motor.effective_current_lim),INITIAL_IQ_LIMIT_A)
            if kt <= 0 or any(abs(v)>cap for v in vals): raise ValueError("Invalid torque constant or Iq above axis{} cap {:.2f} A".format(aid,cap))
            params.append((a,kt,direction))
        if input("Secure both motors and clear the rotating area; type Y to energize: ").strip().upper() != "Y": return
        try:
            for a,kt,_ in params: a.controller.config.torque_ramp_rate=kt*IQ_RAMP_A_PER_S
            both_enter(items,CONTROL_MODE_TORQUE_CONTROL,INPUT_MODE_TORQUE_RAMP)
            for iq in vals:
                for a,kt,d in params: a.controller.input_torque=iq*kt*d
                both_sample(items,"both_Iq_ramp",iq,abs(iq)/IQ_RAMP_A_PER_S)
                both_sample(items,"both_Iq_hold",iq,hold)
                for a,_,_ in params: a.controller.input_torque=0.0
                both_sample(items,"both_Iq_zero",0.0,abs(iq)/IQ_RAMP_A_PER_S)
        finally: both_leave(items)
    else:
        delta=float(input("Shared relative output-shaft move in turns (max +/-1): "))
        rpm=abs(float(input("Shared trajectory speed output rpm: ")))
        accel=abs(float(input("Shared acceleration output rpm/s: ")))
        if abs(delta)>MAX_POSITION_MOVE_OUTPUT_TURNS or rpm<=0 or accel<=0: raise ValueError("Invalid position move, speed, or acceleration")
        v=rpm*GEAR_RATIO/60.0; a=accel*GEAR_RATIO/60.0; targets=[]
        old_limits=[]
        for aid,axis,_ in items:
            old_limits.append((axis,float(axis.controller.config.vel_limit)))
            set_transient_velocity_limit(axis,v)
            targets.append((axis,float(axis.encoder.pos_estimate)+delta*GEAR_RATIO))
            axis.trap_traj.config.vel_limit=v; axis.trap_traj.config.accel_limit=a; axis.trap_traj.config.decel_limit=a
        try:
            both_enter(items,CONTROL_MODE_POSITION_CONTROL,INPUT_MODE_TRAP_TRAJ)
            for axis,target in targets: axis.controller.input_pos=target
            deadline=time.monotonic()+max(5.0,abs(delta)*60.0/rpm+5.0)
            while time.monotonic()<deadline:
                for aid,axis,log in items:
                    if axis_errors(axis): raise RuntimeError("axis{} position fault".format(aid))
                    log.sample("both_position",delta)
                if all(abs(target-float(axis.encoder.pos_estimate))<0.02 for axis,target in targets): break
                time.sleep(SAMPLE_PERIOD_S)
            else: raise TimeoutError("Dual-axis position move timed out")
        finally:
            try:
                both_leave(items)
            finally:
                for axis,limit in old_limits: axis.controller.config.vel_limit=limit


def main():
    parser = argparse.ArgumentParser(description="M2006 dual-axis control")
    parser.add_argument("--diagnose", action="store_true", help="read-only diagnostics for both axes")
    args = parser.parse_args()
    print("Connected dual Deng FOC. Select one axis or run both simultaneously.")
    try: device=connect_device()
    except Exception as exc:
        print("Connection failed: {}".format(exc)); return
    if args.diagnose:
        print("Vbus={:.3f} V; serial={}".format(float(device.vbus_voltage),getattr(device,"serial_number","unknown")))
        for aid in ("0","1"):
            a=getattr(device,"axis"+aid)
            print("axis{} state={} calibrated={} encoder_ready={} mode={} CPR={} CS={} vel_limit={:.3f} errors={}".format(aid,int(a.current_state),bool(a.motor.is_calibrated),bool(a.encoder.is_ready),int(a.encoder.config.mode),int(a.encoder.config.cpr),int(a.encoder.config.abs_spi_cs_gpio_pin),velocity_limit_motor_turn_s(a),axis_errors(a) or "none"))
        return
    while True:
        print("\nChoose 0=axis0, 1=axis1, b=both simultaneously, q=quit")
        sel=input("Selection: ").strip().lower()
        if sel=="q": return
        if sel not in ("0","1","b"):
            print("Enter 0, 1, b, or q"); continue
        chosen=[("0",device.axis0),("1",device.axis1)] if sel=="b" else [(sel,getattr(device,"axis"+sel))]
        try:
            if sel == "b":
                # Simultaneous operation requires both channels healthy and idle.
                for aid, a in (("0", device.axis0), ("1", device.axis1)):
                    e = axis_errors(a)
                    if e:
                        raise RuntimeError("axis{} fault: {}".format(aid, e))
                    if int(a.current_state) != AXIS_STATE_IDLE:
                        raise RuntimeError("axis{} is not IDLE".format(aid))
            else:
                # Single-axis operation validates the selected channel; the peer
                # must be idle but a peer's latched fault does not block this axis.
                peer_id = "1" if sel == "0" else "0"
                peer = getattr(device, "axis" + peer_id)
                if int(peer.current_state) != AXIS_STATE_IDLE:
                    raise RuntimeError("axis{} is not IDLE; stop it before single-axis operation".format(peer_id))
                peer_errors = axis_errors(peer)
                if peer_errors:
                    print("Warning: axis{} has a fault; it will stay idle: {}".format(peer_id, peer_errors))
            for aid, a in chosen:
                validate_axis(a, aid)
        except Exception as exc:
            print("Not ready: {}".format(exc)); continue
        if sel=="b":
            while True:
                print("\nBoth axes: 1 constant speed, 2 velocity ramp, 3 Iq steps, 4 trapezoidal position, q back")
                mode=input("Mode: ").strip().lower()
                if mode=="q": break
                if mode not in ("1","2","3","4"): continue
                items=[]
                try:
                    for aid,a in chosen: items.append((aid,a,CsvLogger(a,"axis"+aid)))
                    run_both(items,mode)
                except KeyboardInterrupt:
                    print("Interrupted; stopping both axes."); both_leave(items)
                except Exception as exc:
                    print("Dual run stopped: {}".format(exc)); both_leave(items)
                finally:
                    for _,_,log in items:
                        log.close(); print("CSV saved: {}".format(log.path))
            continue
        aid,axis=chosen[0]
        lim=velocity_limit_motor_turn_s(axis)
        print("axis{} ready; vel_limit={:.3f} rotor turn/s ({:.2f} output rpm).".format(aid,lim,lim*60.0/GEAR_RATIO))
        while True:
            print("\n1 constant speed; 2 velocity ramp; 3 Iq steps; 4 trapezoidal position; b back; q quit")
            choice=input("Mode: ").strip().lower()
            if choice=="b": break
            if choice=="q": return
            if choice not in ("1","2","3","4"): continue
            logger=CsvLogger(axis,"axis"+aid)
            try:
                if choice=="1": run_constant_speed(axis,logger)
                elif choice=="2": run_velocity_ramp(axis,logger)
                elif choice=="3": run_iq_steps(axis,logger)
                else: run_position_step(axis,logger)
            except KeyboardInterrupt:
                print("Interrupted; stopping axis."); leave_closed_loop(axis)
            except Exception as exc:
                print("Run stopped: {}".format(exc))
                if axis.current_state==AXIS_STATE_CLOSED_LOOP_CONTROL: leave_closed_loop(axis)
            finally:
                logger.close(); print("CSV saved: {}".format(logger.path))


if __name__ == "__main__":
    main()
