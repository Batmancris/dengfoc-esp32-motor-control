"""
这是Deng FOC双路板的 M2006 单路配置程序（仅 axis1，AS5047P SPI）
也可以自行按照
Deng FOC主板参数/电机参数/编码器参数/控制参数
进行修改配置
main中的每个函数都有详细的说明方便修改

PS:
1、如果用conda环境，注意修改到安装了odrive的环境内运行
2、SPI CPR 按双路手册设为 2**14；axis1 CS 暂按原双路脚本设为 GPIO6，须与板卡版本核对。
3、SPI 必须先输入 s 设置、保存并重启，再运行脚本输入 c 校准；不要一次输入 sc。
4、KV=380 仅为临时占位值，不能用于准确力矩换算。标定力矩前必须替换为经确认的电机轴侧 KV。
"""

from odrive.utils import *
import math
import time

from m2006_axis1_control import axis_errors, connect_device
from m2006_axis1_control import wait_for_state
from m2006_axis1_idle import set_axis_idle




# Deng FOC参数
board_parameter = {"brake_res": 0,  # 耗散电阻值(根据实际接入的功率电阻值输入，不接为0)
                   "dc_max_pos_cur": 25,  # 电源的过流保护的电流值
                   "dc_max_neg_cur": -15.0,  # 反向电流的过流保护阈值
                   "under_volt_level": 8.0,  # 欠压保护阈值
                   "over_volt_level": 30.0,  # 过压保护阈值
                   "max_regen_current": 14  # 制动回流电流值
                   }
# 电机相关参数
motor1_parameter = {"pole_pairs": 7,  # M2006 P36 转子极对数
                   "kv": 32.96 * 36,  # 转子侧KV：官方减速电机转速常数×36:1减速比；用于转子侧力矩常数
                   "motor_type": MOTOR_TYPE_HIGH_CURRENT,  # 电机类型
                   "cur_lim": 3,  # 低电流起点；确认硬件及温升后再逐步调整（A）
                   "cal_cur": 1,  # 校准电流保守起点（A）
                   "cal_vol": 1,  # 电阻校准电压保守起点（V)
                   "requested_cur_range": 80,  # 电流采样范围（A）
                   }


# 编码器参数 for AS5047P SPI
encoder1_parameter = {"encoder_mode": ENCODER_MODE_SPI_ABS_AMS,  # AS5047P SPI
                     "cpr": 2 ** 14,  # SPI绝对角分辨率
                     "encoder_cs_pin": 6,  # axis1 CS GPIO，按板卡版本核对
                     "bandwidth": 3000,  # 带宽
                     "cali_cur": 1,  # ABI偏置校准电流起点（A）
                     "cali_ramp_dis": 3.1415927410125732,  # 配置编码器时电机转动距离.
                     "cali_ramp_time": 0.4,  # 配置编码器时电流提高的时间
                     "cali_accel": 5,  # ABI偏置校准加速度起点
                     "cali_vel": 5,  # ABI偏置校准速度起点
                     "calib_range": 0.2,
                     }

# 控制器基本参数
controller_base_parameter = {"vel_lim": 5,  # 速度限制（[turn/s）
                             "vel_gain": 0.015,  # 速度环增益 初始值0.009 双足轮0.02Y
                             "pos_gain": 20,  # 位置环增益 初始值11 双足轮30
                             "vel_integrator": 2.5,  # 速度环积分 初始值0.4   双足轮0.1
                             }
# 控制模式
contorl_mode = ["vel_passthrough", "vel_ramp", "pos_passthrough", "pos_trap_traj", "torque_passthrough", "torque_ramp"]
# 速度模式
velocity_mode_parameter = {"control_mode": CONTROL_MODE_VELOCITY_CONTROL,  # 设置速度控制
                           "input_mode": [INPUT_MODE_PASSTHROUGH, INPUT_MODE_VEL_RAMP],  # 设置输入模式
                           "vel_ramp_rate": 5,  # 设置速度爬升速率
                           "inertia": 0.1,  # 设置惯性
                           }
# 位置模式
position_mode_parameter = {"control_mode": CONTROL_MODE_POSITION_CONTROL,  # 设置位置控制
                           "input_mode": [INPUT_MODE_PASSTHROUGH, INPUT_MODE_TRAP_TRAJ],  # 设置输入模式
                           "trap_traj_vel_lim": 30,  # 梯形轨迹速度限制
                           "trap_traj_accel_limit": 5,  # 梯形轨迹加速度限制
                           "trap_traj_decel_limit": 5,  # 梯形轨迹减速度限制
                           }
# 力矩模式
torque_mode_parameter = {"control_mode": CONTROL_MODE_TORQUE_CONTROL,  # 设置力矩控制
                         "input_mode": [INPUT_MODE_PASSTHROUGH, INPUT_MODE_TORQUE_RAMP],  # 设置输入模式
                         "tor_ramp_rate": 0,  # 设置力矩爬升模式
                         }


def USBerror():
    print("Device disconnected")
    
def set_board_param(odrv, board_param):
    odrv.config.brake_resistance = board_param["brake_res"]
    odrv.config.dc_bus_undervoltage_trip_level = board_param["under_volt_level"]
    odrv.config.dc_bus_overvoltage_trip_level = board_param["over_volt_level"]
    odrv.config.dc_max_positive_current = board_param["dc_max_pos_cur"]
    odrv.config.dc_max_negative_current = board_param["dc_max_neg_cur"]
    odrv.config.max_regen_current = board_param["max_regen_current"]



def set_motor_param(axis, motor_param):
    print("正在设置电机参数")
    axis.motor.config.pole_pairs = motor_param["pole_pairs"]
    axis.motor.config.motor_type = motor_param["motor_type"]
    axis.motor.config.current_lim = motor_param["cur_lim"]
    axis.motor.config.calibration_current = motor_param["cal_cur"]
    axis.motor.config.resistance_calib_max_voltage = motor_param["cal_vol"]
    axis.motor.config.requested_current_range = motor_param["requested_cur_range"]
    axis.motor.config.torque_constant = 8.27 / motor_param["kv"]

def set_encoder_param(axis, encoder_param):
    print("正在设置 AS5047P SPI 编码器")
    axis.encoder.config.mode = encoder_param["encoder_mode"]
    axis.encoder.config.cpr = encoder_param["cpr"]
    axis.encoder.config.abs_spi_cs_gpio_pin = encoder_param["encoder_cs_pin"]
    axis.encoder.config.calib_range = encoder_param["calib_range"]

    # elif encoder_mode == 3:
    #     cpr = int(input("输入该编码器的cpr)"))
    #     axis.encoder.config.mode = encoder_param["encoder_mode"][0]
    #     axis.encoder.config.cpr = cpr
    # elif encoder_mode == 4:
    #     cpr = int(input("输入该编码器的cpr值"))
    #     axis.encoder.config.mode = encoder_param["encoder_mode"][1]
    #     axis.encoder.config.cpr = cpr
    #     axis.encoder.config.abs_spi_cs_gpio_pin = encoder_param["encoder_cs_pin"]
    axis.encoder.config.bandwidth = encoder_param["bandwidth"]
    axis.config.calibration_lockin.current = encoder_param["cali_cur"]
    axis.config.calibration_lockin.ramp_distance = encoder_param["cali_ramp_dis"]
    axis.config.calibration_lockin.ramp_time = encoder_param["cali_ramp_time"]
    axis.config.calibration_lockin.accel = encoder_param["cali_accel"]
    axis.config.calibration_lockin.vel = encoder_param["cali_vel"]

def set_controller_param(axis, controller_base_param, ):
    # 设置控制器的基本参数
    axis.controller.config.vel_limit = controller_base_param["vel_lim"]
    axis.controller.config.vel_gain = controller_base_param["vel_gain"]
    axis.controller.config.pos_gain = controller_base_param["pos_gain"]
    axis.controller.config.vel_integrator_gain = controller_base_param["vel_integrator"]

def set_velocity_mode(axis, velocity_mode_param, mode):
    print("设置电机为速度模式")

    axis.controller.config.control_mode = velocity_mode_param["control_mode"]
    if mode == "passthrough":
        axis.controller.config.input_mode = velocity_mode_param["input_mode"][0]
    elif mode == "velocity_ramp":
        axis.controller.config.input_mode = velocity_mode_param["input_mode"][1]
        axis.controller.config.vel_ramp_rate = velocity_mode_param["vel_ramp_rate"]
        axis.controller.config.inertia = velocity_mode_param["inertia"]


def set_torque_mode(axis, torque_mode_param, mode):
    print("设置电机为扭矩模式")

    axis.controller.config.control_mode = torque_mode_param["control_mode"]
    if mode == "passthrough":
        axis.controller.config.input_mode = torque_mode_param["input_mode"][0]
    elif mode == "torque_ramp":
        axis.controller.config.input_mode = torque_mode_param["input_mode"][1]
        axis.controller.config.torque_ramp_rate = torque_mode_param["tor_ramp_rate"]


def set_position_mode(axis, position_mode_param, mode):
    print("设置电机为位置模式")

    axis.controller.config.control_mode = position_mode_param["control_mode"]
    if mode == "passthrough":
        axis.controller.config.input_mode = position_mode_param["input_mode"][0]
    elif mode == "position_traj_ramp":
        axis.controller.config.input_mode = position_mode_param["input_mode"][1]
        axis.trap_traj.config.vel_limit = position_mode_param["trap_traj_vel_lim"]
        axis.trap_traj.config.accel_limit = position_mode_param["trap_traj_accel_limit"]
        axis.trap_traj.config.decel_limit = position_mode_param["trap_traj_decel_limit"]

def set_control_mode(axis):
    set_controller_param(axis, controller_base_parameter)  # 设置控制器基本参数
    mode = int(input("需要设置该电机为：\n"
                     "0.速度直接模式\n"
                     "1.速度爬升模式\n"
                     "2.位置直接模式\n"
                     "3.位置梯形轨迹模式\n"
                     "4.力矩直接模式\n"
                     "5.力矩爬升模式\n"))
    if mode == 0:
        set_velocity_mode(axis, velocity_mode_parameter, "passthrough")  # 速度直接模式
    elif mode == 1:
        set_velocity_mode(axis, velocity_mode_parameter, "velocity_ramp")  # 速度爬升模式
    elif mode == 2:
        set_position_mode(axis, position_mode_parameter, "passthrough")  # 位置直接模式
    elif mode == 3:
        set_position_mode(axis, position_mode_parameter, "position_traj_ramp")  # 位置梯形轨迹模式
    elif mode == 4:
        set_torque_mode(axis, torque_mode_parameter, "passthrough")  # 力矩直接模式
    elif mode == 5:
        set_torque_mode(axis, torque_mode_parameter, "torque_ramp")  # 力矩爬升模式

def require_calibration_idle(axis):
    if axis.current_state != AXIS_STATE_IDLE:
        raise RuntimeError("校准前 axis1 必须处于 IDLE；请先停止现有控制")
    errors = axis_errors(axis)
    if errors:
        raise RuntimeError("校准前 axis1 有故障：{}".format(errors))


def run_calibration(axis, state, label, timeout_s=30.0, start_timeout_s=3.0):
    """Observe both entry and completion; an old ready flag is not completion."""
    require_calibration_idle(axis)
    try:
        axis.requested_state = state
        deadline = time.monotonic() + start_timeout_s
        while True:
            current = axis.current_state
            errors = axis_errors(axis)
            if errors:
                raise RuntimeError("{}失败：{}".format(label, errors))
            if current == state:
                break
            if current != AXIS_STATE_IDLE:
                raise RuntimeError("{}进入了意外状态 {}".format(label, current))
            if time.monotonic() >= deadline:
                raise RuntimeError("{}在 {} 秒内未确认启动".format(label, start_timeout_s))
            time.sleep(0.02)
        print("{}已启动，等待完成……".format(label))
        deadline = time.monotonic() + timeout_s
        while True:
            current = axis.current_state
            errors = axis_errors(axis)
            if errors:
                raise RuntimeError("{}失败：{}".format(label, errors))
            if current == AXIS_STATE_IDLE:
                return
            if current != state:
                raise RuntimeError("{}进入了意外状态 {}".format(label, current))
            if time.monotonic() >= deadline:
                raise RuntimeError("{}超过 {} 秒仍未完成".format(label, timeout_s))
            time.sleep(0.02)
    except BaseException:
        # Also cancel a pending request if it never entered the calibration state.
        try:
            axis.requested_state = AXIS_STATE_IDLE
            deadline = time.monotonic() + 2.0
            while axis.current_state != AXIS_STATE_IDLE:
                if time.monotonic() >= deadline:
                    raise RuntimeError("停止校准后未确认 IDLE")
                time.sleep(0.02)
        except Exception as stop_error:
            print("停止校准失败：{}".format(stop_error))
        raise


def calibrate_motor(axis):
    require_calibration_idle(axis)
    axis.motor.config.pre_calibrated = False
    print('正在校准 axis1 电机……')
    run_calibration(axis, AXIS_STATE_MOTOR_CALIBRATION, "电机校准")
    if not axis.motor.is_calibrated:
        raise RuntimeError("电机校准已结束，但 is_calibrated=False")

    if axis.encoder.config.mode == 0:  # ABI mode
        axis.motor.config.pre_calibrated = True  # ABI 预校准电机
    elif axis.encoder.config.mode == 257:  # SPI mode
        axis.motor.config.pre_calibrated = True  # 已确认本次电阻、电感校准完成
    # Reuse verified motor parameters without causing another motion at power-on.
    axis.config.startup_motor_calibration = False

    print("校准电机成功；相电阻={:.6g} Ω，相电感={:.6g} H".format(
        axis.motor.config.phase_resistance, axis.motor.config.phase_inductance
    ))




def calibrate_encoder(axis):
    require_calibration_idle(axis)
    if not axis.motor.is_calibrated:
        raise RuntimeError("必须先成功完成电机校准")
    cfg = axis.encoder.config
    distance = float(cfg.calib_scan_distance)
    omega = float(cfg.calib_scan_omega)
    cpr = int(cfg.cpr)
    pole_pairs = int(axis.motor.config.pole_pairs)
    tolerance = float(cfg.calib_range)
    if (not all(math.isfinite(v) and v > 0 for v in (distance, omega))
            or cpr <= 0 or pole_pairs <= 0
            or not math.isfinite(tolerance) or not 0 <= tolerance < 1):
        raise RuntimeError("编码器扫描距离、速度、CPR、极对数或 calib_range 无效")
    # A failed new calibration must not leave the old saved-ready flag enabled.
    cfg.pre_calibrated = False
    print('正在校准 axis1 编码器偏置……')
    run_calibration(axis, AXIS_STATE_ENCODER_OFFSET_CALIBRATION, "编码器偏置校准",
                    timeout_s=max(30.0, 1.0 + 2.0 * distance / omega + 10.0))
    response = float(axis.encoder.calib_scan_response)
    expected = distance * cpr / (2.0 * math.pi * pole_pairs)
    if (not axis.encoder.is_ready or int(axis.motor.config.direction) not in (-1, 1)
            or not math.isfinite(response) or response <= 0
            or abs(response - expected) / expected > tolerance):
        raise RuntimeError("编码器校准结果无效：ready={}，扫描响应={}，期望={:.1f}，方向={}".format(
            axis.encoder.is_ready, response, expected, axis.motor.config.direction
        ))
    cfg.pre_calibrated = True
    print("校准编码器成功；扫描响应={:.1f}，期望={:.1f}，offset={}，offset_float={:.6f}，方向={}".format(
        response, expected, cfg.offset, cfg.offset_float, axis.motor.config.direction
    ))



def close_loop(axis):
    print('正在测试闭环……')
    try:
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        if not wait_for_state(axis, AXIS_STATE_CLOSED_LOOP_CONTROL):
            raise RuntimeError("未能进入闭环：{}".format(axis_errors(axis) or "无故障记录"))
        if input("轻扭电机，检查是否进入闭环模式？ (Y/N)").strip().upper() != "Y":
            raise RuntimeError("闭环测试未通过")
        print("闭环测试已确认；测试结束后退出闭环，不启用上电自动闭环。")
    finally:
        set_axis_idle(axis)
        print("axis1 已退出闭环，回到 IDLE。")

def set_and_calibrate(device):
    axis = device.axis1
    command = input("仅操作 axis1。SPI首次输入 s 设置；保存重启后输入 c 校准：").strip().lower()
    if command == "sc":
        print("SPI模式需分两次运行：先 s 设置并保存重启，再运行 c 校准。")
        return
    if "s" in command:
        set_motor_param(axis, motor1_parameter)
        set_encoder_param(axis, encoder1_parameter)
        set_control_mode(axis)
    if "c" in command:
        if input("确保电机无负载且可安全转动，准备校准电机？(Y/N)").upper() == "Y":
            calibrate_motor(axis)
        if input("准备校准 SPI 编码器偏置？校准时电机将转动。(Y/N)").upper() == "Y":
            calibrate_encoder(axis)
        if input("是否测试进入闭环？(Y/N)").upper() == "Y":
            close_loop(axis)
    if input("是否继续设置或校准 axis1？(Y/N)").upper() == "Y":
        set_and_calibrate(device)

def reboot(device):
    try:
        device.reboot()
    except:
        print("重启成功")
        device = connect_device()
        time.sleep(8)
        M0_current_state = device.axis0.current_state
        M1_current_state = device.axis1.current_state
        if M0_current_state == 8 or M1_current_state == 8:
            control_motor(device)
        else:
            print("设置参数成功")

def control_motor(device):
    print("成功进入闭环模式")
    M0_Mode_Selection = device.axis0.controller.config.control_mode
    M1_Mode_Selection = device.axis1.controller.config.control_mode
    # print(M0_Mode_Selection,M1_Mode_Selection)
    command = input("请选择要操控的电机:M0:操控电机0，M1:操控电机1\n")
    if (command[-1] == '0'):
        if "m" in command or "M" in command:
            if M0_Mode_Selection == 1:
                input_torque = input("请输入旋转力矩\n")
                device.axis0.controller.input_torque = input_torque
                if input("是否停止旋转,输入 Y 确认 (Y/N)").upper() == "Y":
                    device.axis0.controller.input_torque = 0
            elif M0_Mode_Selection == 2:
                input_vel = input("请输入旋转速度\n")
                device.axis0.controller.input_vel = input_vel
                if input("是否停止旋转,输入 Y 确认 (Y/N)").upper() == "Y":
                    device.axis0.controller.input_vel = 0
            elif M0_Mode_Selection == 3:
                input_pos = input("请输入旋转目标位置\n")
                device.axis0.controller.input_pos = input_pos
    elif (command[-1] == '1'):
        if "m" in command or "M" in command:
            if M1_Mode_Selection == 1:
                input_torque = input("请输入旋转力矩\n")
                device.axis1.controller.input_torque = input_torque
                if input("是否停止旋转,输入 Y 确认 (Y/N)").upper() == "Y":
                    device.axis0.controller.input_torque = 0
            elif M1_Mode_Selection == 2:
                input_vel = input("请输入旋转速度\n")
                device.axis1.controller.input_vel = input_vel
                if input("是否停止旋转,输入 Y 确认 (Y/N)").upper() == "Y":
                    device.axis1.controller.input_vel = 0
            elif M1_Mode_Selection == 3:
                input_pos = input("请输入旋转目标圈数\n")
                device.axis1.controller.input_pos = input_pos
    if input("是否要继续操控电机？ (Y/N)").upper() == "Y":
        control_motor(device)


if __name__ == '__main__':
    try:
        device = connect_device()
    except Exception as exc:
        print("连接失败：{}".format(exc))
        print("程序已退出，未进入设置或校准。")
        raise SystemExit(1)
    print("成功连接驱动器")
    device.__channel__._channel_broken.subscribe(USBerror)

    if input("是否需要设置板子基本参数？ (Y/N)").upper() == "Y":
        set_board_param(device, board_parameter)  # 设置Deng FOC基本参数
    
    
    try:
        set_and_calibrate(device)
    except (RuntimeError, KeyboardInterrupt) as exc:
        print("设置或校准已停止：{}".format(exc))
        print("未执行保存或重启。")
        raise SystemExit(1)


    if input("是否保存设置？ (Y/N)").upper() == "Y":
        device.save_configuration()

    if input("是否需要重启？ (Y/N)").upper() == "Y":
        reboot(device)







