"""M3508 + AS5047P SPI setup/calibration for DengFOC dual board M1 only.

M1 is ODrive axis1 and uses SPI CS GPIO6 on the board layout documented in
the bundled 3508 dual-axis configuration. Verify this against the actual PCB.

Recommended workflow:
  1. Run this file and choose s1. Save when prompted, then reboot.
  2. Run it again and choose c1 to calibrate the motor and SPI encoder.
  3. Save calibration results when prompted.

This script never operates axis0 and never clears faults automatically.
Motor calibration values are conservative starting points; verify the motor,
power supply, wiring, and board revision before running.
"""

import math
import inspect
import os
import time

# PyUSB locates libusb-1.0.dll through the process DLL/PATH search path. The
# libusb-package wheel keeps the DLL beside its Python module, so make that
# directory discoverable even when this script is launched with an explicit
# python.exe path and conda has not been activated in the parent shell.
_LIBUSB_DLL_DIRECTORY = None
try:
    import libusb_package

    _libusb_package_dir = os.path.dirname(libusb_package.__file__)
    if _libusb_package_dir not in os.environ.get("PATH", "").split(os.pathsep):
        os.environ["PATH"] = _libusb_package_dir + os.pathsep + os.environ.get("PATH", "")
    if hasattr(os, "add_dll_directory"):
        _LIBUSB_DLL_DIRECTORY = os.add_dll_directory(_libusb_package_dir)
except ImportError:
    pass

import odrive
from odrive import enums
from odrive.enums import (
    AXIS_STATE_ENCODER_OFFSET_CALIBRATION,
    AXIS_STATE_IDLE,
    AXIS_STATE_MOTOR_CALIBRATION,
    ENCODER_MODE_SPI_ABS_AMS,
    MOTOR_TYPE_HIGH_CURRENT,
)
from odrive.utils import dump_errors


AXIS_ID = 1
CS_GPIO = 6
M3508_POLE_PAIRS = 7
M3508_KV_RPM_PER_V = 380.0
MOTOR_CURRENT_LIMIT_A = 3.0
MOTOR_CALIBRATION_CURRENT_A = 3.0
RESISTANCE_CALIBRATION_MAX_V = 2.0
ENCODER_CPR = 2 ** 14
ENCODER_CALIB_RANGE = 0.2
ENCODER_BANDWIDTH = 1000.0


def connect_device(timeout_s=10.0):
    """Prefer the ODrive Native USB interface on Windows installations."""
    path_default = inspect.signature(odrive.find_any).parameters["path"].default
    if path_default == "usb":
        import usb.core

        paths = []
        unreadable = []
        try:
            devices = list(usb.core.find(find_all=True))
        except usb.core.USBError as exc:
            raise RuntimeError("USB 枚举失败；请检查 USB 接口驱动和设备占用") from exc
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
                unreadable.append("{}:{}".format(dev.bus, dev.address))
        if not paths:
            if unreadable:
                raise RuntimeError(
                    "发现 ODrive USB 设备但无法读取接口 {}；检查 Native Interface 2 驱动、"
                    "USB 连接或是否被其他程序占用。".format(", ".join(unreadable))
                )
            raise RuntimeError("未找到 ODrive Native USB 接口；检查 USB 连接和 Interface 2 驱动")
        device = odrive.find_any(path=",".join(paths), timeout=timeout_s)
    else:
        device = odrive.find_any(timeout=timeout_s)
    if device is None:
        raise RuntimeError("连接超时；检查 ODrive Native USB 接口是否被其他程序占用")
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
            names = [
                name for name, value in vars(enums).items()
                if name.startswith(prefix) and isinstance(value, int)
                and value > 0 and value & (value - 1) == 0 and error & value
            ]
            parts.append("{}=0x{:X} ({})".format(
                label, error, ", ".join(names) or "unknown error"
            ))
    return "; ".join(parts)


def show_status(device):
    axis = device.axis1
    print("Vbus={:.3f} V; serial={}".format(
        float(device.vbus_voltage), getattr(device, "serial_number", "unknown")
    ))
    print(
        "M1/axis1 state={} errors={} motor_calibrated={} encoder_ready={} "
        "encoder_mode={} CPR={} CS_GPIO={}".format(
            int(axis.current_state), axis_errors(axis) or "none",
            bool(axis.motor.is_calibrated), bool(axis.encoder.is_ready),
            int(axis.encoder.config.mode), int(axis.encoder.config.cpr),
            int(axis.encoder.config.abs_spi_cs_gpio_pin),
        )
    )
    dump_errors(device)


def require_safe_idle(axis):
    errors = axis_errors(axis)
    if errors:
        raise RuntimeError("M1/axis1 有锁存故障：{}。先排查原因并清除故障。".format(errors))
    if int(axis.current_state) != AXIS_STATE_IDLE:
        raise RuntimeError("M1/axis1 必须处于 IDLE；当前 state={}".format(
            int(axis.current_state)
        ))


def wait_calibration(axis, requested_state, label, timeout_s):
    require_safe_idle(axis)
    try:
        axis.requested_state = requested_state
        start_deadline = time.monotonic() + 3.0
        while int(axis.current_state) != requested_state:
            errors = axis_errors(axis)
            if errors:
                raise RuntimeError("{} 启动失败：{}".format(label, errors))
            if int(axis.current_state) != AXIS_STATE_IDLE:
                raise RuntimeError("{} 进入意外状态 {}".format(
                    label, int(axis.current_state)
                ))
            if time.monotonic() >= start_deadline:
                raise TimeoutError("{} 未能启动".format(label))
            time.sleep(0.05)

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            errors = axis_errors(axis)
            if errors:
                raise RuntimeError("{} 失败：{}".format(label, errors))
            state = int(axis.current_state)
            if state == AXIS_STATE_IDLE:
                return
            if state != requested_state:
                raise RuntimeError("{} 进入意外状态 {}".format(label, state))
            time.sleep(0.05)
        raise TimeoutError("{} 超时".format(label))
    except BaseException:
        try:
            axis.requested_state = AXIS_STATE_IDLE
            deadline = time.monotonic() + 5.0
            while int(axis.current_state) != AXIS_STATE_IDLE and time.monotonic() < deadline:
                time.sleep(0.05)
        except Exception:
            pass
        raise


def configure_m1(device):
    axis = device.axis1
    require_safe_idle(axis)
    print("将只配置 M1/axis1：M3508 + AS5047P SPI，CS=GPIO{}。".format(CS_GPIO))
    if input("请先核对板卡版本确实将 M1 SPI CS 接到 GPIO6。输入 Y 继续：").strip().upper() != "Y":
        print("取消，没有修改参数。")
        return False

    motor = axis.motor.config
    motor.pole_pairs = M3508_POLE_PAIRS
    motor.motor_type = MOTOR_TYPE_HIGH_CURRENT
    motor.current_lim = MOTOR_CURRENT_LIMIT_A
    motor.calibration_current = MOTOR_CALIBRATION_CURRENT_A
    motor.resistance_calib_max_voltage = RESISTANCE_CALIBRATION_MAX_V
    motor.requested_current_range = 80.0
    motor.torque_constant = 8.27 / M3508_KV_RPM_PER_V
    motor.pre_calibrated = False

    encoder = axis.encoder.config
    encoder.mode = ENCODER_MODE_SPI_ABS_AMS
    encoder.cpr = ENCODER_CPR
    encoder.abs_spi_cs_gpio_pin = CS_GPIO
    encoder.bandwidth = ENCODER_BANDWIDTH
    encoder.calib_range = ENCODER_CALIB_RANGE
    encoder.pre_calibrated = False

    axis.config.calibration_lockin.current = MOTOR_CALIBRATION_CURRENT_A
    axis.config.calibration_lockin.ramp_distance = math.pi
    axis.config.calibration_lockin.ramp_time = 0.4
    axis.config.calibration_lockin.accel = 20.0
    axis.config.calibration_lockin.vel = 40.0
    axis.config.startup_motor_calibration = False
    axis.config.startup_encoder_offset_calibration = False

    print("M1 参数已写入 RAM：pole_pairs=7，KV=380，Kt={:.6f} Nm/A，"
          "current_limit={:.1f} A，calibration_current={:.1f} A，"
          "SPI mode=257，CPR=16384，CS=GPIO6。".format(
              motor.torque_constant, MOTOR_CURRENT_LIMIT_A,
              MOTOR_CALIBRATION_CURRENT_A,
          ))
    return True


def calibrate_m1(device):
    axis = device.axis1
    require_safe_idle(axis)
    enc = axis.encoder.config
    if (int(enc.mode) != ENCODER_MODE_SPI_ABS_AMS
            or int(enc.cpr) != ENCODER_CPR
            or int(enc.abs_spi_cs_gpio_pin) != CS_GPIO
            or int(axis.motor.config.pole_pairs) != M3508_POLE_PAIRS):
        raise RuntimeError(
            "M1 参数不符合本程序的 M3508 SPI 配置；请先执行 s1，保存并重启，再执行 c1。"
        )
    if input("确认 M1 电机空载、轴周围无人且可安全转动。开始电机校准？输入 Y：").strip().upper() != "Y":
        print("取消校准。")
        return False

    axis.motor.config.pre_calibrated = False
    wait_calibration(axis, AXIS_STATE_MOTOR_CALIBRATION,
                     "M1 电机校准", timeout_s=45.0)
    if not axis.motor.is_calibrated:
        raise RuntimeError("M1 电机校准状态未通过：motor.is_calibrated=False")
    axis.motor.config.pre_calibrated = True
    axis.config.startup_motor_calibration = False
    print("电机校准通过：R={:.6g} Ohm，L={:.6g} H".format(
        float(axis.motor.config.phase_resistance),
        float(axis.motor.config.phase_inductance),
    ))

    if input("编码器偏置校准会再次转动电机；准备好后输入 Y：").strip().upper() != "Y":
        print("已完成电机校准；编码器尚未校准。")
        return True

    distance = float(enc.calib_scan_distance)
    omega = float(enc.calib_scan_omega)
    pole_pairs = int(axis.motor.config.pole_pairs)
    if not (math.isfinite(distance) and distance > 0
            and math.isfinite(omega) and omega > 0):
        raise RuntimeError("编码器扫描距离/速度参数无效")
    enc.pre_calibrated = False
    timeout_s = max(45.0, 1.0 + 2.0 * distance / omega + 10.0)
    wait_calibration(axis, AXIS_STATE_ENCODER_OFFSET_CALIBRATION,
                     "M1 SPI 编码器偏置校准", timeout_s=timeout_s)

    response = float(axis.encoder.calib_scan_response)
    expected = distance * ENCODER_CPR / (2.0 * math.pi * pole_pairs)
    direction = int(axis.motor.config.direction)
    if (not axis.encoder.is_ready or direction not in (-1, 1)
            or not math.isfinite(response) or response <= 0
            or abs(response - expected) / expected > ENCODER_CALIB_RANGE):
        raise RuntimeError(
            "M1 编码器校准结果未通过：ready={}，scan_response={:.2f}，"
            "expected={:.2f}，direction={}。请检查 CPR/极对数、磁铁安装、"
            "电机相线与编码器是否在电机转子侧；不要反复清错重试。".format(
                bool(axis.encoder.is_ready), response, expected, direction
            )
        )
    enc.pre_calibrated = True
    axis.config.startup_encoder_offset_calibration = False
    print("SPI 编码器校准通过：response={:.2f}，expected={:.2f}，"
          "offset={}，direction={}".format(
              response, expected, int(enc.offset), direction
          ))
    return True


def main():
    print("M3508 双路板 M1/axis1 单路 SPI 校准工具；不会操作 M0/axis0，也不会自动清错。")
    try:
        device = connect_device(timeout_s=10)
    except Exception as exc:
        print("连接失败：{}".format(exc))
        return 1
    if device is None:
        print("未找到 ODrive；检查主电源、USB 和驱动。")
        return 1
    show_status(device)

    changed = False
    requires_reboot = False
    while True:
        print("\ns1 设置 M1 参数 | c1 校准 M1 电机与 SPI 编码器 | d 诊断 | q 退出")
        choice = input("选择：").strip().lower()
        try:
            if choice == "q":
                break
            if choice == "d":
                show_status(device)
            elif choice == "s1":
                if configure_m1(device):
                    changed = True
                    requires_reboot = True
            elif choice == "c1":
                if calibrate_m1(device):
                    changed = True
            else:
                print("无效选项。")
        except KeyboardInterrupt:
            print("收到中断。")
            try:
                device.axis1.requested_state = AXIS_STATE_IDLE
            except Exception:
                pass
        except Exception as exc:
            print("操作停止：{}".format(exc))
            print("未自动清除故障。输入 d 查看 M1 状态；如故障锁存，请先查明原因。")

    if changed and input("本次有参数或校准结果，保存到驱动器？输入 Y：").strip().upper() == "Y":
        save_device = device
        try:
            save_device.save_configuration()
        except AttributeError:
            # Calibration can leave the original Fibre proxy stale even while
            # the board is healthy. Re-discover it and retry the explicitly
            # confirmed save once using a fresh proxy.
            print("当前 USB 连接句柄已失效，重新连接后重试保存……")
            try:
                save_device = connect_device(timeout_s=10)
                save_device.save_configuration()
            except Exception as exc:
                print("重新连接后仍未能确认保存：{}。请重新连接并检查配置。".format(exc))
                return 1
        except Exception as exc:
            print("保存失败：{}。驱动器未确认保存；请重新连接后检查配置。".format(exc))
            return 1
        print("配置已保存。")
        if requires_reboot:
            if input("SPI 参数变更需重启后校准；现在重启？输入 Y：").strip().upper() == "Y":
                try:
                    save_device.reboot()
                except Exception:
                    pass
                print("已请求重启；驱动器启动后重新运行本程序并选择 c1。")
            else:
                print("请手动重启驱动器，再运行本程序选择 c1。")
    elif changed:
        print("本次更改未保存；退出后会丢失。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
