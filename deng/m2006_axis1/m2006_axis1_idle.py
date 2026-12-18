"""Stop axis1 and confirm IDLE. Does not calibrate, clear errors, or save config."""

from m2006_axis1_control import (
    AXIS_STATE_IDLE, axis_errors, connect_device, wait_for_state,
)


def set_axis_idle(axis, timeout_s=5.0):
    # Disarm before changing setpoints: writing position while armed can cause motion.
    axis.requested_state = AXIS_STATE_IDLE
    if not wait_for_state(axis, AXIS_STATE_IDLE, timeout_s):
        raise RuntimeError("axis1 未能进入 IDLE；故障：{}".format(axis_errors(axis) or "无"))
    axis.controller.input_vel = 0.0
    axis.controller.input_torque = 0.0
    axis.controller.input_pos = float(axis.encoder.pos_estimate)
    if axis.current_state != AXIS_STATE_IDLE:
        raise RuntimeError("axis1 状态再次变化；请退出其他控制程序后重试")


def main():
    print("连接驱动器，将 axis1 切到 IDLE（会释放电机保持力）……")
    try:
        device = connect_device()
        axis = device.axis1
        set_axis_idle(axis)
        print("成功：axis1 已进入 IDLE（状态=1），速度/力矩指令已归零。")
        errors = axis_errors(axis)
        if errors:
            print("仍有故障（未清除）：{}".format(errors))
        if axis.config.startup_closed_loop_control:
            print("上电自动闭环仍启用；本脚本只退出本次控制，不保存启动配置。")
        return 0
    except Exception as exc:
        print("停止失败：{}".format(exc))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
