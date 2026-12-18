"""Write the M3508 P19 KV-derived torque constant to a single-axis Deng ODrive.

This only updates axis0.motor.config.torque_constant and saves the ODrive
configuration. It does not move the motor or run motor/encoder calibration.
ODrive stores torque_constant, not KV, so KV=470 rpm/V becomes 8.27 / 470 Nm/A.
"""

import platform
import sys


# Some Windows Python installs report an empty platform.machine(), although
# the installed ODrive package includes its 64-bit Windows libfibre DLL.
if sys.platform == "win32" and not platform.machine():
    platform.machine = lambda: "AMD64"

import odrive
from odrive.enums import AXIS_STATE_IDLE


MOTOR_KV_RPM_PER_V = 470.0
TORQUE_CONSTANT_NM_PER_A = 8.27 / MOTOR_KV_RPM_PER_V
AXIS_NAME = "axis0"


def main():
    print("M3508 P19 single-axis Deng ODrive KV configuration")
    print("KV: {:.1f} rpm/V".format(MOTOR_KV_RPM_PER_V))
    print("ODrive torque_constant: {:.8f} Nm/A".format(
        TORQUE_CONSTANT_NM_PER_A
    ))
    print("This writes axis0 only; it does not move or calibrate the motor.")

    try:
        device = odrive.find_any(timeout=10)
    except TimeoutError as exc:
        raise RuntimeError(
            "ODrive Native USB interface was not found. In Windows Device "
            "Manager, check 'ODrive 3.5 Native Interface (Interface 2)'; "
            "odrivetool needs its WinUSB/libusb driver. The CDC COM port alone "
            "is not the Fibre connection used by this script."
        ) from exc
    axis = getattr(device, AXIS_NAME)

    print("Connected firmware {}.{}.{}; hardware {}.{}.{}".format(
        device.fw_version_major,
        device.fw_version_minor,
        device.fw_version_revision,
        device.hw_version_major,
        device.hw_version_minor,
        device.hw_version_revision,
    ))

    state = int(axis.current_state)
    if state != AXIS_STATE_IDLE:
        raise RuntimeError(
            "axis0 must be IDLE before writing configuration (state={}).".format(
                state
            )
        )

    old_value = float(axis.motor.config.torque_constant)
    print("Current axis0 torque_constant: {:.8f} Nm/A".format(old_value))
    print("Writing {:.8f} Nm/A to axis0...".format(
        TORQUE_CONSTANT_NM_PER_A
    ))

    axis.motor.config.torque_constant = TORQUE_CONSTANT_NM_PER_A
    readback = float(axis.motor.config.torque_constant)
    if abs(readback - TORQUE_CONSTANT_NM_PER_A) > 1e-6:
        raise RuntimeError(
            "RAM readback mismatch: expected {:.8f}, got {:.8f}.".format(
                TORQUE_CONSTANT_NM_PER_A, readback
            )
        )

    device.save_configuration()
    print("Saved. ODrive is rebooting; reconnect to verify the saved value.")
    try:
        device = odrive.find_any(timeout=15)
    except TimeoutError as exc:
        raise RuntimeError(
            "Configuration was saved and the ODrive rebooted, but it did not "
            "reappear on Native USB for the persistence check. Reconnect and "
            "read axis0.motor.config.torque_constant."
        ) from exc
    readback = float(device.axis0.motor.config.torque_constant)
    if abs(readback - TORQUE_CONSTANT_NM_PER_A) > 1e-6:
        raise RuntimeError(
            "Post-reboot readback mismatch: expected {:.8f}, got {:.8f}.".format(
                TORQUE_CONSTANT_NM_PER_A, readback
            )
        )
    print("Verified after reboot: axis0 torque_constant={:.8f} Nm/A".format(
        readback
    ))
    print("KV=470 rpm/V has been saved as an ODrive torque constant.")


if __name__ == "__main__":
    main()
