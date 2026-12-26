#!/usr/bin/env python3
"""Read the LeKiwi gripper servo registers without commanding it.

The motor host must be stopped first. This program refuses a serial port held
by another process, opens only servo ID 6, reads diagnostic registers, and
closes the port with ``disable_torque=False``. It contains no write operation.

Run it with the LeRobot virtual environment, for example:

    "$HOME/lekiwi_ws/.venv-lerobot/bin/python" scripts/gripper-diagnose.py
"""

import argparse
import json
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lekiwi_rmf.operator_io import motor_serial_port, require_unowned  # noqa: E402

REGISTERS = (
    "Model_Number",
    "Firmware_Major_Version",
    "Firmware_Minor_Version",
    "Min_Position_Limit",
    "Max_Position_Limit",
    "Homing_Offset",
    "Unloading_Condition",
    "LED_Alarm_Condition",
    "Protection_Current",
    "Protection_Time",
    "Overload_Torque",
    "Torque_Enable",
    "Lock",
    "Operating_Mode",
    "Goal_Position",
    "Present_Position",
    "Present_Velocity",
    "Present_Load",
    "Present_Current",
    "Present_Voltage",
    "Present_Temperature",
    "Status",
    "Moving",
)


def read_registers(port):
    try:
        from lerobot.motors import Motor, MotorNormMode
        from lerobot.motors.feetech.feetech import FeetechMotorsBus
    except ImportError as error:
        raise RuntimeError(
            "LeRobot is unavailable; run this script with the LeRobot virtual-environment Python"
        ) from error

    bus = FeetechMotorsBus(
        port=port,
        motors={"arm_gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100)},
    )
    try:
        # The handshake only pings the configured servo and reads its firmware.
        bus.connect(handshake=True)
        values = {}
        errors = {}
        for register in REGISTERS:
            try:
                values[register] = bus.read(register, "arm_gripper", normalize=False, num_retry=2)
            except Exception as error:  # report every readable register, not only the first failure
                errors[register] = str(error)
        return {"port": os.path.realpath(port), "servo_id": 6, "values": values, "errors": errors}
    finally:
        if bus.is_connected:
            # This diagnostic must not change torque state. The stopped host may
            # deliberately have released it; the host service owns restoration.
            bus.disconnect(disable_torque=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="motor serial path (default: detected /dev/serial/by-id device)")
    args = parser.parse_args()
    port = args.port or motor_serial_port()
    if not os.path.exists(port):
        raise RuntimeError(f"motor serial device does not exist: {port}")
    require_unowned(os.path.realpath(port), 'read')
    print(json.dumps(read_registers(port), indent=2, sort_keys=True))


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        print(f"gripper diagnosis failed: {error}", file=sys.stderr)
        raise SystemExit(1)
