"""Phoenix 6 configuration helpers.

Mirrors src/main/java/frc/robot/utilities/PhoenixUtil.java.
"""

from collections.abc import Callable

from phoenix6 import StatusCode
from wpilib import DriverStation

MAX_CONFIG_RETRIES = 5


def apply_config(device_name: str, apply_call: Callable[[], StatusCode]) -> StatusCode:
    """Apply a Phoenix 6 configuration with retry logic.

    A single apply() on the roboRIO CAN bus can return prematurely if a device
    is still booting. Five retries catch transient startup failures. Reports a
    DriverStation warning if all retries fail.
    """
    result = StatusCode.STATUS_CODE_NOT_INITIALIZED
    for _ in range(MAX_CONFIG_RETRIES):
        result = apply_call()
        if result.is_ok():
            return result

    DriverStation.reportWarning(
        f"[PhoenixUtil] {device_name} config failed after {MAX_CONFIG_RETRIES} retries: {result.name}",
        False,
    )
    return result
