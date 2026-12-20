"""Constants for the Python Indexer subsystem rewrite.

Mirrors the Indexer section of src/main/java/frc/robot/Constants.java.
Tuning-history notes are preserved inline where values were changed on hardware.
"""

from phoenix6 import CANBus
from phoenix6.signals import InvertedValue, MotorAlignmentValue, NeutralModeValue

# Native roboRIO CAN bus
RIO_CANBUS = CANBus("rio")


# =====================================================================
# Indexer
# =====================================================================
class Indexer:
    """CAN IDs, setpoints, sensor geometry, and motor configs for the indexer."""

    # CAN IDs (Kraken X60 kicker pair, Kraken X44 conveyor, CANrange chute ToF)
    KICKER_RIGHT_MOTOR_ID = 23
    KICKER_LEFT_MOTOR_ID = 24
    CONVEYOR_MOTOR_ID = 27
    # HOPPER_TOF_ID = 41  # Removed
    CHUTE_TOF_ID = 42

    # Conveyor velocity and voltage setpoints.
    # Starting 2440.0 / 60.0 = 40.67 RPS (observed at 5V); 2600.0 MUCH better.
    CONVEYOR_FORWARD_RPS = 3200.0 / 60.0
    CONVEYOR_REVERSE_VOLTAGE = -7.0
    # Kept to match Java API surface; not used in normal operation.
    CONVEYOR_POPPER_VOLTAGE = 1.0

    # Kicker velocity and voltage setpoints.
    KICKER_FORWARD_RPS = 3100.0 / 60.0  # Tuned 4-24
    KICKER_REVERSE_VOLTAGE = -6.0
    KICKER_POPPER_VOLTAGE = 3.0

    # Chute ToF detection threshold.
    # Used as the CANrange ProximityThreshold so hardware "detected" matches software.
    FUEL_SIZE = 0.1524  # Fuel ball is ~6 inches (meters)
    CHUTE_MAX_DISTANCE = 0.6096  # 24 inches in meters
    # 60% of fuel size accounts for sensor variance for reliable detection.
    FUEL_DETECTION_THRESHOLD = FUEL_SIZE * 0.60
    FUEL_DETECTION_DISTANCE = CHUTE_MAX_DISTANCE - FUEL_DETECTION_THRESHOLD  # ~10 in

    # Time to wait after last detection before considering the chute cleared.
    # TODO: Verify FUEL_CLEAR_TIME against measured chute transit time before next event.
    FUEL_CLEAR_TIME = 2.0  # seconds

    class ConveyorConfig:
        NEUTRAL_MODE = NeutralModeValue.COAST
        INVERTED = InvertedValue.COUNTER_CLOCKWISE_POSITIVE

        SUPPLY_CURRENT_LIMIT = 35.0
        STATOR_CURRENT_LIMIT = 40.0
        PEAK_FORWARD_VOLTAGE = 12.0
        PEAK_REVERSE_VOLTAGE = -12.0

        # VelocityVoltage PID - Slot 0 (conveyor forward).
        # kV derived from observed 5V ~= 2440 RPM (40.67 RPS): 5 / 40.67 ~= 0.123 V/RPS.
        # kP is a conservative starting point; tune with Phoenix Tuner X under load.
        SLOT0_KV = 0.123  # V per RPS feedforward
        SLOT0_KP = 0.1    # V per RPS error

    class KickerLeaderConfig:
        NEUTRAL_MODE = NeutralModeValue.COAST
        INVERTED = InvertedValue.COUNTER_CLOCKWISE_POSITIVE

        SUPPLY_CURRENT_LIMIT = 50.0
        STATOR_CURRENT_LIMIT = 90.0
        PEAK_FORWARD_VOLTAGE = 12.0
        PEAK_REVERSE_VOLTAGE = -12.0

        # VelocityVoltage PID - Slot 0 (kicker forward).
        # kV baseline: 5V / 40.67 RPS ~= 0.123 V/RPS (Kraken X60 - tune on hardware).
        SLOT0_KV = 0.123  # V per RPS feedforward
        SLOT0_KP = 0.1    # V per RPS error

    class KickerFollowerConfig:
        # Direction is governed by the Follower request, so INVERTED is not set.
        NEUTRAL_MODE = NeutralModeValue.COAST
        SUPPLY_CURRENT_LIMIT = 50.0
        STATOR_CURRENT_LIMIT = 90.0
        PEAK_FORWARD_VOLTAGE = 12.0
        PEAK_REVERSE_VOLTAGE = -12.0
        FOLLOWER_ALIGNMENT = MotorAlignmentValue.OPPOSED

    class ChuteSensorConfig:
        # TODO: Verify CANrange hysteresis and FOV against final chute mounting location.
        PROXIMITY_HYSTERESIS = 0.025
        FOV_RANGE_X = 6.75
        FOV_RANGE_Y = 6.75
