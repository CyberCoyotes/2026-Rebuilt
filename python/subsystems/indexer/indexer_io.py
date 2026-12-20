"""Hardware abstraction interface for the indexer subsystem.

Mirrors src/main/java/frc/robot/subsystems/indexer/IndexerIO.java.

Pattern:
  - IndexerIO:         Base interface with no-op defaults (this file)
  - IndexerIOHardware: Real Phoenix 6 hardware implementation
  - IndexerIOSim:      DCMotorSim + TalonFXSimState simulation implementation
"""

from dataclasses import dataclass


@dataclass
class IndexerIOInputs:
    """All sensor data read from indexer hardware each 20 ms cycle."""

    # Conveyor motor (used for jam detection)
    conveyor_velocity_rps: float = 0.0
    conveyor_current_amps: float = 0.0

    # Kicker motors (used for jam detection)
    kicker_lead_velocity_rps: float = 0.0
    kicker_lead_current_amps: float = 0.0
    kicker_follow_current_amps: float = 0.0

    # Chute CANrange (raw distance kept for threshold tuning in AdvantageScope)
    chute_distance_meters: float = 0.0
    chute_detected: bool = False


class IndexerIO:
    """Base IO interface defining what indexer hardware can do.

    Subclasses override only the methods they support; default implementations
    are no-ops so this class can also stand in for log replay or unit tests.
    """

    def update_inputs(self, inputs: IndexerIOInputs) -> None:
        """Populate ``inputs`` with current sensor data every 20 ms cycle."""

    def set_conveyor_velocity(self, rps: float) -> None:
        """Command conveyor closed-loop velocity (VelocityVoltage, Slot 0).

        Args:
            rps: Target velocity in rotations per second (positive = toward indexer).
        """

    def set_conveyor_motor(self, volts: float) -> None:
        """Command conveyor open-loop voltage (VoltageOut).

        Args:
            volts: Positive = toward indexer, negative = reverse.
        """

    def set_kicker_velocity(self, rps: float) -> None:
        """Command kicker leader closed-loop velocity (VelocityVoltage, Slot 0).

        The follower motor mirrors the leader automatically.

        Args:
            rps: Target velocity in rotations per second (positive = toward shooter).
        """

    def set_kicker_motor_volts(self, volts: float) -> None:
        """Command kicker leader open-loop voltage (VoltageOut).

        Args:
            volts: Positive = toward shooter, negative = reverse.
        """

    def stop(self) -> None:
        """Stop both conveyor and kicker motors."""
