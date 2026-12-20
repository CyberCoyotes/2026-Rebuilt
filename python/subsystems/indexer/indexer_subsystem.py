"""Indexer subsystem implementation in Python (RobotPy / commands2).

Mirrors src/main/java/frc/robot/subsystems/indexer/IndexerSubsystem.java.
"""

from enum import Enum
import math

import commands2
from commands2 import cmd
from ntcore import NetworkTableInstance
from wpilib import Timer

import constants

from .indexer_io import IndexerIO, IndexerIOInputs


# =====================================================================
# Indexer State
# =====================================================================
class IndexerState(Enum):
    """Tracks what the indexer is currently doing."""

    IDLE = "IDLE"
    FEEDING = "FEEDING"
    EJECTING = "EJECTING"
    SENDING_FUEL = "SENDING_FUEL"


class IndexerSubsystem(commands2.Subsystem):
    """Controls the hopper conveyor, kicker leader/follower, and chute ToF sensor."""

    # =====================================================================
    # Constructor
    # =====================================================================
    def __init__(self, io: IndexerIO) -> None:
        super().__init__()

        # IO Layer
        self._io = io
        self._inputs = IndexerIOInputs()

        # State
        self._current_state = IndexerState.IDLE
        self._is_fuel_detected = False
        # True once fuel has been seen at least once since last reset; guards is_chute_empty().
        self._has_seen_fuel = False
        self._last_detection_timestamp = -1.0
        self._seconds_since_last_detection = math.inf

        # Elastic Dashboard NetworkTables publishers (same paths as Java)
        indexer_table = NetworkTableInstance.getDefault().getTable("Indexer")
        self._chute_detected_pub = indexer_table.getBooleanTopic("Chute/IsFuelDetected").publish()
        self._fuel_status_color_pub = indexer_table.getStringTopic("Chute/FuelStatus").publish()
        self._chute_empty_pub = indexer_table.getBooleanTopic("Chute/IsChuteEmpty").publish()

    # =====================================================================
    # Periodic
    # =====================================================================
    def periodic(self) -> None:
        self._io.update_inputs(self._inputs)
        now = Timer.getFPGATimestamp()

        # Fuel detected when beam distance is shorter than the ball threshold.
        self._is_fuel_detected = (
            self._inputs.chute_distance_meters < constants.Indexer.FUEL_DETECTION_DISTANCE
        )

        # Track first-ever detection and time since last detection.
        if self._is_fuel_detected:
            self._has_seen_fuel = True
            self._last_detection_timestamp = now

        if self._last_detection_timestamp >= 0.0:
            self._seconds_since_last_detection = now - self._last_detection_timestamp
        else:
            self._seconds_since_last_detection = math.inf

        self._publish_telemetry()

    def _publish_telemetry(self) -> None:
        self._chute_detected_pub.set(self._is_fuel_detected)
        # YELLOW = fuel present, RED = no fuel (matches Elastic Dashboard color widget).
        self._fuel_status_color_pub.set("YELLOW" if self._is_fuel_detected else "RED")
        self._chute_empty_pub.set(self.is_chute_empty())

    # =====================================================================
    # State
    # =====================================================================
    def _set_state(self, state: IndexerState) -> None:
        self._current_state = state

    def get_state(self) -> IndexerState:
        """Return the current IndexerState."""
        return self._current_state

    # =====================================================================
    # Motor Control
    # =====================================================================
    def conveyor_forward(self) -> None:
        """Run conveyor forward using closed-loop velocity control."""
        self._io.set_conveyor_velocity(constants.Indexer.CONVEYOR_FORWARD_RPS)

    def reverse_conveyor(self) -> None:
        """Run conveyor in reverse using open-loop voltage."""
        self._io.set_conveyor_motor(constants.Indexer.CONVEYOR_REVERSE_VOLTAGE)

    def conveyor_air_popper(self) -> None:
        """Run conveyor at air-popper voltage."""
        self._io.set_conveyor_motor(constants.Indexer.CONVEYOR_POPPER_VOLTAGE)

    def conveyor_stop(self) -> None:
        """Set conveyor motor output to 0 V."""
        self._io.set_conveyor_motor(0.0)

    def kicker_forward(self) -> None:
        """Run kicker leader forward using closed-loop velocity control."""
        self._io.set_kicker_velocity(constants.Indexer.KICKER_FORWARD_RPS)

    def indexer_reverse(self) -> None:
        """Run kicker in reverse using open-loop voltage."""
        self._io.set_kicker_motor_volts(constants.Indexer.KICKER_REVERSE_VOLTAGE)

    def indexer_air_popper(self) -> None:
        """Run kicker at air-popper voltage."""
        self._io.set_kicker_motor_volts(constants.Indexer.KICKER_POPPER_VOLTAGE)

    def indexer_stop(self) -> None:
        """Set kicker motor output to 0 V."""
        self._io.set_kicker_motor_volts(0.0)

    def stop(self) -> None:
        """Stop both conveyor and kicker motors via the IO layer."""
        self._io.stop()

    def set_conveyor_volts(self, volts: float) -> None:
        """Set raw conveyor motor voltage."""
        self._io.set_conveyor_motor(volts)

    def set_indexer_volts(self, volts: float) -> None:
        """Set raw kicker leader motor voltage."""
        self._io.set_kicker_motor_volts(volts)

    # =====================================================================
    # Sensor Queries
    # =====================================================================
    def is_fuel_detected(self) -> bool:
        """Return True if fuel is currently detected in the chute."""
        return self._is_fuel_detected

    def get_seconds_since_last_detection(self) -> float:
        """Return elapsed seconds since fuel was last detected (inf if never seen)."""
        return self._seconds_since_last_detection

    def is_chute_empty(self) -> bool:
        """Return True when the chute is clear and fuel was previously seen.

        Requires at least one detection since the last reset (``_has_seen_fuel``),
        then no detection for ``FUEL_CLEAR_TIME`` seconds.
        """
        return (
            self._has_seen_fuel
            and not self._is_fuel_detected
            and self._seconds_since_last_detection >= constants.Indexer.FUEL_CLEAR_TIME
        )

    def reset_chute_tracking(self) -> None:
        """Reset chute tracking state before starting a new autonomous shot."""
        self._has_seen_fuel = False
        self._last_detection_timestamp = -1.0
        self._seconds_since_last_detection = math.inf

    # =====================================================================
    # Command Factories
    # =====================================================================
    def reverse(self) -> commands2.Command:
        """Reverse kicker while held; stop and return to IDLE on release."""

        def _start() -> None:
            self._set_state(IndexerState.EJECTING)
            # self.reverse_conveyor()  # Disabled in Java parity
            self.indexer_reverse()

        def _end() -> None:
            self.stop()
            self._set_state(IndexerState.IDLE)

        return cmd.startEnd(_start, _end, self).withName("Reverse Indexer")

    def feed(self) -> commands2.Command:
        """Run conveyor and kicker forward while held; stop and return to IDLE on release."""

        def _start() -> None:
            self._set_state(IndexerState.FEEDING)
            self.conveyor_forward()
            self.kicker_forward()

        def _end() -> None:
            self.stop()
            self._set_state(IndexerState.IDLE)

        return cmd.startEnd(_start, _end, self).withName("Feed Fuel")

    def feed_timed(self, duration_seconds: float) -> commands2.Command:
        """Run conveyor and kicker forward for a fixed duration, then stop."""

        def _start() -> None:
            self._set_state(IndexerState.FEEDING)
            self.conveyor_forward()
            self.kicker_forward()

        def _stop() -> None:
            self.stop()
            self._set_state(IndexerState.IDLE)

        return cmd.sequence(
            cmd.runOnce(_start, self),
            cmd.waitSeconds(duration_seconds),
            cmd.runOnce(_stop, self),
        ).withName(f"Feed Fuel Timed({duration_seconds}s)")

    def eject(self, duration_seconds: float) -> commands2.Command:
        """Reverse both motors for a fixed duration to clear a jam, then stop."""

        def _start() -> None:
            self._set_state(IndexerState.EJECTING)
            self.reverse_conveyor()
            self.indexer_reverse()

        def _stop() -> None:
            self.stop()
            self._set_state(IndexerState.IDLE)

        return cmd.sequence(
            cmd.runOnce(_start, self),
            cmd.waitSeconds(duration_seconds),
            cmd.runOnce(_stop, self),
        ).withName(f"Eject({duration_seconds}s)")

    def stop_command(self) -> commands2.Command:
        """Stop all motors immediately and return to IDLE."""

        def _stop() -> None:
            self.stop()
            self._set_state(IndexerState.IDLE)

        return cmd.runOnce(_stop, self).withName("StopIndexer")

    def wait_for_chute_empty(self) -> commands2.Command:
        """Reset chute tracking and wait until ``is_chute_empty()`` returns True.

        Pair with ``.withTimeout(...)`` so a missed ball cannot stall autonomous.
        """
        return cmd.sequence(
            cmd.runOnce(self.reset_chute_tracking),
            cmd.waitUntil(self.is_chute_empty),
        ).withName("WaitForChuteEmpty")

    def feed_until_chute_empty(self, safety_timeout: float) -> commands2.Command:
        """Feed until chute sensor confirms ball cleared, with a safety timeout."""

        def _start() -> None:
            self._set_state(IndexerState.FEEDING)
            self.conveyor_forward()
            self.kicker_forward()

        def _end() -> None:
            self.stop()
            self._set_state(IndexerState.IDLE)

        return cmd.sequence(
            cmd.runOnce(self.reset_chute_tracking),
            cmd.startEnd(_start, _end, self)
            .until(self.is_chute_empty)
            .withTimeout(safety_timeout),
        ).withName("FeedUntilChuteEmpty")

    def conveyor_ramp_up(
        self, ramp_seconds: float, target_volts: float
    ) -> commands2.Command:
        """Ramp conveyor voltage from 0 V to ``target_volts`` over ``ramp_seconds``."""
        start_time = [0.0]

        def _start() -> None:
            self._set_state(IndexerState.SENDING_FUEL)
            start_time[0] = Timer.getFPGATimestamp()

        def _run() -> None:
            elapsed = Timer.getFPGATimestamp() - start_time[0]
            progress = min(1.0, elapsed / max(0.001, ramp_seconds))
            self.set_conveyor_volts(target_volts * progress)

        def _end(_interrupted: bool) -> None:
            self.conveyor_stop()
            self._set_state(IndexerState.IDLE)

        return (
            self.startRun(_start, _run)
            .finallyDo(_end)
            .withName("ConveyorRampUp")
        )

    def conveyor_reverse_then_forward_hold(self) -> commands2.Command:
        """Test profile: -8 V for 250 ms, then +2 V until interrupted."""

        def _start_reverse() -> None:
            self._set_state(IndexerState.SENDING_FUEL)
            self.set_conveyor_volts(-8.0)

        def _end(_interrupted: bool) -> None:
            self.conveyor_stop()
            self._set_state(IndexerState.IDLE)

        return (
            cmd.sequence(
                cmd.runOnce(_start_reverse, self),
                cmd.waitSeconds(0.250),
                cmd.run(lambda: self.set_conveyor_volts(2.0), self),
            )
            .finallyDo(_end)
            .withName("ConveyorReverseThenForwardHold")
        )

    def conveyor_pulse_profile(self) -> commands2.Command:
        """Test profile: 4 V for 1 s, then 2 V for 2 s, repeated until interrupted."""

        def _start_high() -> None:
            self._set_state(IndexerState.SENDING_FUEL)
            self.set_conveyor_volts(4.0)

        def _end(_interrupted: bool) -> None:
            self.conveyor_stop()
            self._set_state(IndexerState.IDLE)

        return (
            cmd.repeatingSequence(
                cmd.runOnce(_start_high, self),
                cmd.waitSeconds(1.0),
                cmd.runOnce(lambda: self.set_conveyor_volts(2.0), self),
                cmd.waitSeconds(2.0),
            )
            .finallyDo(_end)
            .withName("ConveyorPulseProfile")
        )
