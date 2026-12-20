"""Real Phoenix 6 hardware implementation of IndexerIO.

Mirrors src/main/java/frc/robot/subsystems/indexer/IndexerIOHardware.java.
"""

from phoenix6 import BaseStatusSignal
from phoenix6.configs import CANrangeConfiguration, TalonFXConfiguration
from phoenix6.controls import Follower, NeutralOut, VelocityVoltage, VoltageOut
from phoenix6.hardware import CANrange, TalonFX

import constants
from utilities import phoenix_util

from .indexer_io import IndexerIO, IndexerIOInputs


# =====================================================================
# Configuration Builders
# =====================================================================
def _conveyor_config() -> TalonFXConfiguration:
    cfg = constants.Indexer.ConveyorConfig
    config = TalonFXConfiguration()

    config.motor_output.neutral_mode = cfg.NEUTRAL_MODE
    config.motor_output.inverted = cfg.INVERTED

    config.current_limits.supply_current_limit = cfg.SUPPLY_CURRENT_LIMIT
    config.current_limits.supply_current_limit_enable = True
    config.current_limits.stator_current_limit = cfg.STATOR_CURRENT_LIMIT
    config.current_limits.stator_current_limit_enable = True

    config.voltage.peak_forward_voltage = cfg.PEAK_FORWARD_VOLTAGE
    config.voltage.peak_reverse_voltage = cfg.PEAK_REVERSE_VOLTAGE

    # Slot 0 - used by VelocityVoltage for conveyor forward.
    config.slot0.k_v = cfg.SLOT0_KV
    config.slot0.k_p = cfg.SLOT0_KP

    return config


def _kicker_leader_config() -> TalonFXConfiguration:
    cfg = constants.Indexer.KickerLeaderConfig
    config = TalonFXConfiguration()

    config.motor_output.neutral_mode = cfg.NEUTRAL_MODE
    config.motor_output.inverted = cfg.INVERTED

    config.current_limits.supply_current_limit = cfg.SUPPLY_CURRENT_LIMIT
    config.current_limits.supply_current_limit_enable = True
    config.current_limits.stator_current_limit = cfg.STATOR_CURRENT_LIMIT
    config.current_limits.stator_current_limit_enable = True

    config.voltage.peak_forward_voltage = cfg.PEAK_FORWARD_VOLTAGE
    config.voltage.peak_reverse_voltage = cfg.PEAK_REVERSE_VOLTAGE

    # Slot 0 - used by VelocityVoltage for kicker forward.
    config.slot0.k_v = cfg.SLOT0_KV
    config.slot0.k_p = cfg.SLOT0_KP

    return config


def _kicker_follower_config() -> TalonFXConfiguration:
    cfg = constants.Indexer.KickerFollowerConfig
    config = TalonFXConfiguration()

    # Direction is governed by the Follower request; INVERTED is not set here.
    config.motor_output.neutral_mode = cfg.NEUTRAL_MODE

    config.current_limits.supply_current_limit = cfg.SUPPLY_CURRENT_LIMIT
    config.current_limits.supply_current_limit_enable = True
    config.current_limits.stator_current_limit = cfg.STATOR_CURRENT_LIMIT
    config.current_limits.stator_current_limit_enable = True

    config.voltage.peak_forward_voltage = cfg.PEAK_FORWARD_VOLTAGE
    config.voltage.peak_reverse_voltage = cfg.PEAK_REVERSE_VOLTAGE

    return config


def _chute_canrange_config() -> CANrangeConfiguration:
    sensor_cfg = constants.Indexer.ChuteSensorConfig
    config = CANrangeConfiguration()

    config.proximity_params.proximity_threshold = constants.Indexer.FUEL_DETECTION_DISTANCE
    config.proximity_params.proximity_hysteresis = sensor_cfg.PROXIMITY_HYSTERESIS
    config.fov_params.fov_range_x = sensor_cfg.FOV_RANGE_X
    config.fov_params.fov_range_y = sensor_cfg.FOV_RANGE_Y

    return config


# =====================================================================
# Hardware IO
# =====================================================================
class IndexerIOHardware(IndexerIO):
    """Owns Phoenix 6 devices and translates status signals into IndexerIOInputs."""

    def __init__(self) -> None:
        self._conveyor_motor = TalonFX(
            constants.Indexer.CONVEYOR_MOTOR_ID, constants.RIO_CANBUS
        )
        self._kicker_motor_lead = TalonFX(
            constants.Indexer.KICKER_LEFT_MOTOR_ID, constants.RIO_CANBUS
        )
        self._kicker_motor_follow = TalonFX(
            constants.Indexer.KICKER_RIGHT_MOTOR_ID, constants.RIO_CANBUS
        )
        self._chute_tof = CANrange(
            constants.Indexer.CHUTE_TOF_ID, constants.RIO_CANBUS
        )

        # Control requests (forward uses VelocityVoltage; reverse/popper use VoltageOut).
        self._conveyor_velocity_request = VelocityVoltage(0.0).with_slot(0).with_enable_foc(False)
        self._conveyor_voltage_request = VoltageOut(0.0).with_enable_foc(False)
        self._kicker_lead_velocity_request = VelocityVoltage(0.0).with_slot(0).with_enable_foc(False)
        self._kicker_lead_voltage_request = VoltageOut(0.0).with_enable_foc(False)
        self._neutral_request = NeutralOut()
        self._kicker_follower_request = Follower(
            constants.Indexer.KICKER_LEFT_MOTOR_ID,
            constants.Indexer.KickerFollowerConfig.FOLLOWER_ALIGNMENT,
        )

        # Apply configs with retry logic to catch devices still booting on RIO CAN.
        phoenix_util.apply_config(
            "Conveyor",
            lambda: self._conveyor_motor.configurator.apply(_conveyor_config()),
        )
        phoenix_util.apply_config(
            "Kicker Lead",
            lambda: self._kicker_motor_lead.configurator.apply(_kicker_leader_config()),
        )
        phoenix_util.apply_config(
            "Kicker Follow",
            lambda: self._kicker_motor_follow.configurator.apply(_kicker_follower_config()),
        )
        phoenix_util.apply_config(
            "Chute ToF",
            lambda: self._chute_tof.configurator.apply(_chute_canrange_config()),
        )

        # Follower must be commanded after configs are applied.
        self._kicker_motor_follow.set_control(self._kicker_follower_request)

        # Cached status signals
        self._conveyor_velocity = self._conveyor_motor.get_velocity()
        self._conveyor_current = self._conveyor_motor.get_supply_current()
        self._kicker_lead_velocity = self._kicker_motor_lead.get_velocity()
        self._kicker_follow_velocity = self._kicker_motor_follow.get_velocity()
        self._kicker_lead_current = self._kicker_motor_lead.get_supply_current()
        self._kicker_follow_current = self._kicker_motor_follow.get_supply_current()
        self._chute_distance = self._chute_tof.get_distance()
        self._chute_is_detected = self._chute_tof.get_is_detected()

    def update_inputs(self, inputs: IndexerIOInputs) -> None:
        BaseStatusSignal.refresh_all(
            self._conveyor_velocity,
            self._conveyor_current,
            self._kicker_lead_velocity,
            self._kicker_lead_current,
            self._kicker_follow_current,
            self._kicker_follow_velocity,
            self._chute_distance,
            self._chute_is_detected,
        )

        inputs.conveyor_velocity_rps = float(self._conveyor_velocity.value)
        inputs.conveyor_current_amps = float(self._conveyor_current.value)
        inputs.kicker_lead_velocity_rps = float(self._kicker_lead_velocity.value)
        inputs.kicker_lead_current_amps = float(self._kicker_lead_current.value)
        inputs.kicker_follow_current_amps = float(self._kicker_follow_current.value)
        inputs.chute_distance_meters = float(self._chute_distance.value)
        inputs.chute_detected = bool(self._chute_is_detected.value)

    def set_conveyor_velocity(self, rps: float) -> None:
        self._conveyor_motor.set_control(self._conveyor_velocity_request.with_velocity(rps))

    def set_conveyor_motor(self, volts: float) -> None:
        self._conveyor_motor.set_control(self._conveyor_voltage_request.with_output(volts))

    def set_kicker_velocity(self, rps: float) -> None:
        self._kicker_motor_lead.set_control(
            self._kicker_lead_velocity_request.with_velocity(rps)
        )

    def set_kicker_motor_volts(self, volts: float) -> None:
        self._kicker_motor_lead.set_control(
            self._kicker_lead_voltage_request.with_output(volts)
        )

    def stop(self) -> None:
        self._conveyor_motor.set_control(self._neutral_request)
        # Stop leader only - follower mirrors the leader's neutral output automatically.
        self._kicker_motor_lead.set_control(self._neutral_request)
