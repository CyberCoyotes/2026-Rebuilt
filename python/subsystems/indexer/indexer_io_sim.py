"""Simulation implementation of IndexerIO.

Mirrors src/main/java/frc/robot/subsystems/indexer/IndexerIOSim.java.

Instantiates the conveyor + kicker leader/follower TalonFX objects so they
appear in the Sim GUI, and drives leader rotors from DCMotorSim physics.
The chute CANrange is not instantiated; chute detection is controlled by
``simulate_game_piece_in_chute()`` for test injection.
"""

from phoenix6 import BaseStatusSignal
from phoenix6.configs import TalonFXConfiguration
from phoenix6.controls import Follower, NeutralOut, VelocityVoltage, VoltageOut
from phoenix6.hardware import TalonFX
from phoenix6.sim import TalonFXSimState
from wpilib import RobotController
from wpilib.simulation import DCMotorSim
from wpimath.system.plant import DCMotor, LinearSystemId

import constants

from .indexer_io import IndexerIO, IndexerIOInputs

_LOOP_PERIOD_SEC = 0.020
_MOTOR_GEARBOX = DCMotor.krakenX60(1)
_MOI_KG_M2 = 0.001
_GEARING = 1.0


# =====================================================================
# Configuration Builders
# =====================================================================
def _conveyor_config() -> TalonFXConfiguration:
    cfg = constants.Indexer.ConveyorConfig
    config = TalonFXConfiguration()
    config.motor_output.neutral_mode = cfg.NEUTRAL_MODE
    config.motor_output.inverted = cfg.INVERTED
    config.slot0.k_v = cfg.SLOT0_KV
    config.slot0.k_p = cfg.SLOT0_KP
    return config


def _kicker_leader_config() -> TalonFXConfiguration:
    cfg = constants.Indexer.KickerLeaderConfig
    config = TalonFXConfiguration()
    config.motor_output.neutral_mode = cfg.NEUTRAL_MODE
    config.motor_output.inverted = cfg.INVERTED
    config.slot0.k_v = cfg.SLOT0_KV
    config.slot0.k_p = cfg.SLOT0_KP
    return config


def _kicker_follower_config() -> TalonFXConfiguration:
    cfg = constants.Indexer.KickerFollowerConfig
    config = TalonFXConfiguration()
    config.motor_output.neutral_mode = cfg.NEUTRAL_MODE
    return config


def _step_physics(sim_state: TalonFXSimState, plant: DCMotorSim) -> None:
    sim_state.set_supply_voltage(RobotController.getBatteryVoltage())
    plant.setInputVoltage(sim_state.motor_voltage)
    plant.update(_LOOP_PERIOD_SEC)
    sim_state.set_raw_rotor_position(plant.getAngularPositionRotations())
    sim_state.set_rotor_velocity(plant.getAngularVelocityRPM() / 60.0)


# =====================================================================
# Simulation IO
# =====================================================================
class IndexerIOSim(IndexerIO):
    """Physics-backed simulation IO for the indexer motors and chute sensor."""

    def __init__(self) -> None:
        self._conveyor = TalonFX(constants.Indexer.CONVEYOR_MOTOR_ID, constants.RIO_CANBUS)
        self._kicker_leader = TalonFX(
            constants.Indexer.KICKER_LEFT_MOTOR_ID, constants.RIO_CANBUS
        )
        self._kicker_follower = TalonFX(
            constants.Indexer.KICKER_RIGHT_MOTOR_ID, constants.RIO_CANBUS
        )

        self._conveyor.configurator.apply(_conveyor_config())
        self._kicker_leader.configurator.apply(_kicker_leader_config())
        self._kicker_follower.configurator.apply(_kicker_follower_config())

        self._kicker_follower.set_control(
            Follower(
                constants.Indexer.KICKER_LEFT_MOTOR_ID,
                constants.Indexer.KickerFollowerConfig.FOLLOWER_ALIGNMENT,
            )
        )

        self._conveyor_sim = self._conveyor.sim_state
        self._kicker_leader_sim = self._kicker_leader.sim_state

        self._conveyor_plant = DCMotorSim(
            LinearSystemId.DCMotorSystem(_MOTOR_GEARBOX, _MOI_KG_M2, _GEARING),
            _MOTOR_GEARBOX,
        )
        self._kicker_plant = DCMotorSim(
            LinearSystemId.DCMotorSystem(_MOTOR_GEARBOX, _MOI_KG_M2, _GEARING),
            _MOTOR_GEARBOX,
        )

        self._conveyor_velocity_request = VelocityVoltage(0.0).with_slot(0).with_enable_foc(False)
        self._conveyor_voltage_request = VoltageOut(0.0).with_enable_foc(False)
        self._kicker_velocity_request = VelocityVoltage(0.0).with_slot(0).with_enable_foc(False)
        self._kicker_voltage_request = VoltageOut(0.0).with_enable_foc(False)
        self._neutral_request = NeutralOut()

        self._conveyor_velocity = self._conveyor.get_velocity()
        self._conveyor_current = self._conveyor.get_supply_current()
        self._kicker_lead_velocity = self._kicker_leader.get_velocity()
        self._kicker_lead_current = self._kicker_leader.get_supply_current()
        self._kicker_follow_current = self._kicker_follower.get_supply_current()

        self._chute_detected = False

    def update_inputs(self, inputs: IndexerIOInputs) -> None:
        _step_physics(self._conveyor_sim, self._conveyor_plant)
        _step_physics(self._kicker_leader_sim, self._kicker_plant)

        BaseStatusSignal.refresh_all(
            self._conveyor_velocity,
            self._conveyor_current,
            self._kicker_lead_velocity,
            self._kicker_lead_current,
            self._kicker_follow_current,
        )

        inputs.conveyor_velocity_rps = float(self._conveyor_velocity.value)
        inputs.conveyor_current_amps = float(self._conveyor_current.value)
        inputs.kicker_lead_velocity_rps = float(self._kicker_lead_velocity.value)
        inputs.kicker_lead_current_amps = float(self._kicker_lead_current.value)
        inputs.kicker_follow_current_amps = float(self._kicker_follow_current.value)

        inputs.chute_distance_meters = 0.05 if self._chute_detected else 1.0
        inputs.chute_detected = self._chute_detected

    def set_conveyor_velocity(self, rps: float) -> None:
        self._conveyor.set_control(self._conveyor_velocity_request.with_velocity(rps))

    def set_conveyor_motor(self, volts: float) -> None:
        self._conveyor.set_control(self._conveyor_voltage_request.with_output(volts))

    def set_kicker_velocity(self, rps: float) -> None:
        self._kicker_leader.set_control(self._kicker_velocity_request.with_velocity(rps))

    def set_kicker_motor_volts(self, volts: float) -> None:
        self._kicker_leader.set_control(self._kicker_voltage_request.with_output(volts))

    def stop(self) -> None:
        self._conveyor.set_control(self._neutral_request)
        self._kicker_leader.set_control(self._neutral_request)

    def simulate_game_piece_in_chute(self, present: bool) -> None:
        """Inject a simulated game piece into (or clear it from) the chute."""
        self._chute_detected = present
