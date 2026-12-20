"""Minimal RobotPy harness for running the rewritten Indexer subsystem.

Run from the ``python/`` directory after installing RobotPy:
    py -3 -m robotpy sync
    py -3 -m robotpy sim
    py -3 -m robotpy test
"""

import commands2
import wpilib

from subsystems.indexer import IndexerIOHardware, IndexerIOSim, IndexerSubsystem


class MyRobot(wpilib.TimedRobot):
    """Standalone test harness hosting only the Indexer subsystem."""

    def robotInit(self) -> None:
        if wpilib.RobotBase.isSimulation():
            self.indexer_sim: IndexerIOSim | None = IndexerIOSim()
            self.indexer = IndexerSubsystem(self.indexer_sim)
        else:
            self.indexer_sim = None
            self.indexer = IndexerSubsystem(IndexerIOHardware())

    def robotPeriodic(self) -> None:
        commands2.CommandScheduler.getInstance().run()

    def disabledInit(self) -> None:
        self.indexer.stop()


if __name__ == "__main__":
    wpilib.run(MyRobot)
