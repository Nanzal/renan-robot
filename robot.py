"""Team 714 robot code. Start here: this is the file that RobotPy runs."""

import wpilib
from commands2 import Command, CommandScheduler, TimedCommandRobot

from robotcontainer import RobotContainer


class Robot(TimedCommandRobot):
    """TimedCommandRobot runs the CommandScheduler for us every 20 ms."""

    def robotInit(self) -> None:
        # Save everything sent to the dashboard in a log file, for after the match
        wpilib.DataLogManager.start()
        wpilib.DriverStation.startDataLog(wpilib.DataLogManager.getLog())

        # Elastic has its own warning when there is no controller
        wpilib.DriverStation.silenceJoystickConnectionWarning(True)

        self.container = RobotContainer()
        self.auto_command: Command | None = None

    def robotPeriodic(self) -> None:
        self.container.dashboard.update()

    def autonomousInit(self) -> None:
        self.container.dashboard.show_tab("Autonomous")
        self.auto_command = self.container.get_autonomous_command()
        if self.auto_command is not None:
            CommandScheduler.getInstance().schedule(self.auto_command)

    def teleopInit(self) -> None:
        self.container.dashboard.show_tab("Teleoperated")
        if self.auto_command is not None:
            self.auto_command.cancel()

    def testInit(self) -> None:
        CommandScheduler.getInstance().cancelAll()
