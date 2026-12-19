"""Creates the subsystems and decides which controller button does what."""

from commands2 import Command
from commands2.button import CommandXboxController, Trigger
from wpilib import DriverStation

import constants as c
from commands.autos import make_auto_chooser
from commands.drive_commands import (
    AimAtTag,
    TeleopDrive,
    center_and_back,
    stay_at_blue_wall,
)
from dashboard import Dashboard
from subsystems.drivetrain import Drivetrain
from subsystems.limelight import Limelight


class RobotContainer:
    def __init__(self) -> None:
        self.drivetrain = Drivetrain()
        self.limelight = Limelight(self.drivetrain)
        self.controller = CommandXboxController(c.DriverConstants.CONTROLLER_PORT)

        self.auto_chooser = make_auto_chooser(self.drivetrain, self.limelight)
        self.dashboard = Dashboard(
            self.drivetrain,
            self.limelight,
            self.auto_chooser,
            buttons=[self.drivetrain.reset_heading_command()],
        )

        self._configure_buttons()

    def _configure_buttons(self) -> None:
        self.drivetrain.setDefaultCommand(
            TeleopDrive(self.drivetrain, self.controller, self.dashboard.speed_limit)
        )

        # A (hold): turn to face the AprilTag
        self.controller.a().whileTrue(
            AimAtTag(
                self.drivetrain,
                self.limelight,
                self.controller,
                self.dashboard.speed_limit,
            )
        )

        # X and B drive by themselves; release to stop. They need to know where the
        # robot is, so they only work after the Limelight has seen an AprilTag.
        position_known = self.limelight.position_known

        # X (hold): drive to the center of the field and back
        self.controller.x().whileTrue(
            center_and_back(self.drivetrain).onlyIf(position_known)
        )
        # B (hold): go to the middle of the blue side's boundary and stay there
        self.controller.b().whileTrue(
            stay_at_blue_wall(self.drivetrain).onlyIf(position_known)
        )
        # Right bumper (hold): lock the wheels in an X shape
        self.controller.rightBumper().whileTrue(self.drivetrain.brake_command())

        # Y or Start: the direction the robot is facing becomes "forward"
        self.controller.y().or_(self.controller.start()).onTrue(
            self.drivetrain.reset_heading_command()
        )

        # Make sure that no old drive request is left over while disabled
        Trigger(DriverStation.isDisabled).whileTrue(
            self.drivetrain.stop_command().ignoringDisable(True)
        )

    def get_autonomous_command(self) -> Command | None:
        return self.auto_chooser.getSelected()
