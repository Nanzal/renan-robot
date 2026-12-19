"""
Autonomous routines.

To add one: write a function that returns a Command, then add it to the list in
make_auto_chooser(). It will show up in Elastic by itself.
"""

from commands2 import Command, SequentialCommandGroup, WaitUntilCommand
from wpilib import SendableChooser
from wpimath.geometry import Rotation2d, Transform2d

from commands.drive_commands import DriveToPose, stay_at_blue_wall
from subsystems.drivetrain import Drivetrain
from subsystems.limelight import Limelight


def move(
    drivetrain: Drivetrain,
    forward: float,
    left: float = 0.0,
    turn_deg: float = 0.0,
    timeout: float = 5.0,
) -> Command:
    """
    Move relative to where the robot is, and which way it faces, when this starts.
    Gives up after `timeout` seconds so a blocked robot doesn't push forever.
    """
    change = Transform2d(forward, left, Rotation2d.fromDegrees(turn_deg))
    return DriveToPose(drivetrain, lambda: drivetrain.pose + change).withTimeout(timeout)


def drive_forward(drivetrain: Drivetrain) -> Command:
    return move(drivetrain, forward=2.0)


def out_and_back(drivetrain: Drivetrain) -> Command:
    """Drive out, turn around, and drive back."""
    return SequentialCommandGroup(
        move(drivetrain, forward=2.0),
        move(drivetrain, forward=0.0, turn_deg=180),
        move(drivetrain, forward=2.0),
    )


def blue_wall(drivetrain: Drivetrain, limelight: Limelight) -> Command:
    """
    The same as holding the B button: go to the middle of the blue side's boundary and
    stay there. Waits for the Limelight to see an AprilTag before it moves.
    """
    return WaitUntilCommand(limelight.position_known).andThen(
        stay_at_blue_wall(drivetrain)
    )


def make_auto_chooser(drivetrain: Drivetrain, limelight: Limelight) -> SendableChooser:
    chooser = SendableChooser()
    # The default is what runs if nobody chooses anything in Elastic
    chooser.setDefaultOption("Stay at Blue Wall", blue_wall(drivetrain, limelight))
    chooser.addOption("Do Nothing", drivetrain.stop_command())
    chooser.addOption("Drive Forward 2 m", drive_forward(drivetrain))
    chooser.addOption("Out and Back", out_and_back(drivetrain))
    return chooser
