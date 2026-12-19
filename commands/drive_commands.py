"""Commands that move the robot."""

import math
from typing import Callable

import wpilib
from commands2 import Command, DeferredCommand
from commands2.button import CommandXboxController
from wpimath.controller import PIDController, ProfiledPIDController
from wpimath.geometry import Pose2d
from wpimath.kinematics import ChassisSpeeds
from wpimath.trajectory import TrapezoidProfile

from constants import BLUE_WALL_MIDDLE, FIELD_CENTER, MAX_SPEED_MPS
from constants import AutoConstants as AC
from constants import DriverConstants as DC
from constants import LimelightConstants as LC
from subsystems.drivetrain import Drivetrain
from subsystems.limelight import Limelight


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def shape_sticks(x: float, y: float) -> tuple[float, float]:
    """
    Apply a deadband, then square the stick distance for finer control at low speed.

    Both directions are handled together, so diagonals feel the same as straight
    lines and the result is never longer than 1.
    """
    distance = math.hypot(x, y)
    if distance < DC.STICK_DEADBAND:
        return 0.0, 0.0
    scaled = (min(distance, 1.0) - DC.STICK_DEADBAND) / (1 - DC.STICK_DEADBAND)
    return x / distance * scaled**2, y / distance * scaled**2


class TeleopDrive(Command):
    """
    Drive with the Xbox controller. This is what the drivetrain does by default.

    Left stick moves, right stick turns, left trigger slows down, and holding the
    left bumper makes "forward" mean the front of the robot.
    """

    def __init__(
        self,
        drivetrain: Drivetrain,
        controller: CommandXboxController,
        speed_limit: Callable[[], float],
    ) -> None:
        super().__init__()
        self.drivetrain = drivetrain
        self.controller = controller
        self.speed_limit = speed_limit  # returns 0.0 to 1.0
        self.addRequirements(drivetrain)

    def rotation(self, scale: float) -> float:
        turn, _ = shape_sticks(self.controller.getRightX(), 0.0)
        return -turn * scale * DC.MAX_ROTATION_RADPS

    def execute(self) -> None:
        # Never listen to the sticks during autonomous
        if wpilib.DriverStation.isAutonomous():
            self.drivetrain.stop()
            return

        trigger = self.controller.getLeftTriggerAxis()
        slow_down = 1 - trigger * (1 - DC.SLOW_MODE_FRACTION)
        scale = self.speed_limit() * slow_down

        # On the controller, pushing up is negative Y and pushing left is negative X.
        # On the field, forward is positive X and left is positive Y.
        forward, left = shape_sticks(
            -self.controller.getLeftY(), -self.controller.getLeftX()
        )
        self.drivetrain.drive(
            forward * scale * MAX_SPEED_MPS,
            left * scale * MAX_SPEED_MPS,
            self.rotation(scale),
            field_relative=not self.controller.getHID().getLeftBumper(),
        )

    def end(self, interrupted: bool) -> None:
        self.drivetrain.stop()


class AimAtTag(TeleopDrive):
    """
    Turn to face the AprilTag while the driver keeps control of the movement.
    If no tag is visible, the driver can still turn with the right stick.
    """

    def __init__(
        self,
        drivetrain: Drivetrain,
        limelight: Limelight,
        controller: CommandXboxController,
        speed_limit: Callable[[], float],
    ) -> None:
        super().__init__(drivetrain, controller, speed_limit)
        self.limelight = limelight
        self.pid = PIDController(LC.AIM_KP, 0.0, LC.AIM_KD)
        self.pid.setTolerance(math.radians(LC.AIM_TOLERANCE_DEG))

    def initialize(self) -> None:
        self.pid.reset()

    def rotation(self, scale: float) -> float:
        if not self.limelight.has_target:
            self.pid.reset()
            return super().rotation(scale)

        # A tag on the right (positive tx) needs a clockwise (negative) turn
        turn = self.pid.calculate(math.radians(self.limelight.tx), 0.0)
        if self.pid.atSetpoint():
            return 0.0
        turn = math.copysign(max(abs(turn), LC.AIM_MIN_TURN_RADPS), turn)
        return clamp(turn, DC.MAX_ROTATION_RADPS)


class DriveToPose(Command):
    """
    Drive in a straight line to a place on the field and stop there.

    With stay=True it never finishes: it holds that place, and drives back if pushed.

    The target is given as a function so it can be worked out at the moment the
    command starts, for example "2 meters ahead of wherever I am now".
    """

    def __init__(
        self, drivetrain: Drivetrain, target: Callable[[], Pose2d], stay: bool = False
    ) -> None:
        super().__init__()
        self.stay = stay
        self.drivetrain = drivetrain
        self.get_target = target
        self.target = Pose2d()

        self.distance_pid = ProfiledPIDController(
            AC.TRANSLATION_KP, 0.0, 0.0,
            TrapezoidProfile.Constraints(AC.MAX_SPEED_MPS, AC.MAX_ACCEL_MPS2),
        )  # fmt: skip
        self.angle_pid = ProfiledPIDController(
            AC.ROTATION_KP, 0.0, 0.0,
            TrapezoidProfile.Constraints(
                AC.MAX_ROTATION_RADPS, AC.MAX_ROTATION_ACCEL_RADPS2
            ),
        )  # fmt: skip
        self.angle_pid.enableContinuousInput(-math.pi, math.pi)
        self.addRequirements(drivetrain)

    def _distance(self) -> float:
        return self.drivetrain.pose.translation().distance(self.target.translation())

    def initialize(self) -> None:
        self.target = self.get_target()
        self.distance_pid.reset(self._distance())
        self.angle_pid.reset(self.drivetrain.pose.rotation().radians())

    def execute(self) -> None:
        pose = self.drivetrain.pose
        offset = pose.translation() - self.target.translation()
        distance = offset.norm()

        # The controller shrinks "distance" to 0, so its output is negative: it
        # pushes us backwards along the line that goes from the target to us.
        speed = (
            self.distance_pid.calculate(distance, 0.0)
            + self.distance_pid.getSetpoint().velocity
        )
        speed = clamp(speed, AC.MAX_SPEED_MPS)
        if distance > AC.POSITION_TOLERANCE_M:
            vx = speed * offset.x / distance
            vy = speed * offset.y / distance
        else:
            # Close enough: rest, and start gently if we get pushed away
            vx = vy = 0.0
            self.distance_pid.reset(distance)

        omega = (
            self.angle_pid.calculate(
                pose.rotation().radians(), self.target.rotation().radians()
            )
            + self.angle_pid.getSetpoint().velocity
        )
        self.drivetrain.drive_field_speeds(
            ChassisSpeeds(vx, vy, clamp(omega, AC.MAX_ROTATION_RADPS))
        )

    def isFinished(self) -> bool:
        if self.stay:
            return False
        angle_error = self.drivetrain.pose.rotation() - self.target.rotation()
        return (
            self._distance() < AC.POSITION_TOLERANCE_M
            and abs(angle_error.radians()) < AC.ANGLE_TOLERANCE_RAD
        )

    def end(self, interrupted: bool) -> None:
        self.drivetrain.stop()


def center_and_back(drivetrain: Drivetrain) -> Command:
    """
    Drive to the center of the field, then back to where we were when this started.
    The robot keeps facing the same way the whole time.

    It goes in a straight line and does NOT avoid obstacles, such as the hubs.
    """

    def make() -> Command:
        start = drivetrain.pose
        center = Pose2d(FIELD_CENTER, start.rotation())
        return DriveToPose(drivetrain, lambda: center).andThen(
            DriveToPose(drivetrain, lambda: start)
        )

    # "Deferred" means that make() runs each time the button is pressed
    return DeferredCommand(make, drivetrain).withName("Center and Back")


def stay_at_blue_wall(drivetrain: Drivetrain) -> Command:
    """
    Drive to the middle of the blue side's boundary and stay there, facing the same way
    as when this started. Like center_and_back, it does NOT avoid obstacles.
    """
    return DriveToPose(
        drivetrain,
        lambda: Pose2d(BLUE_WALL_MIDDLE, drivetrain.pose.rotation()),
        stay=True,
    ).withName("Stay at Blue Wall")
