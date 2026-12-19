"""
All the numbers that describe the robot live in this file.

Lines marked "CHECK" were NOT on the builds team's sheet. They are reasonable
starting values, but somebody has to confirm them on the real robot.
The README explains how.
"""

import math

from wpimath.geometry import (
    Pose2d,
    Rotation3d,
    Transform3d,
    Translation2d,
    Translation3d,
)

TEAM_NUMBER = 714


# ----------------------------------------------------------------------------
# From the builds team
# ----------------------------------------------------------------------------

# Distance between the LEFT and RIGHT wheel centers, and between the FRONT and
# BACK wheel centers.
# CHECK: 11.5 inches is very small for an FRC robot. If somebody measured from
# the CENTER OF THE ROBOT to a wheel, these must be doubled (23.0 * 0.0254).
TRACK_WIDTH_M: float = 11.5 * 0.0254
WHEELBASE_M: float = 11.5 * 0.0254

FRONT_LEFT_STEER_OFFSET: float = math.radians(-30.0)
FRONT_RIGHT_STEER_OFFSET: float = math.radians(+100)
BACK_LEFT_STEER_OFFSET: float = math.radians(+80.0)
BACK_RIGHT_STEER_OFFSET: float = math.radians(+180.0)

FL_DRIVE_INVERTED: bool = False
FL_STEER_INVERTED: bool = False
FR_DRIVE_INVERTED: bool = False
FR_STEER_INVERTED: bool = False
BL_DRIVE_INVERTED: bool = False
BL_STEER_INVERTED: bool = False
BR_DRIVE_INVERTED: bool = False
BR_STEER_INVERTED: bool = False

# CANcoder direction: True means the CANcoder must be configured clockwise-
# positive so the azimuth reads CCW-positive viewed from above.  Confirm on
# the raised robot; it must agree with the steering motor direction.
FL_CANCODER_INVERTED: bool = False
FR_CANCODER_INVERTED: bool = False
BL_CANCODER_INVERTED: bool = False
BR_CANCODER_INVERTED: bool = False


class CanIDs:
    FRONT_LEFT_DRIVING = 11
    FRONT_LEFT_STEERING = 12
    FRONT_LEFT_CANCODER = 13

    FRONT_RIGHT_DRIVING = 21
    FRONT_RIGHT_STEERING = 22
    FRONT_RIGHT_CANCODER = 23

    BACK_LEFT_DRIVING = 31
    BACK_LEFT_STEERING = 32
    BACK_LEFT_CANCODER = 33

    BACK_RIGHT_DRIVING = 41
    BACK_RIGHT_STEERING = 42
    BACK_RIGHT_CANCODER = 43

    PIGEON = 50


# ----------------------------------------------------------------------------
# Swerve hardware details
# ----------------------------------------------------------------------------

# How to read the *_STEER_OFFSET numbers above:
#   True:  "the angle the CANcoder reports when the wheel points straight ahead"
#   False: "the angle to ADD to the CANcoder so that straight ahead becomes 0"
# The "Setup" tab in Elastic shows the right number for each wheel (see "Wheel
# offsets" in the README).
STEER_OFFSET_IS_CANCODER_READING = True

# "rio" for the roboRIO's own CAN bus, or the name of your CANivore.
# All swerve motors, CANcoders and the Pigeon must be on the same bus.
CAN_BUS = "rio"

# Set to True only if the steering motors and CANcoders have Phoenix Pro
# licenses. Everything works without it.
PHOENIX_PRO = False

# The MK5n comes with three motor pinions, and each one gives a different ratio:
#   R1 = 12 teeth (7.03:1),  R2 = 14 teeth (6.03:1),  R3 = 16 teeth (5.27:1)
DRIVE_PINION_TEETH = 14  # CHECK: count the teeth, or ask the builds team

DRIVE_GEAR_RATIO = (54 / DRIVE_PINION_TEETH) * (25 / 32) * (30 / 15)
STEER_GEAR_RATIO = 287 / 11
# Turning the steering also rolls the drive wheel a little; this corrects for it.
COUPLING_RATIO = 54 / DRIVE_PINION_TEETH

# Nominal 4 inch wheel. Worn wheels are smaller: measure for accurate autos.
WHEEL_RADIUS_M = 2.0 * 0.0254

KRAKEN_X60_FREE_SPEED_RPS = 5800 / 60
MAX_SPEED_MPS = (
    KRAKEN_X60_FREE_SPEED_RPS / DRIVE_GEAR_RATIO * 2 * math.pi * WHEEL_RADIUS_M
)

# Wheels start slipping on carpet at around this motor current.
SLIP_CURRENT_A = 120.0
STEER_CURRENT_LIMIT_A = 40.0


class SteerGains:
    """Volts per wheel rotation of error (position control)."""

    kP = 50.0
    kI = 0.0
    kD = 0.25
    kS = 0.1
    kV = 2.5


class DriveGains:
    """Volts per motor rotation/second (velocity control, used in autonomous)."""

    kP = 0.1
    kI = 0.0
    kD = 0.0
    kS = 0.0
    kV = 12.0 / KRAKEN_X60_FREE_SPEED_RPS


# ----------------------------------------------------------------------------
# Driving
# ----------------------------------------------------------------------------


class DriverConstants:
    CONTROLLER_PORT = 0
    STICK_DEADBAND = 0.1

    MAX_ROTATION_RADPS = 0.75 * 2 * math.pi  # 3/4 of a turn per second

    # How quickly the speed may change, so the wheels grip instead of skidding.
    # Used for speeding up, braking and changing direction. Lower = less skidding,
    # but the robot also needs more distance to stop: speed^2 / (2 * MAX_ACCEL).
    MAX_ACCEL_MPS2 = 4.0
    MAX_ROTATION_ACCEL_RADPS2 = 10.0

    # Starting position of the "Speed Limit (%)" slider in Elastic.
    # Kept low for the first drives; raise it when you trust the robot.
    DEFAULT_SPEED_LIMIT_PERCENT = 50.0

    # Holding the left trigger all the way slows the robot to this fraction.
    SLOW_MODE_FRACTION = 0.3


# The 2026 field is 16.541 m long and 8.069 m wide
FIELD_CENTER = Translation2d(16.541 / 2, 8.069 / 2)
# Middle of the blue side's boundary. This is where the CENTER of the robot goes, so if
# there is a wall there, use about half the robot's length instead of x = 0.
BLUE_WALL_MIDDLE = Translation2d(0.0, 4.0)


class AutoConstants:
    MAX_SPEED_MPS = 2.0
    MAX_ACCEL_MPS2 = 2.0
    MAX_ROTATION_RADPS = math.pi
    MAX_ROTATION_ACCEL_RADPS2 = 2 * math.pi

    TRANSLATION_KP = 3.0
    ROTATION_KP = 4.0

    POSITION_TOLERANCE_M = 0.03
    ANGLE_TOLERANCE_RAD = math.radians(2.0)


# ----------------------------------------------------------------------------
# Limelight
# ----------------------------------------------------------------------------


class LimelightConstants:
    NAME = "limelight"
    STREAM_URL = f"http://{NAME}.local:5800/stream.mjpg"

    # Turning toward a tag: radians/second per radian of error
    AIM_KP = 5.0
    AIM_KD = 0.2
    AIM_TOLERANCE_DEG = 1.5
    # Slower turns than this can't overcome friction, so the robot would stop
    # before it is lined up. Raise it if aiming stops short, lower it if it shakes.
    AIM_MIN_TURN_RADPS = 0.7

    # Ignore position estimates when they are likely to be wrong
    MAX_TAG_DISTANCE_M = 5.0
    MAX_SPIN_RADPS = math.radians(180)


# ----------------------------------------------------------------------------
# Simulation only (nothing here affects the real robot)
# ----------------------------------------------------------------------------


class SimConstants:
    # Starting spot for the blue alliance; mirrored automatically for red.
    BLUE_START = Pose2d(2.0, 4.0, 0.0)

    # Where the pretend camera sits on the robot: 25 cm forward, 50 cm up,
    # tilted 15 degrees upward. (The REAL camera position is configured in the
    # Limelight's web page, not here.)
    CAMERA_ON_ROBOT = Transform3d(
        Translation3d(0.25, 0.0, 0.50), Rotation3d(0.0, math.radians(-15), 0.0)
    )
    CAMERA_HFOV_DEG = 82.0
    CAMERA_VFOV_DEG = 56.2
    CAMERA_RANGE_M = 6.0
