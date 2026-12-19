"""
Talks to the Limelight camera over NetworkTables.

Two separate jobs:
  1. Tell commands where the AprilTag is in the picture (for aiming).
  2. Correct the robot's position on the field using the AprilTags it sees
     (the Limelight calls this "MegaTag2").

Before job 2 can work, the camera's position on the robot must be entered in the
Limelight's web page (http://limelight.local:5801).
"""

import ntcore
import wpilib
from commands2 import Subsystem
from phoenix6 import utils
from wpimath.geometry import Pose2d, Rotation2d

from constants import LimelightConstants as LC
from subsystems.drivetrain import Drivetrain

# Positions of the values inside the Limelight's "botpose" array
X, Y, YAW, LATENCY_MS, TAG_COUNT, AVG_DISTANCE = 0, 1, 5, 6, 7, 9
MIN_BOTPOSE_LENGTH = 11

# MegaTag2 gets its heading from our Pigeon, so never use it to correct heading
IGNORE_HEADING = 9_999_999.0


class Limelight(Subsystem):
    def __init__(self, drivetrain: Drivetrain) -> None:
        super().__init__()
        self._drivetrain = drivetrain

        table = ntcore.NetworkTableInstance.getDefault().getTable(LC.NAME)
        self._tv = table.getDoubleTopic("tv").subscribe(0.0)
        self._tx = table.getDoubleTopic("tx").subscribe(0.0)
        self._ty = table.getDoubleTopic("ty").subscribe(0.0)
        self._tid = table.getDoubleTopic("tid").subscribe(-1.0)
        self._heartbeat = table.getDoubleTopic("hb").subscribe(0.0)
        self._botpose = table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(
            [], ntcore.PubSubOptions(keepDuplicates=True)
        )
        self._orientation = table.getDoubleArrayTopic("robot_orientation_set").publish()

        # Limelight 4 only: use our Pigeon's heading, not the camera's own gyro
        self._imu_mode = table.getDoubleTopic("imumode_set").publish()
        self._imu_mode.set(0.0)

        self._last_heartbeat = 0.0
        self._last_heartbeat_time = float("-inf")

        self.use_for_position = True
        self.last_pose: Pose2d | None = None  # last accepted position estimate
        self.accepted_count = 0

        # Lets Elastic find the camera's video
        self._stream = (
            ntcore.NetworkTableInstance.getDefault()
            .getStringArrayTopic(f"/CameraPublisher/{LC.NAME}/streams")
            .publish()
        )
        self._stream.set([f"mjpg:{LC.STREAM_URL}"])

        self._sim = None
        if wpilib.RobotBase.isSimulation():
            from subsystems.limelight_sim import LimelightSim

            self._sim = LimelightSim()

    # ------------------------------------------------------------------
    # Aiming
    # ------------------------------------------------------------------

    @property
    def connected(self) -> bool:
        """The camera's heartbeat number changes constantly while it is running."""
        return wpilib.Timer.getFPGATimestamp() - self._last_heartbeat_time < 0.5

    def position_known(self) -> bool:
        """True once an AprilTag has told us where the robot is on the field."""
        return self.accepted_count > 0

    @property
    def has_target(self) -> bool:
        return self.connected and self._tv.get() >= 0.5

    @property
    def tx(self) -> float:
        """Degrees from the center of the picture to the tag; positive is right."""
        return self._tx.get()

    @property
    def ty(self) -> float:
        """Degrees from the center of the picture to the tag; positive is up."""
        return self._ty.get()

    @property
    def tag_id(self) -> int:
        return int(self._tid.get()) if self.has_target else -1

    # ------------------------------------------------------------------
    # Runs every 20 ms
    # ------------------------------------------------------------------

    def periodic(self) -> None:
        if self._sim is not None:
            self._sim.update(
                self._drivetrain.update_true_pose(), self._drivetrain.pose.rotation()
            )

        heartbeat = self._heartbeat.get()
        if heartbeat != self._last_heartbeat:
            self._last_heartbeat = heartbeat
            self._last_heartbeat_time = wpilib.Timer.getFPGATimestamp()

        # MegaTag2 needs to know which way the robot is facing.
        # The order is yaw, yaw rate, pitch, pitch rate, roll, roll rate.
        yaw = self._drivetrain.pose.rotation().degrees()
        self._orientation.set([yaw, 0.0, 0.0, 0.0, 0.0, 0.0])

        for update in self._botpose.readQueue():
            self._use_botpose(update.value, update.time / 1_000_000)

    def _use_botpose(self, data: list[float], received_time: float) -> None:
        if not self.use_for_position or len(data) < MIN_BOTPOSE_LENGTH:
            return

        tag_count = int(data[TAG_COUNT])
        distance = data[AVG_DISTANCE]
        if (
            tag_count < 1
            or distance > LC.MAX_TAG_DISTANCE_M
            or abs(self._drivetrain.spin_rate) > LC.MAX_SPIN_RADPS
        ):
            return

        pose = Pose2d(data[X], data[Y], Rotation2d.fromDegrees(data[YAW]))
        picture_taken = received_time - data[LATENCY_MS] / 1000

        # Trust close tags, and several tags at once, more than one far away tag
        error_m = 0.1 + 0.1 * distance**2 / tag_count
        self._drivetrain.add_vision_measurement(
            pose,
            utils.fpga_to_current_time(picture_taken),
            (error_m, error_m, IGNORE_HEADING),
        )
        self.last_pose = pose
        self.accepted_count += 1
