"""
A pretend Limelight, for simulation only.

It works out which AprilTags the camera would see from the robot's true position,
then publishes the same NetworkTables values that a real Limelight publishes.
The rest of the robot code can't tell the difference.
"""

import math

import ntcore
from robotpy_apriltag import AprilTagField, AprilTagFieldLayout
from wpimath.geometry import Pose2d, Pose3d, Rotation2d

from constants import LimelightConstants, SimConstants

TAG_SIZE_M = 0.1651
LATENCY_MS = 20.0
# A tag can't be read when it is seen too much from the side
MAX_VIEW_ANGLE_RAD = math.radians(70)


class LimelightSim:
    def __init__(self) -> None:
        self._layout = AprilTagFieldLayout.loadField(AprilTagField.kDefaultField)
        self._heartbeat = 0.0

        table = ntcore.NetworkTableInstance.getDefault().getTable(LimelightConstants.NAME)
        self._numbers = {
            name: table.getDoubleTopic(name).publish()
            for name in ("tv", "tx", "ty", "ta", "tid", "hb")
        }
        # Without keepDuplicates, a parked robot would stop sending position updates
        self._botpose = table.getDoubleArrayTopic("botpose_orb_wpiblue").publish(
            ntcore.PubSubOptions(keepDuplicates=True)
        )

    def update(self, true_pose: Pose2d, estimated_heading: Rotation2d) -> None:
        camera = Pose3d(true_pose).transformBy(SimConstants.CAMERA_ON_ROBOT)

        seen = []  # (distance, tx, ty, id), nearest tag first
        for tag in self._layout.getTags():
            view = self._look_at(camera, tag.pose)
            if view is not None:
                seen.append((*view, tag.ID))
        seen.sort()

        self._heartbeat += 1
        self._numbers["hb"].set(self._heartbeat)
        self._numbers["tv"].set(1.0 if seen else 0.0)
        distance, tx, ty, tag_id = seen[0] if seen else (0.0, 0.0, 0.0, -1)
        self._numbers["tx"].set(tx)
        self._numbers["ty"].set(ty)
        self._numbers["tid"].set(float(tag_id))
        self._numbers["ta"].set(self._area_percent(distance) if seen else 0.0)

        average_distance = sum(s[0] for s in seen) / len(seen) if seen else 0.0
        self._botpose.set(
            [
                true_pose.x if seen else 0.0,
                true_pose.y if seen else 0.0,
                0.0,
                0.0,
                0.0,
                estimated_heading.degrees() if seen else 0.0,  # MegaTag2 echoes ours
                LATENCY_MS,
                float(len(seen)),
                0.0,
                average_distance,
                self._area_percent(average_distance) if seen else 0.0,
            ]
        )

    @staticmethod
    def _look_at(camera: Pose3d, tag: Pose3d) -> tuple[float, float, float] | None:
        """(distance, tx, ty) if the camera can see the tag, otherwise None."""
        spot = tag.relativeTo(camera).translation()
        if spot.x <= 0.1 or spot.norm() > SimConstants.CAMERA_RANGE_M:
            return None

        tx = -math.degrees(math.atan2(spot.y, spot.x))
        ty = math.degrees(math.atan2(spot.z, math.hypot(spot.x, spot.y)))
        if abs(tx) > SimConstants.CAMERA_HFOV_DEG / 2:
            return None
        if abs(ty) > SimConstants.CAMERA_VFOV_DEG / 2:
            return None

        # The tag must be facing the camera
        camera_from_tag = camera.relativeTo(tag).translation()
        if camera_from_tag.x < camera_from_tag.norm() * math.cos(MAX_VIEW_ANGLE_RAD):
            return None
        return spot.norm(), tx, ty

    @staticmethod
    def _area_percent(distance: float) -> float:
        width = 2 * distance * math.tan(math.radians(SimConstants.CAMERA_HFOV_DEG / 2))
        height = 2 * distance * math.tan(math.radians(SimConstants.CAMERA_VFOV_DEG / 2))
        return min(100.0, 100 * TAG_SIZE_M**2 / (width * height))
