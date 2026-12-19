"""
Everything we show in the Elastic dashboard.

The layout (which widget goes where) is in deploy/elastic-layout.json. If you rename
something here, rename it there too. "python -m robotpy test" checks that they match.
"""

from pathlib import Path

import ntcore
import wpilib
from commands2 import Command, CommandScheduler
from wpilib import Alert, DriverStation, SmartDashboard
from wpinet import WebServer

import constants as c
from subsystems.drivetrain import MODULE_NAMES, Drivetrain
from subsystems.limelight import Limelight

DEPLOY_FOLDER = Path(__file__).parent / "deploy"


class Dashboard:
    def __init__(
        self,
        drivetrain: Drivetrain,
        limelight: Limelight,
        auto_chooser: wpilib.SendableChooser,
        buttons: list[Command],
    ) -> None:
        self.drivetrain = drivetrain
        self.limelight = limelight

        # Lets Elastic download our layout: File > Load Layout From Robot
        WebServer.getInstance().start(5800, str(DEPLOY_FOLDER))

        self.field = wpilib.Field2d()
        SmartDashboard.putData("Field", self.field)
        SmartDashboard.putData("Auto", auto_chooser)
        SmartDashboard.putData("Scheduler", CommandScheduler.getInstance())
        for command in buttons:
            SmartDashboard.putData(command.getName(), command)

        # Things the drive team can change
        SmartDashboard.putNumber("Speed Limit", c.DriverConstants.DEFAULT_SPEED_LIMIT_PERCENT)
        SmartDashboard.putBoolean("Use Vision", True)

        # Swerve and Gyro widgets are recognized by their ".type"
        SmartDashboard.putString("Swerve/.type", "SwerveDrive")
        SmartDashboard.putString("Gyro/.type", "Gyro")

        # Warnings that name the exact part with the problem
        self._devices = [
            (device, Alert(f"{name} is not responding", Alert.AlertType.kError))
            for name, device in drivetrain.devices()
        ]
        self._next_device = 0
        self._no_position = Alert(
            "No AprilTag seen yet: X, B and the blue wall auto won't drive", Alert.AlertType.kInfo
        )
        self._no_limelight = Alert("Limelight is not responding", Alert.AlertType.kWarning)
        self._no_controller = Alert(
            f"No Xbox controller on port {c.DriverConstants.CONTROLLER_PORT}",
            Alert.AlertType.kWarning,
        )
        self._low_battery = Alert("Battery is low: change it", Alert.AlertType.kWarning)
        self._loop_count = 0

        self._selected_tab = (
            ntcore.NetworkTableInstance.getDefault()
            .getStringTopic("/Elastic/SelectedTab")
            .publish(ntcore.PubSubOptions(keepDuplicates=True))
        )

    def speed_limit(self) -> float:
        """The "Speed Limit" slider, as a number from 0.0 to 1.0."""
        percent = SmartDashboard.getNumber(
            "Speed Limit", c.DriverConstants.DEFAULT_SPEED_LIMIT_PERCENT
        )
        return max(0.0, min(1.0, percent / 100))

    def show_tab(self, name: str) -> None:
        """Switch tabs during real matches only, so it never interrupts you in the shop."""
        if DriverStation.isFMSAttached():
            self._selected_tab.set(name)

    def update(self) -> None:
        """Called every 20 ms."""
        self.limelight.use_for_position = SmartDashboard.getBoolean("Use Vision", True)
        self._update_drivetrain()
        self._update_limelight()

        # These don't need to be fast, so save the roboRIO some work
        self._loop_count += 1
        self._check_next_device()
        if self._loop_count % 10 == 0:
            self._update_slow_things()

    def _update_drivetrain(self) -> None:
        pose = self.drivetrain.pose
        state = self.drivetrain.state
        heading = pose.rotation().degrees()

        self.field.setRobotPose(pose)
        SmartDashboard.putNumber("Gyro/Value", heading)
        SmartDashboard.putNumber("Swerve/Robot Angle", heading)
        for name, module in zip(MODULE_NAMES, state.module_states):
            SmartDashboard.putNumber(f"Swerve/{name} Angle", module.angle.degrees())
            SmartDashboard.putNumber(f"Swerve/{name} Velocity", module.speed)

        speeds = state.speeds
        SmartDashboard.putNumber("Robot Speed", (speeds.vx**2 + speeds.vy**2) ** 0.5)

    def _update_limelight(self) -> None:
        camera = self.limelight
        SmartDashboard.putBoolean("Limelight/Sees Tag", camera.has_target)
        SmartDashboard.putNumber("Limelight/Tag ID", camera.tag_id)
        SmartDashboard.putNumber("Limelight/tx", camera.tx)
        SmartDashboard.putNumber("Limelight/ty", camera.ty)
        SmartDashboard.putNumber("Limelight/Position Updates", camera.accepted_count)

        robot_seen_by_camera = self.field.getObject("Vision")
        if camera.last_pose is not None and camera.has_target:
            robot_seen_by_camera.setPose(camera.last_pose)
        else:
            robot_seen_by_camera.setPoses([])

    def _check_next_device(self) -> None:
        """Check one CAN device per loop; each gets checked about 4 times a second."""
        device, alert = self._devices[self._next_device]
        alert.set(not device.is_connected)
        self._next_device = (self._next_device + 1) % len(self._devices)

    def _update_slow_things(self) -> None:
        battery = wpilib.RobotController.getBatteryVoltage()
        SmartDashboard.putNumber("Battery", battery)
        SmartDashboard.putNumber("Match Time", max(0.0, DriverStation.getMatchTime()))

        self._no_position.set(not self.limelight.position_known())
        self._no_limelight.set(not self.limelight.connected)
        self._low_battery.set(battery < 12.0 and DriverStation.isDisabled())
        self._no_controller.set(
            not DriverStation.isJoystickConnected(c.DriverConstants.CONTROLLER_PORT)
        )

        angles = self.drivetrain.wheel_angles_deg()
        offsets = self.drivetrain.suggested_steer_offsets_deg()
        for name, angle, offset in zip(MODULE_NAMES, angles, offsets):
            SmartDashboard.putNumber(f"Setup/{name} Angle", round(angle, 1))
            SmartDashboard.putNumber(f"Setup/{name} Offset", round(offset, 1))
