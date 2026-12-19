"""
The swerve drivetrain: four MK5n modules and a Pigeon 2.

The hard parts (wheel math, motor control, keeping track of where the robot is)
are done by CTRE's SwerveDrivetrain class. This subsystem gives it our settings
and adds the things the rest of the robot needs.
"""

import math

import wpilib
from commands2 import Command, Subsystem
from phoenix6 import configs, hardware, signals, swerve
from phoenix6.swerve import requests
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import ChassisSpeeds, SwerveDrive4Odometry

import constants as c

MODULE_NAMES = ("Front Left", "Front Right", "Back Left", "Back Right")

VOLTAGE = swerve.SwerveModule.DriveRequestType.OPEN_LOOP_VOLTAGE
VELOCITY = swerve.SwerveModule.DriveRequestType.VELOCITY


def _magnet_offset(steer_offset_rad: float) -> float:
    """Convert a *_STEER_OFFSET constant to CTRE's units (rotations, added to reading)."""
    rotations = steer_offset_rad / (2 * math.pi)
    if c.STEER_OFFSET_IS_CANCODER_READING:
        rotations = -rotations
    return math.remainder(rotations, 1.0)


def limit_change(now: Translation2d, wanted: Translation2d, most: float) -> Translation2d:
    """Move from `now` toward `wanted`, but by no more than `most`."""
    change = wanted - now
    if change.norm() <= most:
        return wanted
    return now + change * (most / change.norm())


def _make_module(
    drive_id: int,
    steer_id: int,
    cancoder_id: int,
    steer_offset_rad: float,
    drive_inverted: bool,
    steer_inverted: bool,
    cancoder_inverted: bool,
    x_sign: int,
    y_sign: int,
) -> swerve.SwerveModuleConstants:
    steer_configs = configs.TalonFXConfiguration()
    steer_configs.current_limits.stator_current_limit = c.STEER_CURRENT_LIMIT_A
    steer_configs.current_limits.stator_current_limit_enable = True

    module = swerve.SwerveModuleConstants()
    module.drive_motor_id = drive_id
    module.steer_motor_id = steer_id
    module.encoder_id = cancoder_id
    module.encoder_offset = _magnet_offset(steer_offset_rad)
    module.drive_motor_inverted = drive_inverted
    module.steer_motor_inverted = steer_inverted
    module.encoder_inverted = cancoder_inverted

    # Robot coordinates: X is forward, Y is LEFT
    module.location_x = x_sign * c.WHEELBASE_M / 2
    module.location_y = y_sign * c.TRACK_WIDTH_M / 2

    module.drive_motor_gear_ratio = c.DRIVE_GEAR_RATIO
    module.steer_motor_gear_ratio = c.STEER_GEAR_RATIO
    module.coupling_gear_ratio = c.COUPLING_RATIO
    module.wheel_radius = c.WHEEL_RADIUS_M
    module.speed_at12_volts = c.MAX_SPEED_MPS
    module.slip_current = c.SLIP_CURRENT_A

    module.steer_motor_gains = (
        configs.Slot0Configs()
        .with_k_p(c.SteerGains.kP)
        .with_k_i(c.SteerGains.kI)
        .with_k_d(c.SteerGains.kD)
        .with_k_s(c.SteerGains.kS)
        .with_k_v(c.SteerGains.kV)
        .with_static_feedforward_sign(
            signals.StaticFeedforwardSignValue.USE_CLOSED_LOOP_SIGN
        )
    )
    module.drive_motor_gains = (
        configs.Slot0Configs()
        .with_k_p(c.DriveGains.kP)
        .with_k_i(c.DriveGains.kI)
        .with_k_d(c.DriveGains.kD)
        .with_k_s(c.DriveGains.kS)
        .with_k_v(c.DriveGains.kV)
    )

    module.feedback_source = (
        swerve.SteerFeedbackType.FUSED_CANCODER
        if c.PHOENIX_PRO
        else swerve.SteerFeedbackType.REMOTE_CANCODER
    )
    module.drive_motor_initial_configs = configs.TalonFXConfiguration()
    module.steer_motor_initial_configs = steer_configs
    module.encoder_initial_configs = configs.CANcoderConfiguration()

    # Used by the simulation only
    module.steer_inertia = 0.01
    module.drive_inertia = 0.01
    return module


class Drivetrain(Subsystem):
    SIM_PERIOD_S = 0.005

    def __init__(self) -> None:
        super().__init__()

        ids = c.CanIDs
        modules = [
            _make_module(
                ids.FRONT_LEFT_DRIVING, ids.FRONT_LEFT_STEERING, ids.FRONT_LEFT_CANCODER,
                c.FRONT_LEFT_STEER_OFFSET,
                c.FL_DRIVE_INVERTED, c.FL_STEER_INVERTED, c.FL_CANCODER_INVERTED,
                x_sign=+1, y_sign=+1,
            ),
            _make_module(
                ids.FRONT_RIGHT_DRIVING, ids.FRONT_RIGHT_STEERING, ids.FRONT_RIGHT_CANCODER,
                c.FRONT_RIGHT_STEER_OFFSET,
                c.FR_DRIVE_INVERTED, c.FR_STEER_INVERTED, c.FR_CANCODER_INVERTED,
                x_sign=+1, y_sign=-1,
            ),
            _make_module(
                ids.BACK_LEFT_DRIVING, ids.BACK_LEFT_STEERING, ids.BACK_LEFT_CANCODER,
                c.BACK_LEFT_STEER_OFFSET,
                c.BL_DRIVE_INVERTED, c.BL_STEER_INVERTED, c.BL_CANCODER_INVERTED,
                x_sign=-1, y_sign=+1,
            ),
            _make_module(
                ids.BACK_RIGHT_DRIVING, ids.BACK_RIGHT_STEERING, ids.BACK_RIGHT_CANCODER,
                c.BACK_RIGHT_STEER_OFFSET,
                c.BR_DRIVE_INVERTED, c.BR_STEER_INVERTED, c.BR_CANCODER_INVERTED,
                x_sign=-1, y_sign=-1,
            ),
        ]  # fmt: skip
        self._magnet_offsets = [m.encoder_offset for m in modules]

        self.swerve = swerve.SwerveDrivetrain(
            hardware.TalonFX,
            hardware.TalonFX,
            hardware.CANcoder,
            swerve.SwerveDrivetrainConstants()
            .with_can_bus_name(c.CAN_BUS)
            .with_pigeon2_id(c.CanIDs.PIGEON),
            modules,
        )

        # The latest position, speeds and wheel states; refreshed in periodic()
        self.state = self.swerve.get_state()

        # Reused for every loop, as CTRE recommends
        self._field_centric = requests.FieldCentric().with_drive_request_type(VOLTAGE)
        self._robot_centric = requests.RobotCentric().with_drive_request_type(VOLTAGE)
        self._field_speeds = requests.ApplyFieldSpeeds().with_drive_request_type(VELOCITY)
        self._brake = requests.SwerveDriveBrake()
        self._idle = requests.Idle()

        # What drive() asked for last time, to limit the acceleration
        self._last_velocity = Translation2d()
        self._last_ccw = 0.0
        self._last_field_relative = True
        self._last_drive_time = float("-inf")

        self._alliance: wpilib.DriverStation.Alliance | None = None

        if wpilib.RobotBase.isSimulation():
            self._start_simulation()

    # ------------------------------------------------------------------
    # Driving
    # ------------------------------------------------------------------

    def drive(
        self, forward: float, left: float, ccw: float, field_relative: bool = True
    ) -> None:
        """
        Drive from the driver's point of view.

        forward, left: meters/second. ccw: radians/second, counter-clockwise.
        With field_relative, "forward" is away from the driver no matter which way
        the robot is facing. Without it, "forward" is the front of the robot.

        The speed changes gradually (see MAX_ACCEL_MPS2) so the wheels don't skid.
        """
        dt = self._prepare_acceleration_limit(field_relative)
        velocity = limit_change(
            self._last_velocity,
            Translation2d(forward, left),
            c.DriverConstants.MAX_ACCEL_MPS2 * dt,
        )
        most = c.DriverConstants.MAX_ROTATION_ACCEL_RADPS2 * dt
        ccw = self._last_ccw + max(-most, min(most, ccw - self._last_ccw))
        self._last_velocity = velocity
        self._last_ccw = ccw

        request = self._field_centric if field_relative else self._robot_centric
        request.velocity_x = velocity.x
        request.velocity_y = velocity.y
        request.rotational_rate = ccw
        self.swerve.set_control(request)

    def _prepare_acceleration_limit(self, field_relative: bool) -> float:
        """Make the last velocity usable for this loop; returns seconds since then."""
        now = wpilib.Timer.getFPGATimestamp()
        dt = now - self._last_drive_time
        self._last_drive_time = now
        # Which way the robot is facing, as seen by the driver
        facing = self.pose.rotation() - self.swerve.get_operator_forward_direction()

        if dt > 0.1:
            # Something else was driving (or nothing was), so start from the
            # speed that the robot really has
            speeds = self.state.speeds
            velocity = Translation2d(speeds.vx, speeds.vy)
            self._last_velocity = velocity.rotateBy(facing) if field_relative else velocity
            self._last_ccw = speeds.omega
            dt = 0.02
        elif field_relative and not self._last_field_relative:
            self._last_velocity = self._last_velocity.rotateBy(facing)
        elif self._last_field_relative and not field_relative:
            self._last_velocity = self._last_velocity.rotateBy(-facing)
        self._last_field_relative = field_relative
        return dt

    def drive_field_speeds(self, speeds: ChassisSpeeds) -> None:
        """Drive in field coordinates (blue corner is 0,0). Used by autonomous."""
        self._field_speeds.speeds = speeds
        self.swerve.set_control(self._field_speeds)

    def stop(self) -> None:
        self.swerve.set_control(self._idle)

    # ------------------------------------------------------------------
    # Position on the field
    # ------------------------------------------------------------------

    @property
    def pose(self) -> Pose2d:
        return self.state.pose

    @property
    def spin_rate(self) -> float:
        """Radians/second, counter-clockwise positive."""
        return self.state.speeds.omega

    def reset_pose(self, pose: Pose2d) -> None:
        self.swerve.reset_pose(pose)
        if wpilib.RobotBase.isSimulation():
            self._reset_true_pose(pose)
        self.state = self.swerve.get_state()

    def reset_heading(self) -> None:
        """Make the direction the robot is facing now the driver's "forward"."""
        self.swerve.seed_field_centric()
        # "Forward" just changed, so the last requested velocity is out of date
        self._last_drive_time = float("-inf")

    def add_vision_measurement(
        self, pose: Pose2d, timestamp: float, std_devs: tuple[float, float, float]
    ) -> None:
        """timestamp must come from phoenix6.utils.fpga_to_current_time()."""
        self.swerve.add_vision_measurement(pose, timestamp, std_devs)

    # ------------------------------------------------------------------
    # Simple commands
    # ------------------------------------------------------------------

    def stop_command(self) -> Command:
        return self.run(self.stop).withName("Stop")

    def brake_command(self) -> Command:
        """Point the wheels in an X so the robot is hard to push."""
        return self.run(lambda: self.swerve.set_control(self._brake)).withName("X Brake")

    def reset_heading_command(self) -> Command:
        return (
            self.runOnce(self.reset_heading)
            .ignoringDisable(True)
            .withName("Reset Heading")
        )

    # ------------------------------------------------------------------
    # Information for the dashboard
    # ------------------------------------------------------------------

    def wheel_angles_deg(self) -> list[float]:
        return [s.angle.degrees() for s in self.state.module_states]

    def suggested_steer_offsets_deg(self) -> list[float]:
        """
        What to write in the *_STEER_OFFSET constants, assuming that every wheel is
        pointing straight ahead right now.
        """
        result = []
        for module, offset in zip(self.swerve.modules, self._magnet_offsets):
            reading = module.encoder.get_absolute_position().value - offset
            if not c.STEER_OFFSET_IS_CANCODER_READING:
                reading = -reading
            result.append(math.remainder(reading, 1.0) * 360)
        return result

    def devices(self) -> list[tuple[str, hardware.ParentDevice]]:
        """Every CAN device, with a name that tells you which one to look at."""
        found = [(f"Pigeon 2 (ID {c.CanIDs.PIGEON})", self.swerve.pigeon2)]
        for name, module in zip(MODULE_NAMES, self.swerve.modules):
            for part, device in (
                ("drive motor", module.drive_motor),
                ("steer motor", module.steer_motor),
                ("CANcoder", module.encoder),
            ):
                found.append((f"{name} {part} (ID {device.device_id})", device))
        return found

    # ------------------------------------------------------------------
    # Runs every 20 ms
    # ------------------------------------------------------------------

    def periodic(self) -> None:
        self.state = self.swerve.get_state()
        self._check_alliance()

    def _check_alliance(self) -> None:
        """
        "Forward" for a red driver is the opposite direction from a blue driver.

        When we learn our alliance while disabled, we also assume the robot was
        placed facing away from our driver station. If it wasn't, the driver points
        the robot away from themselves and presses Y.
        """
        alliance = wpilib.DriverStation.getAlliance()
        if alliance is None or alliance == self._alliance:
            return
        self._alliance = alliance

        is_red = alliance == wpilib.DriverStation.Alliance.kRed
        self.swerve.set_operator_perspective_forward(
            Rotation2d.fromDegrees(180 if is_red else 0)
        )
        if wpilib.RobotBase.isSimulation():
            self.reset_pose(self._sim_start_pose(is_red))
        elif wpilib.DriverStation.isDisabled():
            self.reset_heading()

    # ------------------------------------------------------------------
    # Simulation
    # ------------------------------------------------------------------

    def _start_simulation(self) -> None:
        # The estimated pose can be nudged by vision, so the simulation keeps its
        # own record of where the robot "really" is.
        self._true_odometry = SwerveDrive4Odometry(
            self.swerve.kinematics,
            self.state.raw_heading,
            tuple(self.state.module_positions),
            c.SimConstants.BLUE_START,
        )
        self.reset_pose(c.SimConstants.BLUE_START)

        # Motor control needs a faster update than the normal 20 ms loop
        self._last_sim_time = wpilib.Timer.getFPGATimestamp()
        self._sim_notifier = wpilib.Notifier(self._update_motors_sim)
        self._sim_notifier.setName("Swerve simulation")
        self._sim_notifier.startPeriodic(self.SIM_PERIOD_S)

    def _update_motors_sim(self) -> None:
        now = wpilib.Timer.getFPGATimestamp()
        elapsed = now - self._last_sim_time
        self._last_sim_time = now
        self.swerve.update_sim_state(elapsed, wpilib.RobotController.getBatteryVoltage())

    def _reset_true_pose(self, pose: Pose2d) -> None:
        state = self.swerve.get_state()
        self._true_odometry.resetPosition(
            state.raw_heading, tuple(state.module_positions), pose
        )

    def update_true_pose(self) -> Pose2d:
        """Simulation only: where the robot really is, without any sensor errors."""
        return self._true_odometry.update(
            self.state.raw_heading, tuple(self.state.module_positions)
        )

    @staticmethod
    def _sim_start_pose(is_red: bool) -> Pose2d:
        from robotpy_apriltag import AprilTagField, AprilTagFieldLayout

        blue = c.SimConstants.BLUE_START
        if not is_red:
            return blue
        field = AprilTagFieldLayout.loadField(AprilTagField.kDefaultField)
        return Pose2d(
            field.getFieldLength() - blue.x,
            field.getFieldWidth() - blue.y,
            blue.rotation() + Rotation2d.fromDegrees(180),
        )
