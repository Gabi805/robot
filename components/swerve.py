from phoenix6.hardware import Pigeon2
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import ChassisSpeeds, SwerveDrive4Kinematics, SwerveModuleState
from wpilib import SmartDashboard
from wpilib import Field2d
from consts import Constants
from wpimath.controller import PIDController
from wpilib import Timer
from wpimath.estimator import SwerveDrive4PoseEstimator
from phoenix6 import configs
import ntcore
from components.swerve_module import SwerveModule

class Swerve:
    module0: SwerveModule
    module1: SwerveModule
    module2: SwerveModule
    module3: SwerveModule

    def __init__(self):
        self.gyro = Pigeon2(Constants.Swerve.pigeonID)
        self.theta_controller = PIDController(
            Constants.Swerve.thetaKP, Constants.Swerve.thetaKI, Constants.Swerve.thetaKD
        )
        Pigoen2_configure = configs.Pigeon2Configuration()  ##
        self.gyro.configurator.apply(Pigoen2_configure)
        self.zero_gyro()

        self.prevGyro = self.get_yaw()
        self.field = Field2d()
        SmartDashboard.putData("Field", self.field)
        self.timer = Timer()
        self.timer.start()
        self.lastTime = self.timer.get()
        self.first = True
        self.robot_speeds = 0
        self.limelight = ntcore.NetworkTableInstance.getDefault().getTable("limelight")

    def setup(self):
        self.__swerve_mods = [self.module0, self.module1, self.module2, self.module3]
        self.kinematics = Constants.Swerve.oldSwerveKinematics

        self.odometry = SwerveDrive4PoseEstimator(
            self.kinematics,
            self.get_yaw(),
            (
                self.module0.get_position(),
                self.module1.get_position(),
                self.module2.get_position(),
                self.module3.get_position(),
            ),
            Pose2d(),
        )

    def drive(
        self, translation: Translation2d, rotation: float, field_relative: bool = False
    ):
        if field_relative:
            chassis = ChassisSpeeds.fromFieldRelativeSpeeds(
                translation.X(), translation.Y(), rotation, self.get_yaw()
            )
        else:
            chassis = ChassisSpeeds(translation.X(), translation.Y(), rotation)

        swerveModuleStates = Constants.Swerve.oldSwerveKinematics.toSwerveModuleStates(
            chassis, Translation2d()
        )
        SwerveDrive4Kinematics.desaturateWheelSpeeds(
            swerveModuleStates, Constants.Swerve.maxSpeed
        )

        self.module0.set_desired_state(swerveModuleStates[0], False)
        self.module1.set_desired_state(swerveModuleStates[1], False)
        self.module2.set_desired_state(swerveModuleStates[2], False)
        self.module3.set_desired_state(swerveModuleStates[3], False)

    def get_pose(self):
        return self.odometry.getEstimatedPosition()

    def get_robot_relative_speeds(self):
        return self.robot_speeds

    def reset_odometry(self, pose: Pose2d):
        self.first_rotation = pose.rotation()
        self.first_ll = pose
        self.module_positions = (
            self.module0.get_position(),
            self.module1.get_position(),
            self.module2.get_position(),
            self.module3.get_position(),
        )
        self.odometry.resetPosition(
            self.get_yaw(), self.module_positions, self.first_ll
        )

    def get_states(self):
        return [
            self.module0.get_state(),
            self.module1.get_state(),
            self.module2.get_state(),
            self.module3.get_state(),
        ]




    def set_x(self):
        self.module0.set_desired_state(
            SwerveModuleState(0, Rotation2d.fromDegrees(45)), False, True
        )
        self.module1.set_desired_state(
            SwerveModuleState(0, Rotation2d.fromDegrees(315)), False, True
        )
        self.module2.set_desired_state(
            SwerveModuleState(0, Rotation2d.fromDegrees(315)), False, True
        )
        self.module3.set_desired_state(
            SwerveModuleState(0, Rotation2d.fromDegrees(45)), False, True
        )

    def zero_gyro(self):
        self.gyro.set_yaw(0)

    def abs_modules(self):
        for mod in self.__swerve_mods:
            mod.reset_to_absolute()

    def get_yaw(self) -> Rotation2d:
        if Constants.Swerve.invertGyro:
            return Rotation2d.fromDegrees(360 - self.gyro.get_yaw().value)
        else:
            return Rotation2d.fromDegrees(self.gyro.get_yaw().value)

    def execute(self):
        self.rotation = self.get_yaw()
        self.module_positions = (
            self.module0.get_position(),
            self.module1.get_position(),
            self.module2.get_position(),
            self.module3.get_position(),
        )
        # DataLogManager.log("MyStates", self.get_states())
        self.odometry.update(self.rotation, self.module_positions)
        self.field.setRobotPose(self.odometry.getEstimatedPosition())
        SmartDashboard.putData("Field", self.field)
        # self.publisher = self.get_pose()
