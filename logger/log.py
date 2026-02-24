from wpilib import SmartDashboard
from autonomous.auto_align import AutoAlign
from components.swerve import Swerve
from wpilib import DataLogManager
from wpilib import DriverStation
from wpimath.geometry import Pose2d, Translation2d, Rotation2d
from wpimath.kinematics import SwerveModuleState
from ntcore import NetworkTableInstance
from components.limelight import Vision
from components.shooter import Shooter

class Log:
    swerve: Swerve
    vision: Vision
    shooter: Shooter
    auto_align: AutoAlign

    def __init__(self):
        self.ll_left = (
            NetworkTableInstance.getDefault()
            .getStructTopic("ll_left", Pose2d)
            .publish()
        )
        self.swerve_module_publisher = (
            NetworkTableInstance.getDefault()
            .getStructArrayTopic("MyState", SwerveModuleState)
            .publish()
        )
        self.ll_right = (
            NetworkTableInstance.getDefault()
            .getStructTopic("ll_right", Pose2d)
            .publish()
        )
        self.odometry = (
            NetworkTableInstance.getDefault().getStructTopic("odometry", Pose2d).publish()
        )
        self.auto_allgn = NetworkTableInstance.getDefault().getStructTopic("auto_align", Pose2d).publish()

    def swerve_logs(self):
        ll_left_pose = self.vision.get_pose_ll_left()
        ll_right_pose = self.vision.get_pose_ll_right()
        if ll_left_pose is not None:
            self.ll_left.set(ll_left_pose[0])
        else:
            self.ll_left.set(Pose2d(Translation2d(0.0, 0.0), Rotation2d(0.0)))
        if ll_right_pose is not None:
            self.ll_right.set(ll_right_pose[0])
        else:
            self.ll_right.set(Pose2d(Translation2d(0.0, 0.0), Rotation2d(0.0)))
        self.swerve_module_publisher.set(self.swerve.get_states())
        self.odometry.set(self.swerve.get_pose())

        self.auto_allgn.set(Pose2d(self.auto_align.goal_x, self.swerve.get_pose().Y(), Rotation2d(self.auto_align.angle)))

    def start_bot_log(self):
        if DriverStation.isEnabled():
            DataLogManager.start(DataLogManager.getLog())

    def dashboard_logs(self):
        SmartDashboard.putNumber("Shooter motor Voltage", self.shooter.master_motor.get_supply_voltage().value)
        SmartDashboard.putNumber("Slave motor Voltage", self.shooter.slave_motor.get_supply_voltage().value)
        SmartDashboard.putNumber("Shooter slave motor Amper", self.shooter.slave_motor.get_supply_current().value)
        SmartDashboard.putNumber("Shooter master motor Amper", self.shooter.master_motor.get_supply_current().value)
        SmartDashboard.putNumber("Shooter slave motor encoder", self.shooter.slave_motor.get())
        SmartDashboard.putNumber("Shooter master motor encoder", self.shooter.master_motor.get())

    def end_bot_log(self):
        if DriverStation.isEnabled():
            DataLogManager.stop()

    def execute(self):
        self.swerve_logs()

