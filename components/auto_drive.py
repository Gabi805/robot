from components.limelight import Vision
from components.swerve import Swerve
from wpimath.controller import PIDController
from consts import Constants
from math import pi
from wpimath.geometry import Translation2d, Rotation2d, Transform2d
from components.limelight_helpers import LimelightHelpers
from wpimath.kinematics import ChassisSpeeds


class AutoAlign:
    swerve: Swerve
    vision: Vision
    limelight_helpers: LimelightHelpers

    def __init__(self):
        self.theta_controller = PIDController(Constants.AutoConstants.kPThetaController,
                                              0,
                                              0)
        self.theta_controller.enableContinuousInput(-pi, pi)
        self.theta_controller.setTolerance(0.04)
        # self.theta_controller.setTolerance(Rotation2d.fromDegrees(5).radians())

        self.controllerX = PIDController(3, 0.0, 0)
        self.controllerX.setTolerance(0.035)
        self.controllerY = PIDController(3, 0.0, 0)
        self.controllerY.setTolerance(0.035)

        self.x, self.y = 0, 0
        self.y_output = 0
        self.x_output = 0
        self.theta_output = 0
        self.theta = 0
        self.x_offset = -0.5
        self.offset = 0
        self.new_pose = 0
        self.is_driving = False

    def reset(self):
        self.theta_controller.reset()
        self.controllerX.reset()
        self.controllerY.reset()


    def start_drive_to(self, driver_x, right: bool = True):
        self.y_output = 0
        self.x_output = 0
        self.theta_output = 0
        try:
            if self.vision.get_tag_id() and self.vision.get_target_area() > 2:
                self.x = self.vision.nearest_tag().X()
                self.y = self.vision.nearest_tag().Y()
                self.theta = self.vision.nearest_tag().rotation().degrees()

                if right:
                    self.offset = Transform2d(Translation2d(0.44, 0.3), Rotation2d(0))
                else:
                    self.offset = Transform2d(Translation2d(0.44, -0.05), Rotation2d(0))

                self.new_pose = self.vision.nearest_tag().transformBy(self.offset)

                if not self.controllerY.atSetpoint():
                    self.y_output = self.controllerY.calculate(self.swerve.get_pose().Y(),
                                                               self.new_pose.Y())

                if not self.controllerX.atSetpoint():
                    self.x_output = self.controllerX.calculate(self.swerve.get_pose().X(),
                                                               self.new_pose.X())

                if not self.theta_controller.atSetpoint():
                    self.theta_output = self.theta_controller.calculate(
                        self.swerve.get_pose().rotation().radians(),
                        Rotation2d.fromDegrees(self.theta - 180).radians()
                       )


                relative_speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                    self.x_output, self.y_output, self.theta_output, self.swerve.get_pose().rotation()
                )
                if not self.is_driving:
                    self.swerve.drive(Translation2d(relative_speeds.vx, relative_speeds.vy), relative_speeds.omega, False)

        except Exception as e:
            print(e)

    def execute(self):
        pass
