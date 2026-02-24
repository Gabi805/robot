from components.limelight import Vision
from components.swerve import Swerve
from wpimath.controller import PIDController
from consts.consts import Constants
from math import pi, degrees, cos
from consts.field_consts import FieldConsts
from utils.math_util import get_distance, get_angle_radius, at_tolerance
from wpimath.geometry import Translation2d, Pose2d


class AutoAlign:
    swerve: Swerve
    vision: Vision


    def __init__(self):
        self.theta_controller: PIDController = PIDController(Constants.AutoAlign.kp_theata, Constants.AutoAlign.ki_theata, Constants.AutoAlign.kd_theata)
        self.theta_controller.enableContinuousInput(-pi, pi)
        self.theta_controller.setTolerance(Constants.AutoAlign.tolerance_theata)

        self.x_controller: PIDController = PIDController(Constants.AutoAlign.kp_x, Constants.AutoAlign.ki_x, Constants.AutoAlign.kd_x)
        self.x_controller.setTolerance(Constants.AutoAlign.tolerance_x)
        self.controller_y: PIDController = PIDController(Constants.AutoAlign.kp_y, Constants.AutoAlign.ki_y, Constants.AutoAlign.kd_y)
        self.controller_y.setTolerance(Constants.AutoAlign.tolerance_y)

        self.is_driving: bool = False
        self.locked_x: float = 0
        self.locked_y: float = 0
        self.goal_x: float = 0
        self.angle = 0

    def reset_theta_controller(self):
        """
        resets the theta controller
        """
        self.theta_controller.reset()

    def reset_x_controller(self):
        """
        resets the x controller
        """
        self.x_controller.reset()

    def reset_all_controllers(self):
        """
        resets all the controllers
        """
        self.theta_controller.reset()
        self.x_controller.reset()

    def start_drive_to(self, driver_controller_x: float, driver_controller_y: float):
        """
        drives around with constant radius that is set with locked x and locked y,
        enables driver to move with driver_x
        :param driver_controller_x: driver_x controller movement
        :param driver_controller_y: driver_y controller movement
        :return: None
        """
        x_output: float = 0.0
        y_output: float = driver_controller_y
        theta_output: float = 0.0
        pose: Pose2d = self.swerve.get_pose()
        current_x: float = pose.X()
        current_y: float = pose.Y()
        current_theta: float = pose.rotation().radians()

        x_radius: float = FieldConsts.Hub.hub_middle_x - current_x
        y_radius: float = FieldConsts.Hub.hub_middle_y - current_y

        rad: float = get_distance(FieldConsts.Hub.hub_middle_x, FieldConsts.Hub.hub_middle_y, self.locked_x, self.locked_y)

        self.angle: float = get_angle_radius(x_radius, y_radius)

        self.goal_x: float = (-rad) * (cos(self.angle)) + FieldConsts.Hub.hub_middle_x

        self.x_controller.setSetpoint(self.goal_x)
        self.theta_controller.setSetpoint(self.angle)

        if not at_tolerance(self.goal_x, current_x, Constants.AutoAlign.tolerance_x):
            x_output = self.x_controller.calculate(current_x, self.goal_x)
        else:
            self.x_controller.reset()

        if not at_tolerance(self.angle, current_theta, Constants.AutoAlign.tolerance_theata):
            theta_output = self.theta_controller.calculate(current_theta, self.angle)
        else:
            self.theta_controller.reset()

        translation_speed: Translation2d = Translation2d(x_output, y_output)
        if not self.is_driving:
            self.swerve.drive(translation_speed, theta_output, True)

    def execute(self):
        pass
