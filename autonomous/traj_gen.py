import wpimath.geometry
from pathplannerlib.config import RobotConfig, ModuleConfig, DCMotor
from consts.consts import Constants
from consts.field_consts import FieldConsts
from wpimath.trajectory import TrajectoryConfig, TrajectoryGenerator
from wpimath.trajectory.constraint import SwerveDrive4KinematicsConstraint
from pathplannerlib.path import PathPlannerPath, GoalEndState, PathPlannerTrajectory, PathConstraints
from wpimath.kinematics import ChassisSpeeds
from pathplannerlib.path import Pose2d, Rotation2d

from components.swerve import Swerve

# Trajectory generation using TrajectoryGenerator, with constraints taken from consts.py

class TrajGen:
    swerve: Swerve


    def __init__(self):
        pass

    red_alliance = None

    def gen_trajectory(self, waypoints: list, reverse: bool = False, start_velocity: float = 0.0, end_velocity: float = 0.0):
        kinematic_constraint = SwerveDrive4KinematicsConstraint(
            Constants.Swerve.oldSwerveKinematics,
            Constants.Swerve.maxSpeed
        )
        # create trajectory config object
        config = TrajectoryConfig(
            Constants.AutoConstants.kMaxSpeedMetersPerSecond,
            Constants.AutoConstants.kMaxAccelerationMetersPerSecondSquared
        )
        # set constraints for config
        config.setKinematics(Constants.Swerve.oldSwerveKinematics)
        config.setStartVelocity(start_velocity)
        config.setEndVelocity(end_velocity)
        config.setReversed(reverse)

        # generate the trajectory
        try:
            return TrajectoryGenerator.generateTrajectory(waypoints, config)
        except Exception as e:
            print(e)

    def flip_pose(self, pos: Pose2d):
        return Pose2d(field_consts.field_length - pos.x, pos.y, Rotation2d.fromDegrees(180 - pos.rotation().degrees()))

    def gen_pathplanner_trajectory(self, waypoints: list, end_rotation: float, start_rotation: float,
                                   holonomic_rotations=None, spin_fast: bool = False, use_ll: bool = False,
                                   slow: bool = False):
        global red_alliance
        if holonomic_rotations is None:
            holonomic_rotations = []

        if slow:
            pathConstrains = PathConstraints(
                3,
                3,
                Constants.AutoConstants.kMaxAngularSpeedRadiansPerSecond,
                Constants.AutoConstants.kMaxAngularSpeedRadiansPerSecondSquared
            )
        else:
            pathConstrains = PathConstraints(
                Constants.AutoConstants.kMaxSpeedMetersPerSecond,
                6.9,
                Constants.AutoConstants.kMaxAngularSpeedRadiansPerSecond,
                1943
            )
        #
        self.path = PathPlannerPath(
            waypoints,
            pathConstrains,
            None,
            GoalEndState(0.1, Rotation2d.fromDegrees(end_rotation))
        )

        try:
            trajectory = PathPlannerTrajectory(self.path, ChassisSpeeds(0, 0), wpimath.geometry.Rotation2d.fromDegrees(start_rotation), RobotConfig(17, 1.442, ModuleConfig(0.0502, 8, 0.700, DCMotor.NEO().withReduction(6.75), 40, 1), [Constants.Swerve.mod0, Constants.Swerve.mod1, Constants.Swerve.mod2, Constants.Swerve.mod3]))
            return trajectory
        except Exception as e:
            raise

    def execute(self):
        pass
