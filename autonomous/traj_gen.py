import wpimath.geometry
from pathplannerlib.config import RobotConfig, ModuleConfig, DCMotor
import field_consts
from consts import Constants
from wpimath.trajectory import TrajectoryConfig, TrajectoryGenerator
from wpimath.trajectory.constraint import SwerveDrive4KinematicsConstraint
from pathplannerlib.path import (
    PathPlannerPath,
    GoalEndState,
    PathPlannerTrajectory,
    PathConstraints,
    IdealStartingState,
)
from wpimath.kinematics import ChassisSpeeds
from wpilib import DriverStation
from pathplannerlib.path import Pose2d, Rotation2d

from components.swerve import Swerve

# Trajectory generation using TrajectoryGenerator, with constraints taken from consts.py


class Traj_gen:
    swerve: Swerve

    def __init__(self):
        pass

    red_alliance = None

    def gen_trajectory(
        self,
        waypoints: list,
        reverse: bool = False,
        start_velocity: float = 0.0,
        end_velocity: float = 0.0,
    ):
        kinematic_constraint = SwerveDrive4KinematicsConstraint(
            Constants.Swerve.oldSwerveKinematics, Constants.Swerve.maxSpeed
        )
        # create trajectory config object
        config = TrajectoryConfig(
            Constants.AutoConstants.kMaxSpeedMetersPerSecond,
            Constants.AutoConstants.kMaxAccelerationMetersPerSecondSquared,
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
        return Pose2d(
            field_consts.field_length - pos.x,
            pos.y,
            Rotation2d.fromDegrees(180 - pos.rotation().degrees()),
        )

    def gen_pathplanner_trajectory(
        self,
        waypoints: list,
        end_rotation: float,
        start_rotation: float,
        holonomic_rotations=None,
        spin_fast: bool = False,
        use_ll: bool = False,
        slow: bool = False,
    ):
        global red_alliance
        if holonomic_rotations is None:
            holonomic_rotations = []

        if slow:
            pathConstrains = PathConstraints(
                3,
                3,
                Constants.AutoConstants.kMaxAngularSpeedRadiansPerSecond,
                Constants.AutoConstants.kMaxAngularSpeedRadiansPerSecondSquared,
            )
        else:
            pathConstrains = PathConstraints(
                Constants.AutoConstants.kMaxSpeedMetersPerSecond,
                Constants.AutoConstants.kMaxAccelerationMetersPerSecondSquared,
                Constants.AutoConstants.kMaxAngularSpeedRadiansPerSecond,
                Constants.AutoConstants.kMaxAngularSpeedRadiansPerSecondSquared,
            )

        # new_waypoints = []
        # if self.red_alliance is None:
        #    self.red_alliance = DriverStation.getAlliance() == DriverStation.Alliance.kRed
        #
        # if self.red_alliance:
        #     start_rotation = 180 - start_rotation
        #     end_rotation = 180 - end_rotation
        #     for point in waypoints:
        #         new_point = self.flip_pose(point)
        #         new_new_point = Pose2d(new_point.x, new_point.y, new_point.rotation())
        #         new_waypoints.append(new_new_point)
        #     new_new_waypoints = PathPlannerPath.waypointsFromPoses(new_waypoints)
        # else:
        #     new_new_waypoints = PathPlannerPath.waypointsFromPoses(waypoints)
        #
        # self.path = PathPlannerPath(new_new_waypoints, pathConstrains, IdealStartingState(0, wpimath.geometry.Rotation2d.fromDegrees(start_rotation)),
        #                        GoalEndState(0, wpimath.geometry.Rotation2d.fromDegrees(end_rotation)),
        #                        holonomic_rotations)
        #
        self.path = PathPlannerPath(
            waypoints,
            pathConstrains,
            None,
            GoalEndState(0.0, Rotation2d.fromDegrees(end_rotation)),
        )

        try:
            trajectory = PathPlannerTrajectory(
                self.path,
                ChassisSpeeds(0, 0),
                wpimath.geometry.Rotation2d.fromDegrees(start_rotation),
                RobotConfig(
                    52,
                    4.24,
                    ModuleConfig(0.1016, 1, 1, DCMotor.NEO(), 40, 1),
                    [
                        Constants.Swerve.mod0,
                        Constants.Swerve.mod1,
                        Constants.Swerve.mod2,
                        Constants.Swerve.mod3,
                    ],
                    None,
                ),
            )
            return trajectory
        except Exception as e:
            raise

        # if DriverStation.getAlliance() == DriverStation.getAlliance().kRed:
        #     start_rotation = 180 - start_rotation
        #     path = PathPlannerPath(waypoints, pathConstrains,
        #                         GoalEndState(0, wpimath.geometry.Rotation2d.fromDegrees(end_rotation), spin_fast),
        #                         holonomic_rotations)
        #     path1 = path.flipPath()
        #     middWayPoints = PathPlannerPath.bezierFromPoses
        #     middWayPoints = path.flipPath()
        # else:
        #     path1 = PathPlannerPath(waypoints, pathConstrains,
        #                             GoalEndState(0, wpimath.geometry.Rotation2d.fromDegrees(end_rotation), spin_fast),
        #                             holonomic_rotations)
        #
        #  try:
        #      return PathPlannerTrajectory(path1, ChassisSpeeds(0, 0), wpimath.geometry.Rotation2d.fromDegrees(start_rotation))
        #  except Exception as e:
        #      raise

    def execute(self):
        pass
