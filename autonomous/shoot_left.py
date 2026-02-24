from pathplannerlib.path import PathPlannerPath
from magicbot import AutonomousStateMachine, state
from components.swerve import Swerve
from components.limelight import Vision
from wpimath.controller import ProfiledPIDControllerRadians
from consts.consts import Constants
from pathplannerlib.path import Pose2d, Rotation2d, Translation2d, PathPlannerPath
from pathplannerlib.controller import PPHolonomicDriveController
from pathplannerlib.path import PathPlannerPath, GoalEndState, PathPlannerTrajectory, PathConstraints, IdealStartingState
from autonomous.traj_gen import TrajGen
from autonomous.holonomic_follower import HolonomicFollower
from pathplannerlib.config import PIDConstants
from math import pi


class Kitchen(AutonomousStateMachine):
    swerve: Swerve
    holonomic_follower: HolonomicFollower
    traj_gen: TrajGen

    MODE_NAME = "Shoot One - Blue Left"

    def on_disable(self):
        self.swerve.drive(Translation2d(0, 0), 0, True)

    @state(first=True)
    def config(self):
        self.theta_controller = ProfiledPIDControllerRadians(Constants.AutoConstants.kPThetaController,
                                                             0,
                                                             0,
                                                             Constants.AutoConstants.kThetaControllerConstraints)
        self.theta_controller.enableContinuousInput(-pi, pi)

        self.controller = PPHolonomicDriveController(PIDConstants(Constants.AutoConstants.kPXController, 0, 0, 0),
                                                     PIDConstants(Constants.AutoConstants.kPThetaController, 0, 0, 0),
                                                     Constants.Swerve.maxSpeed)
        self.next_state_now("start_path")

    @state()
    def start_path(self):
        self.curr_pose = Pose2d(12.915 , 7.380 , Rotation2d.fromDegrees(0))
        self.starting_pose = self.curr_pose
        self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), self.curr_pose.rotation().degrees())
        self.ending_pose = Pose2d(13.743, 5.077, Rotation2d.fromDegrees(0))
        waypoints = PathPlannerPath.waypointsFromPoses([self.curr_pose, self.ending_pose])
        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            133.919,
            self.curr_pose.rotation().degrees(),
        )
        # pathConstrains = PathConstraints(
        # Constants.AutoConstants.kMaxSpeedMetersPerSecond,
        # Constants.AutoConstants.kMaxAccelerationMetersPerSecondSquared,
        # Constants.AutoConstants.kMaxAngularSpeedRadiansPerSecond,
        # Constants.AutoConstants.kMaxAngularSpeedRadiansPerSecondSquared)
        # goal = path.getEndState()
        # mir = PathPlannerPath(waypoints , pathConstrains , None , goal
                       #       )
        # PathPlannerPath.mirrorPath(mir)
        # new_path = self.traj_gen.gen_pathplanner_trajectory(
        #     mir
        # )
        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(
            path,
            self.controller
        )

        self.next_state_now("done_path")




    @state()
    def done_path(self):
        self.done()
