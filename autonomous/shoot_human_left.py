from math import pi
from magicbot import AutonomousStateMachine, state
from components.swerve import Swerve
from components.limelight import Vision
from wpimath.controller import ProfiledPIDControllerRadians
from consts.consts import Constants
from pathplannerlib.path import Pose2d, Rotation2d, Translation2d, PathPlannerPath
from pathplannerlib.controller import PPHolonomicDriveController
from autonomous.traj_gen import TrajGen
from autonomous.holonomic_follower import HolonomicFollower
from pathplannerlib.config import PIDConstants



class Kitchen(AutonomousStateMachine):
    swerve: Swerve
    holonomic_follower: HolonomicFollower
    traj_gen: TrajGen

    MODE_NAME = "Shoot Human - Blue Left"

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
        self.curr_pose = self.swerve.get_pose()
        self.starting_pose = self.curr_pose
        self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), Rotation2d().fromDegrees(180))
        self.ending_pose = Pose2d(2.455 , 5.007 , Rotation2d.fromDegrees(180))
        waypoints = PathPlannerPath.waypointsFromPoses([self.curr_pose, self.ending_pose])

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            139.399,
            self.curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(
            path,
            self.controller
        )

        self.next_state_now("drive_second")

    @state
    def drive_second(self):
         self.curr_pose = self.swerve.get_pose()
         self.starting_pose = self.curr_pose
         self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), Rotation2d().fromDegrees(180))
         self.ending_pose = Pose2d(0.415 , 0.650 , Rotation2d.fromDegrees(180))
         waypoints = PathPlannerPath.waypointsFromPoses([self.curr_pose, self.ending_pose])

         path = self.traj_gen.gen_pathplanner_trajectory(
             waypoints,
             180,
             self.curr_pose.rotation().degrees(),
         )

         self.swerve.reset_odometry(path.getInitialPose())

         self.holonomic_follower.prepare_dish(
             path,
             self.controller
         )

         self.next_state_now("drive_third")

    @state
    def drive_third(self):
        self.curr_pose = self.swerve.get_pose()
        self.starting_pose = self.curr_pose
        self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), Rotation2d().fromDegrees(180))
        self.ending_pose = Pose2d(2.779 , 2.707 , Rotation2d.fromDegrees(180))
        waypoints = PathPlannerPath.waypointsFromPoses([self.curr_pose, self.ending_pose])

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            -135.000,
            self.curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(
            path,
            self.controller
        )

        self.next_state_now("done_path")




    @state()
    def done_path(self):
        self.done()
