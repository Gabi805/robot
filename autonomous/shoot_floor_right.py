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
    vision: Vision

    MODE_NAME = "Shoot Floor - Blue Right"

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
        curr_pose = self.swerve.get_pose()
        starting_pose = Pose2d(curr_pose.X(), curr_pose.Y(), Rotation2d().fromDegrees(0))
        ending_pose = Pose2d(2.566, 2.538, Rotation2d.fromDegrees(64.782))
        waypoints = PathPlannerPath.waypointsFromPoses([starting_pose, ending_pose])

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            37.875,
            curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(
            path,
            self.controller
        )

        self.next_state_now("wait")

    @state()
    def wait(self):
        if self.holonomic_follower.has_finished:
            self.next_state_now("drive_second")
    @state
    def drive_second(self):
         curr_pose = self.swerve.get_pose()
         starting_pose = Pose2d(curr_pose.X(), curr_pose.Y(), Rotation2d().fromDegrees(0))
         ending_pose = Pose2d(0.856 , 5.995 , Rotation2d.fromDegrees(126.135))
         waypoints = PathPlannerPath.waypointsFromPoses([curr_pose, ending_pose])

         path = self.traj_gen.gen_pathplanner_trajectory(
             waypoints,
             0,
             curr_pose.rotation().degrees(),
         )


         self.holonomic_follower.prepare_dish(
             path,
             self.controller
         )

         self.next_state_now("wait_sec")

    @state()
    def wait_sec(self):
        if self.holonomic_follower.has_finished:
            self.next_state_now("drive_third")

    @state
    def drive_third(self):
        curr_pose = self.swerve.get_pose()
        starting_pose = Pose2d(curr_pose.X(), curr_pose.Y(), Rotation2d().fromDegrees(0))
        ending_pose = Pose2d(2.266, 4.054, Rotation2d.fromDegrees(177.474))
        waypoints = PathPlannerPath.waypointsFromPoses([curr_pose, ending_pose])

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            0,
            curr_pose.rotation().degrees(),
        )

        self.holonomic_follower.prepare_dish(
            path,
            self.controller
        )

        self.next_state_now("wait_third")

    @state()
    def wait_third(self):
        if self.holonomic_follower.has_finished:
            self.next_state_now("done_path")


    @state()
    def done_path(self):
        self.done()
