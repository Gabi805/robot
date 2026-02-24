from magicbot import AutonomousStateMachine, state
from components.swerve import Swerve
from components.limelight import Vision
from components.downpour import Downpour
from components.lift import Lift
from components.arm import Arm
from components.State_l4 import StateMachineL4
from wpimath.controller import ProfiledPIDControllerRadians
from consts import Constants
from pathplannerlib.path import Pose2d, Rotation2d, Translation2d, PathPlannerPath
from pathplannerlib.controller import PPHolonomicDriveController
from autonomous.traj_gen import Traj_gen
from autonomous.Holonomic_follower import HolonomicFollower
from pathplannerlib.config import PIDConstants
from math import pi


class Kitchen(AutonomousStateMachine):
    swerve: Swerve
    holonomic_follower: HolonomicFollower
    traj_gen: Traj_gen
    put: Downpour
    vision: Vision
    lift: Lift
    arm: Arm
    state_l4: StateMachineL4

    MODE_NAME = "One Coral Red Mid L4"

    def on_disable(self):
        self.swerve.drive(Translation2d(0, 0), 0, True)

    @state(first=True)
    def config(self):
        self.theta_controller = ProfiledPIDControllerRadians(
            Constants.AutoConstants.kPThetaController,
            0,
            0,
            Constants.AutoConstants.kThetaControllerConstraints,
        )
        self.theta_controller.enableContinuousInput(-pi, pi)

        self.controller = PPHolonomicDriveController(
            PIDConstants(Constants.AutoConstants.kPXController, 0, 0, 0),
            PIDConstants(Constants.AutoConstants.kPThetaController, 0, 0, 0),
            Constants.Swerve.maxSpeed,
        )
        self.next_state_now("start_path")

    @state()
    def start_path(self):
        self.curr_pose = self.swerve.get_pose()
        self.starting_pose = self.curr_pose
        self.starting_pose = Pose2d(
            self.curr_pose.X(), self.curr_pose.Y(), Rotation2d().fromDegrees(0)
        )
        self.ending_pose = Pose2d(11.6, 4.1, Rotation2d.fromDegrees(0))
        waypoints = PathPlannerPath.waypointsFromPoses(
            [self.curr_pose, self.ending_pose]
        )

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            0,
            self.curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(path, self.controller)

        self.next_state_now("wait")

    @state()
    def wait(self, state_tm):
        if state_tm > 1.5:
            self.lift.set_length(675)
            if (
                abs(Constants.Lift.Tolerance - self.lift.get_length())
                >= Constants.Lift.up_l4
            ):
                self.next_state_now("up_angle")

    @state()
    def up_angle(self, state_tm):
        self.arm.motion_set_angle(58)
        self.lift.set_length(675)
        if state_tm > 2.5:
            self.next_state_now("drive_second")

    @state()
    def drive_second(self):
        self.curr_pose = self.swerve.get_pose()
        self.starting_pose = self.curr_pose
        self.starting_pose = Pose2d(
            self.curr_pose.X(), self.curr_pose.Y(), Rotation2d().fromDegrees(0)
        )
        self.ending_pose = Pose2d(12, 4.1, Rotation2d.fromDegrees(0))
        waypoints = PathPlannerPath.waypointsFromPoses(
            [self.curr_pose, self.ending_pose]
        )

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            0,
            self.curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(path, self.controller)

        self.next_state_now("put_l4")

    @state()
    def put_l4(self, state_tm):
        self.lift.set_length(670)
        self.arm.motion_set_angle(58)
        if state_tm > 1.5:
            self.arm.open()
        if state_tm > 2.5:
            self.next_state_now("drive_third")

    @state()
    def drive_third(self):
        self.curr_pose = self.swerve.get_pose()
        self.starting_pose = self.curr_pose
        self.starting_pose = Pose2d(
            self.curr_pose.X(), self.curr_pose.Y(), Rotation2d().fromDegrees(0)
        )
        self.ending_pose = Pose2d(11.5, 4.1, Rotation2d.fromDegrees(0))
        waypoints = PathPlannerPath.waypointsFromPoses(
            [self.curr_pose, self.ending_pose]
        )

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            0,
            self.curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(path, self.controller)
        self.lift.lower_lift()
        self.next_state_now("done_path")

    # @state()
    # def lift(self, state_tm):
    #     if state_tm > 1:
    #         self.lift.lowerLift()
    #     if self.lift.mag_sensor.get():
    #         self.next_state_now("done_path")

    @state()
    def done_path(self):
        self.done()
