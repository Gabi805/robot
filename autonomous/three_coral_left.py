from magicbot import AutonomousStateMachine, state
from components.swerve import Swerve
from components.limelight import Vision
from components.State_l4 import StateMachineL4
from components.arm import Arm
from components.lift import Lift
from components.downpour import Downpour
from components.intake_state import IntakeState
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
    state_l4: StateMachineL4
    arm: Arm
    put: Downpour
    vision: Vision
    lift: Lift
    intake_state: IntakeState

    MODE_NAME = "Two Coral Left L4 Blue"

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
        self.next_state_now("start_path1")

    @state()
    def start_path1(self):
        self.curr_pose = self.swerve.get_pose()
        self.starting_pose = Pose2d(
            self.curr_pose.X(), self.curr_pose.Y(), Rotation2d.fromDegrees(0)
        )
        self.ending_pose = Pose2d(5.1, 3.4, Rotation2d.fromDegrees(108))
        waypoints = PathPlannerPath.waypointsFromPoses(
            [self.curr_pose, self.ending_pose]
        )

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints, 121, self.curr_pose.rotation().degrees()
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(path, self.controller)
        self.next_state_now("wait")

    @state()
    def wait(self, state_tm):
        if self.holonomic_follower.has_finished:
            self.state_l4.put_l4()
        if state_tm > 2:
            self.arm.open()
        if state_tm > 3:
            self.next_state_now("drive_third")

    # @state()
    # def put_l4(self):
    #     self.curr_pose = self.swerve.get_pose()
    #     self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), Rotation2d.fromDegrees(0))
    #     self.ending_pose = Pose2d(5.1, 3.4, Rotation2d.fromDegrees(108))
    #     waypoints = PathPlannerPath.waypointsFromPoses([self.curr_pose, self.ending_pose])
    #
    #     path = self.traj_gen.gen_pathplanner_trajectory(
    #         waypoints,
    #         121,
    #         self.curr_pose.rotation().degrees(),
    #     )
    #     self.swerve.reset_odometry(path.getInitialPose())
    #
    #     self.holonomic_follower.prepare_dish(
    #         path,
    #         self.controller
    #     )
    #     self.next_state_now("done_l4")

    # @state()
    # def done_l4(self, state_tm):
    #     self.lift.setLength(670)
    #     self.arm.setAngle(58)
    #     if state_tm > 1:
    #        self.arm.open()
    #     if state_tm > 1.5:
    #         self.next_state_now("drive_second")

    # @state()
    # def drive_second(self):
    #     self.curr_pose = self.swerve.get_pose()
    #     self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), Rotation2d.fromDegrees(0))
    #     self.ending_pose = Pose2d(3.1, 1.32, Rotation2d.fromDegrees(-154.78))
    #     waypoints = PathPlannerPath.waypointsFromPoses([self.curr_pose, self.ending_pose])
    #
    #     self.traj_gen.gen_trajectory(waypoints, False, 0.0, 3)
    #
    #     path = self.traj_gen.gen_pathplanner_trajectory(
    #         waypoints,
    #         90,
    #         self.curr_pose.rotation().degrees(),
    #
    #     )
    #
    #     self.swerve.reset_odometry(path.getInitialPose())
    #
    #     self.holonomic_follower.prepare_dish(
    #         path,
    #         self.controller
    #     )
    #     self.next_state_now("wait1")

    # @state()
    # def wait1(self):
    #     self.lift.lowerLift()
    #     if self.holonomic_follower.has_finished:
    #         self.next_state_now("drive_third")

    # @state()
    # def drive_third(self):
    #     self.curr_pose = self.swerve.get_pose()
    #     self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), Rotation2d.fromDegrees(0))
    #     self.ending_pose = Pose2d(3, 1.32, Rotation2d.fromDegrees(0))
    #     waypoints = PathPlannerPath.waypointsFromPoses([self.curr_pose, self.ending_pose])
    #
    #     path = self.traj_gen.gen_pathplanner_trajectory(
    #         waypoints,
    #         90,
    #         self.curr_pose.rotation().degrees(),
    #     )
    #
    #     self.swerve.reset_odometry(path.getInitialPose())
    #
    #     self.holonomic_follower.prepare_dish(
    #         path,
    #         self.controller
    #     )
    #     self.next_state_now("done_path")

    @state()
    def drive_third(self):
        self.curr_pose = self.swerve.get_pose()
        self.starting_pose = Pose2d(
            self.curr_pose.X(), self.curr_pose.Y(), Rotation2d.fromDegrees(0)
        )
        self.ending_pose = Pose2d(0.2, 0.1, Rotation2d.fromDegrees(-162.4))
        waypoints = PathPlannerPath.waypointsFromPoses(
            [self.curr_pose, self.ending_pose]
        )

        # self.traj_gen.gen_trajectory(waypoints, False, 3, 0.0)

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            50,
            self.curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(path, self.controller)
        self.next_state_now("wait1")

    @state()
    def wait1(self):
        self.lift.lower_lift()
        if self.holonomic_follower.has_finished:
            self.next_state_now("wait2")

    @state()
    def wait2(self):
        self.intake_state.intake_start()
        if self.put.get_dist():
            self.next_state_now("drive_fourth")

    @state()
    def drive_fourth(self):
        self.curr_pose = self.swerve.get_pose()
        self.starting_pose = Pose2d(
            self.curr_pose.X(), self.curr_pose.Y(), Rotation2d.fromDegrees(0)
        )
        self.ending_pose = Pose2d(4.3, 3.1, Rotation2d.fromDegrees(33))
        waypoints = PathPlannerPath.waypointsFromPoses(
            [self.curr_pose, self.ending_pose]
        )

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            45,
            self.curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(path, self.controller)
        self.next_state_now("wait3")

    @state()
    def wait3(self):
        self.intake_state.intake_start()
        self.arm.motion_set_angle(-95)
        if not self.arm.distance.get():
            self.arm.close()
            self.lift.set_length(0)
        if self.holonomic_follower.has_finished:
            self.next_state_now("wait4")

    # @state()
    # def put_l4_second(self,state_tm):
    #     if state_tm > 0.5:
    #         self.state_l4.put_l4()
    #     if state_tm > 1:
    #         self.next_state_now("drive_fifth")

    # @state()
    # def drive_fifth(self):
    #     self.curr_pose = self.swerve.get_pose()
    #     self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), Rotation2d.fromDegrees(0))
    #     self.ending_pose = Pose2d(4.3, 3.1, Rotation2d.fromDegrees(0))
    #     waypoints = PathPlannerPath.waypointsFromPoses([self.curr_pose, self.ending_pose])
    #
    #     path = self.traj_gen.gen_pathplanner_trajectory(
    #         waypoints,
    #         61.5,
    #         self.curr_pose.rotation().degrees(),
    #     )
    #
    #     self.swerve.reset_odometry(path.getInitialPose())
    #
    #     self.holonomic_follower.prepare_dish(
    #         path,
    #         self.controller
    #     )
    #     self.next_state_now("wait4")

    @state()
    def wait4(self, state_tm):
        self.state_l4.put_l4()
        if state_tm > 2:
            self.arm.open()
        if state_tm > 3:
            self.next_state_now("drive_sixth")

    @state()
    def drive_sixth(self):
        self.curr_pose = self.swerve.get_pose()
        self.starting_pose = Pose2d(
            self.curr_pose.X(), self.curr_pose.Y(), Rotation2d.fromDegrees(0)
        )
        self.ending_pose = Pose2d(0.2, 0.1, Rotation2d.fromDegrees(50))
        waypoints = PathPlannerPath.waypointsFromPoses(
            [self.curr_pose, self.ending_pose]
        )

        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            50,
            self.curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(path, self.controller)
        self.next_state_now("wait5")

    @state()
    def wait5(self):
        self.lift.lower_lift()
        self.intake_state.intake_start()
        if self.put.get_dist():
            self.next_state_now("done_path")

    # @state()
    # def drive_seventh(self):
    #     self.curr_pose = self.swerve.get_pose()
    #     self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), Rotation2d.fromDegrees(0))
    #     self.ending_pose = Pose2d(3.9, 3.1, Rotation2d.fromDegrees(42))
    #     waypoints = PathPlannerPath.waypointsFromPoses([self.curr_pose, self.ending_pose])
    #
    #     path = self.traj_gen.gen_pathplanner_trajectory(
    #         waypoints,
    #         60,
    #         self.curr_pose.rotation().degrees(),
    #     )
    #
    #     self.swerve.reset_odometry(path.getInitialPose())
    #
    #     self.holonomic_follower.prepare_dish(
    #         path,
    #         self.controller
    #     )
    #     self.next_state_now("wait6")
    #
    # @state()
    # def wait6(self):
    #     self.intake_state.intake_start()
    #     self.arm.setAngle(-95)
    #     if not self.arm.distance.get():
    #         self.arm.close()
    #         self.lift.setLength(0)
    #     if self.holonomic_follower.has_finished:
    #         self.next_state_now("wait7")
    #
    # # @state()
    # # def put_l4_second(self,state_tm):
    # #     if state_tm > 0.5:
    # #         self.state_l4.put_l4()
    # #     if state_tm > 1:
    # #         self.next_state_now("drive_fifth")
    #
    #
    # @state()
    # def wait7(self, state_tm):
    #     self.state_l4.put_l4()
    #     if state_tm > 2:
    #         self.arm.open()
    #     if state_tm > 3:
    #         self.next_state_now("done_path")

    @state()
    def done_path(self):
        self.done()
