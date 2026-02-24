from magicbot import AutonomousStateMachine, state
from components.swerve import Swerve
from components.limelight import Vision
from components.downpour import Downpour
from components.lift import Lift
from components.arm import Arm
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

    MODE_NAME = "One Coral Safe Red"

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
        self.curr_pose = Pose2d(0, 0, 0)
        self.starting_pose = Pose2d(
            self.curr_pose.X(), self.curr_pose.Y(), Rotation2d().fromDegrees(0)
        )
        self.ending_pose = Pose2d(
            self.curr_pose.X() + 2.3, self.curr_pose.Y(), Rotation2d.fromDegrees(0)
        )
        waypoints = PathPlannerPath.waypointsFromPoses(
            [self.curr_pose, self.ending_pose]
        )
        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            90,
            0,
        )
        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(path, self.controller)
        self.next_state_now("put_l1")

    @state()
    def put_l1(self, state_tm):
        if state_tm > 2:
            self.arm.open()
            self.arm.motion_set_angle(Constants.ARM.angle_l2)
            self.lift.set_length(80)
            if state_tm > 3:
                self.put.open()
            if state_tm > 6:
                self.next_state_now("done_l1")

    @state()
    def done_l1(self):
        self.put.close()
        self.arm.close()
        self.next_state_now("drive_second")

    @state()
    def drive_second(self):
        self.curr_pose = Pose2d(12.3, 3.9, -90)
        self.starting_pose = Pose2d(
            self.curr_pose.X(), self.curr_pose.Y(), Rotation2d().fromDegrees(0)
        )
        self.ending_pose = Pose2d(11.5, 3.9, Rotation2d.fromDegrees(0))
        waypoints = PathPlannerPath.waypointsFromPoses(
            [self.curr_pose, self.ending_pose]
        )
        path = self.traj_gen.gen_pathplanner_trajectory(
            waypoints,
            -90,
            self.curr_pose.rotation().degrees(),
        )

        self.swerve.reset_odometry(path.getInitialPose())

        self.holonomic_follower.prepare_dish(path, self.controller)
        self.next_state_now("done_path")

    @state()
    def done_path(self):
        self.done()
