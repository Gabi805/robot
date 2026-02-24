from magicbot import StateMachine, state, timed_state
from components.swerve import Swerve
from wpimath.geometry import Translation2d
from pathplannerlib.path import PathPlannerTrajectory
from pathplannerlib.controller import PPHolonomicDriveController
from wpilib import DriverStation
from datetime import datetime
from wpimath.kinematics import ChassisSpeeds


class HolonomicFollower(StateMachine):
    swerve: Swerve

    def __init__(self):
        self.has_finished = False

    def on_disable(self) -> None:
        self.swerve.drive(Translation2d(0, 0), 0, False)

    def prepare_dish(
        self, trajectory: PathPlannerTrajectory, controller: PPHolonomicDriveController
    ):
        self.trajectory = trajectory
        self.controller = controller
        self.controller.reset(self.swerve.get_pose(), ChassisSpeeds(0, 0))
        self.has_finished = False
        self.engage()

    @state(first=True, must_finish=True)
    def initialize(self):
        self.next_state_now("perform")

    @state(must_finish=True)
    def perform(self, state_tm):
        target_pose = self.trajectory.sample(state_tm)
        # print(f"TargetPose={target_pose}")
        # logger.log_to_elk(severity="INFO", component="Holonomic_followerTARGET", data=target_pose,
        #                        exception="exception?", args="target pose")
        # logger.log_to_elk(severity="INFO", component="Holonomic_followerSTATE", data=state_tm,
        #                        exception=self.trajectory.getTotalTimeSeconds(), args="state time")
        # logger.log_to_elk(severity="INFO", component="Holonomic_followerCURRPOS", data=self.swerve.get_pose(),
        #                   exception="meow", args="EstimatedPos")
        target = self.controller.calculateRobotRelativeSpeeds(
            self.swerve.get_pose(), target_pose
        )
        self.swerve.drive(Translation2d(target.vx, target.vy), target.omega, False)

        if state_tm > self.trajectory.getTotalTimeSeconds() + 1:
            self.next_state_now("finished")

    @state(must_finish=True)
    def finished(self):
        self.swerve.drive(Translation2d(0, 0), 0, True)
        self.has_finished = True
        print(
            f"Time={self.trajectory.getTotalTimeSeconds()}, FinishedDrivePath={self.has_finished}"
        )
        self.done()
