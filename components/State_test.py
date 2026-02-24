# from magicbot import StateMachine, state
# from consts import Constants
# from lift import Lift
# from arm import Arm
# from downpour import Put
# from consts import Constants
# from swerve import Swerve
#
# from traj_gen import Traj_gen
#
# from wpimath.controller import ProfiledPIDControllerRadians
# from consts import Constants
# from pathplannerlib.path import Pose2d, Rotation2d,Translation2d
# from pathplannerlib.controller import PPHolonomicDriveController
# from pathplannerlib.config import PIDConstants
# from math import pi
# from Holonomic_follower import HolonomicFollower
#
# class StateTest(StateMachine):
#     lift: Lift
#     arm: Arm
#     swerve: Swerve
#     put: Put
#     holonomic_follower: HolonomicFollower
#     traj_gen: Traj_gen
#
#     def __init__(self):
#         self.has_finished = False
#
#
#     def start_test(self):
#         self.theta_controller = ProfiledPIDControllerRadians(Constants.AutoConstants.kPThetaController,
#                                                              0,
#                                                              0,
#                                                              Constants.AutoConstants.kThetaControllerConstraints)
#         self.theta_controller.enableContinuousInput(-pi, pi)
#
#         self.controller = PPHolonomicDriveController(PIDConstants(Constants.AutoConstants.kPXController, 0, 0, 0),
#                                                      PIDConstants(Constants.AutoConstants.kPThetaController, 0, 0, 0),
#                                                      Constants.Swerve.maxSpeed,)
#         self.engage()
#
#
#     @state(first=True)
#     def test_lift(self):
#         self.lift.setLength(600)
#         assert abs(Constants.Lift.up - self.lift.get_length()) <= Constants.Lift.Tolerance
#         self.next_state_now("arm_test")
#
#
#     @state()
#     def arm_test(self):
#         self.arm.setAngle(0)
#         assert abs(Constants.ARM.angle_l2 - self.lift.get_length()) <= Constants.ARM.TOLERANCE
#         self.next_state_now("get_down_test")
#
#
#     @state()
#     def get_down(self):
#         if self.arm.open():
#             self.arm.setAngle(-107)
#             if abs(Constants.ARM.angle_l2 - self.arm.get_angel()) <= Constants.ARM.TOLERANCE:
#                 self.next_state_now("drive_test")
#
#
#     @state()
#     def drive_test(self):
#         self.curr_pose = Pose2d(0, 0, 0)
#         self.starting_pose = Pose2d(self.curr_pose.X(), self.curr_pose.Y(), Rotation2d().fromDegrees(0))
#         self.ending_pose = Pose2d(self.curr_pose.X() + 1, self.curr_pose.Y(), Rotation2d.fromDegrees(0))
#         waypoints = [self.starting_pose, self.ending_pose]
#
#         path = self.traj_gen.gen_pathplanner_trajectory(
#             waypoints,
#             0,
#             0
#         )
#
#         self.swerve.reset_odometry(path.getInitialTargetHolonomicPose())
#
#         self.holonomic_follower.prepare_dish(
#             path,
#             self.controller
#         )
#         self.next_state_now("done_path")
#
#
#     @state()
#     def done_l3(self):
#         self.has_finished = True
#         self.done()
