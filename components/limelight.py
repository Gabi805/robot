from components.swerve import Swerve
from wpilib import Timer, DriverStation
from wpimath.geometry import Rotation2d, Translation2d, Pose2d
import ntcore
from utils.limelight_helpers import LimelightHelpers
from robotpy_apriltag import AprilTagFieldLayout, AprilTagField
from consts.consts import Constants


class Vision:
    swerve: Swerve
    limelight_helpers: LimelightHelpers

    def __init__(self):
        self.initialized_pose = False

        self.limelight_left = ntcore.NetworkTableInstance.getDefault().getTable(
            Constants.Vision.ll_left_name
        )
        self.limelight_right = ntcore.NetworkTableInstance.getDefault().getTable(
            Constants.Vision.ll_right_name
        )

        self.april_tag_field = AprilTagFieldLayout.loadField(
            AprilTagField.k2026RebuiltWelded
        )

    def get_pose_ll_left(self):
        if not self.initialized_pose:
            pose_data = self.limelight_left.getEntry("botpose_wpiblue").getDoubleArray(0.0)
        else:
            pose_data = self.limelight_left.getEntry("botpose_orb_wpiblue").getDoubleArray(0.0)
        should_update = self.limelight_left.getEntry("tv").getDouble(0.0)
        if should_update == 1.0 and type(pose_data) == list:
            return (
                Pose2d(
                    pose_data[0], pose_data[1],
                    Rotation2d.fromDegrees(pose_data[5])
                ),
                Timer.getFPGATimestamp() - pose_data[6] / 1000.0
            )
        else:
            return None

    def get_pose_ll_right(self):
        if not self.initialized_pose:
            pose_data = self.limelight_right.getEntry("botpose_wpiblue").getDoubleArray(0.0)
        else:
            pose_data = self.limelight_right.getEntry("botpose_orb_wpiblue").getDoubleArray(0.0)

        should_update = self.limelight_right.getEntry("tv").getDouble(0.0)

        if should_update == 1.0 and type(pose_data) == list:
            return (
                Pose2d(
                    Translation2d(pose_data[0], pose_data[1]),
                    Rotation2d.fromDegrees(pose_data[5])
                ),
                Timer.getFPGATimestamp() - pose_data[6] / 1000.0
            )
        else:
            return None

    def mt2_ll_left(self):
        if self.initialized_pose:
            self.limelight_left.getEntry("robot_orientation_set").setDoubleArray([self.swerve.get_yaw().degrees(), 0.0, 0.0, 0.0, 0.0, 0.0])

    def mt2_ll_right(self):
        if self.initialized_pose:
            self.limelight_right.getEntry("robot_orientation_set").setDoubleArray([self.swerve.get_yaw().degrees(), 0.0, 0.0, 0.0, 0.0, 0.0])

    def get_target_area_ll_left(self):
        return self.limelight_left.getEntry("ta").getDouble(0.0)

    def get_target_area_ll_right(self):
        return self.limelight_right.getEntry("ta").getDouble(0.0)

    def get_tag_id_ll_left(self):
        tag_id = self.limelight_left.getEntry("tid").getDouble(0.0)

        if tag_id > 0:
            return int(tag_id)

        return -1

    def get_tag_id_ll_right(self):
        tag_id = self.limelight_right.getEntry("tid").getDouble(0.0)

        if tag_id > 0:
            return int(tag_id)

        return -1

    def get_dist_from_tag_ll_left(self):
        current = self.swerve.get_pose()
        id = self.get_tag_id_ll_left()
        if id > 0:
            tag = self.april_tag_field.getTagPose(id).toPose2d()
            x = abs(tag.X() - current.X())
            y = abs(tag.Y() - current.Y())
            z = Rotation2d(abs(tag.rotation().radians() - current.rotation().radians()))
            return Pose2d(
                x, y, z
            )
        return None

    def get_dist_from_tag_ll_right(self):
        current = self.swerve.get_pose()
        id = self.get_tag_id_ll_right()
        if id > 0:
            tag = self.april_tag_field.getTagPose(id).toPose2d()
            x = abs(tag.X() - current.X())
            y = abs(tag.Y() - current.Y())
            z = Rotation2d(abs(tag.rotation().radians() - current.rotation().radians()))
            return Pose2d(
                x, y, z
            )
        return None

    def get_tag_pose_ll_left(self):
        return self.april_tag_field.getTagPose(self.get_tag_id_ll_right())

    def get_tag_pose_ll_right(self):
        return self.april_tag_field.getTagPose(self.get_tag_id_ll_right())

    def nearest_tag(self):
        tag_poses = [tag.pose.toPose2d() for tag in self.april_tag_field.getTags()]
        nearest_tag_pose = self.swerve.get_pose().nearest(tag_poses)
        return nearest_tag_pose

    def use_std_dev_ll_right(self):
        dist = self.get_dist_from_tag_ll_right()
        if dist is not None:
            (
                pow(dist.X(), 2) * Constants.Vision.std_dev_right,
                pow(dist.Y(), 2) * Constants.Vision.std_dev_right,
                9999999)
        return 9999999, 9999999, 9999999

    def use_std_dev_ll_left(self):
        dist = self.get_dist_from_tag_ll_left()
        if dist is not None:
            return (
                pow(dist.X(), 2) * Constants.Vision.std_dev_left,
                pow(dist.Y(), 2) * Constants.Vision.std_dev_left,
                9999999)
        return 9999999, 9999999, 9999999

    def add_vision_left(self, ll_left: tuple[Pose2d, float]):
        if ll_left is not None and self.get_target_area_ll_left() > 0:
            self.use_std_dev_ll_left()
            self.swerve.odometry.addVisionMeasurement(
                ll_left[0],
                ll_left[1],
                self.use_std_dev_ll_left())

    def add_vision_right(self, ll_right: tuple[Pose2d, float]):
        if ll_right is not None and self.get_target_area_ll_right() > 0:
            self.swerve.odometry.addVisionMeasurement(
                ll_right[0],
                ll_right[1],
                self.use_std_dev_ll_right())

    def reset_odometry(self, init: tuple[Pose2d, float]):
        if init is not None:
            self.swerve.reset_odometry(init[0])
            if DriverStation.getAlliance() == DriverStation.Alliance.kRed:
                self.swerve.gyro.set_yaw(
                    init[0].rotation().degrees() + 180)
            else:
                self.swerve.gyro.set_yaw(
                    init[0].rotation().degrees()
                )
            self.limelight_left.getEntry("imumode_set").setDouble(1)
            self.limelight_left.getEntry("robot_orientation_set").setDoubleArray([self.swerve.get_yaw().degrees(), 0.0, 0.0, 0.0, 0.0, 0.0])
            self.limelight_left.getEntry("imumode_set").setDouble(4)

            self.limelight_right.getEntry("imumode_set").setDouble(1)
            self.limelight_right.getEntry("robot_orientation_set").setDoubleArray([self.swerve.get_yaw().degrees(), 0.0, 0.0, 0.0, 0.0, 0.0])
            self.limelight_right.getEntry("imumode_set").setDouble(4)

            self.initialized_pose = True

    def execute(self):
        ll_left = self.get_pose_ll_left()
        ll_right = self.get_pose_ll_right()
        init = ll_left

        if self.initialized_pose:
            self.mt2_ll_left()
            self.mt2_ll_right()
            self.add_vision_left(ll_left)
            self.add_vision_right(ll_right)
        else:
            self.reset_odometry(init)
