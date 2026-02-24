import wpilib
from components.swerve import Swerve
from wpilib import Timer
from wpimath.geometry import Rotation2d, Translation2d, Pose2d, Pose3d
import ntcore
from wpilib import DriverStation
from components.limelight_helpers import LimelightHelpers
from robotpy_apriltag import AprilTagFieldLayout, AprilTagField


class Vision:
    swerve: Swerve
    limelight_helpers: LimelightHelpers

    def __init__(self):
        self.first = True
        self.limelight = ntcore.NetworkTableInstance.getDefault().getTable("limelight")
        self.april_tag_field = AprilTagFieldLayout.loadField(
            AprilTagField.k2025ReefscapeWelded
        )
        self.april_tags = AprilTagFieldLayout

    def get_limelight_pose(self):
        pose_data = self.limelight.getEntry("botpose_wpiblue").getDoubleArray(0.0)
        should_update = self.limelight.getEntry("tv").getDouble(
            0.0
        )  # check for target visibility

        if should_update == 1.0:
            return Pose2d(
                Translation2d(pose_data[0], pose_data[1]),
                Rotation2d.fromDegrees(pose_data[5]),
            ), (Timer.getFPGATimestamp() - pose_data[6] / 1000.0)
        else:
            return None

    def in_range(self, coordinate: Translation2d):
        return (
            self.swerve.odometry.getEstimatedPosition()
            .translation()
            .distance(coordinate)
            < 0.4
        )

    def get_target_area(self):
        return self.limelight.getEntry("ta").getDouble(0.0)

    def get_dist_from_tag(self):
        return Pose2d(
            self.limelight.getEntry("tx").getDouble(0.0),
            self.limelight.getEntry("ty").getDouble(0.0),
        )

    def get_tag_pose(self):
        return self.limelight.getEntry("botpose_targetspace").getDoubleArray(0.0)
    def get_pose3d(self):
      if DriverStation.getAlliance() == DriverStation.Alliance.kRed:
          return LimelightHelpers.to_Pose3D(self.limelight_helpers.get_botpose_wpired("limelight"))
      else:
            return LimelightHelpers.to_Pose3D(self.limelight_helpers.get_botpose_wpiblue("limelight"))

    def get_pose2d(self):
        if DriverStation.getAlliance() == DriverStation.Alliance.kRed:
            return LimelightHelpers.to_Pose2D(self.limelight_helpers.get_botpose_wpired("limelight"))
        else:
            return LimelightHelpers.to_Pose2D(self.limelight_helpers.get_botpose_wpiblue("limelight"))


    def get_tag_id(self):
        tag_id = self.limelight.getEntry("tid").getDouble(0.0)
        if tag_id != -1:
            return int(tag_id)

        return 0

    def get_tag_Pose(self):
        return self.april_tag_field.getTagPose(self.get_tag_id())

    def nearest_tag(self):
        tag_poses = [tag.pose.toPose2d() for tag in self.april_tag_field.getTags()]
        nearest_tag_pose = self.swerve.get_pose().nearest(tag_poses)
        return nearest_tag_pose


    def execute(self):
        ll_pose = self.get_limelight_pose()
        try:
            if ll_pose is not None and self.get_target_area() > 0.3:
                if self.first:
                    self.swerve.reset_odometry(ll_pose[0])
                    if DriverStation.getAlliance() == DriverStation.Alliance.kRed:
                        self.swerve.gyro.set_yaw(
                            (
                                ll_pose[0].rotation() + Rotation2d.fromDegrees(180)
                            ).degrees()
                        )
                    else:
                        self.swerve.gyro.set_yaw((ll_pose[0].rotation()).degrees())
                    self.first = False
                elif self.in_range(ll_pose[0].translation()):
                    self.swerve.odometry.addVisionMeasurement(
                        ll_pose[0], timestamp=ll_pose[1]
                    )
        except Exception:
            pass
