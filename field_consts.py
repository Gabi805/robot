# import wpilib
# from wpimath.geometry import Translation2d, Translation3d, Transform2d, Rotation2d, Pose2d
# from wpilib import DriverStation, Color
# from pathplannerlib.path import Translation2d
# import pathplannerlib.auto
# import pathplannerlib.trajectory
from robotpy_apriltag import AprilTagFieldLayout


def inches_to_meters(num: float) -> float:
    return num * 0.0254


def feet_to_meters(num: float) -> float:
    return inches_to_meters(num) * 12.0


# field
field_Width = inches_to_meters(5) + feet_to_meters(26)
field_length = feet_to_meters(57) + inches_to_meters(55 / 8)

# aprilTags
aprilTagWidth = inches_to_meters(6.5)


# coral and alge
last_coral_to_wall = inches_to_meters(48)
dist_between_field_coral = inches_to_meters(72)
coral_diameter = inches_to_meters(4.5)


class FieldConsts:
    class field:
        Auto_line_to_Reef = inches_to_meters(88)
        Auto_line_to_Coral = inches_to_meters(249.49)
        Auto_line_to_wall = inches_to_meters(280)

    class reef:
        Reef_Zone_diameter = inches_to_meters(93.50)
        Reef_Zone_to_Reff_line = inches_to_meters(14)

    class processor:
        Processor_zone_length = inches_to_meters(90)
        Processor_Zone_width = inches_to_meters(43.37)
        Processor_length = inches_to_meters(4)
        Processor_high = inches_to_meters(8)
        Processor_rib_to_carpet = inches_to_meters(7)

    class coral_station:
        Station_to_Reef = inches_to_meters(142.24)

    class barge:
        Barge_length = inches_to_meters(46)
        Barge_width = inches_to_meters(350)
        wall_to_barge_end = inches_to_meters(146.50)
