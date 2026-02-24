from wpilib import DriverStation

def inches_to_meters(num) :
    return num * 0.0254


def feet_to_meters(num):
    return inches_to_meters(num) * 12.0
field_width = inches_to_meters(651.22)
field_length = inches_to_meters(317.69)
tag_length = inches_to_meters(6.5)
class FieldConsts:
    class Field:
        Driver_to_hub_center = inches_to_meters(182.11)
        Driver_to_field_center = inches_to_meters(325.61)
        Driver_to_neutral_zone_start = inches_to_meters(182.11)
        Auto_line_to_outpost = inches_to_meters(156.61)
        Auto_line_to_depot = inches_to_meters(129.61)
        Auto_line_to_ladder = inches_to_meters(115.05)

    class Hub:
        if DriverStation.Alliance.kBlue:
            hub_middle_x = inches_to_meters(182.11)
            hub_middle_y = inches_to_meters(317.69 / 2)
        else:
            hub_middle_x = inches_to_meters(469.11)
            hub_middle_y = inches_to_meters(317.69 / 2)

