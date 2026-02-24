from phoenix6.configs import CANcoderConfiguration
from phoenix6.signals import SensorDirectionValue

from consts.consts import Constants


class CTREConfigs:
    swerveCanCoderConfig = CANcoderConfiguration()

    swerveCanCoderConfig.magnet_sensor.with_absolute_sensor_discontinuity_point(
        0.5
    ).with_sensor_direction(SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE)
    swerveCanCoderConfig.sensorDirection = Constants.Swerve.canCoderInvert
