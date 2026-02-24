from rev import SparkMax, SparkBase, SparkMaxConfig
from enum import Enum


class Usage(Enum):
    kAll = 1
    kPositionOnly = 2
    kVelocityOnly = 3
    kMinimal = 4


# Sets motor usage for a Spark Max motor controller #
class SparkMaxUtil:
    @staticmethod
    def set_spark_max_bus_usage(config: SparkMaxConfig, usage: Usage):

        if usage == Usage.kAll:
            config.signals.primaryEncoderVelocityPeriodMs(20)
            config.signals.primaryEncoderPositionPeriodMs(20)
            config.signals.analogVoltagePeriodMs(50)
        elif usage == Usage.kPositionOnly:
            config.signals.primaryEncoderVelocityPeriodMs(500)
            config.signals.primaryEncoderPositionPeriodMs(20)
            config.signals.analogVoltagePeriodMs(500)
        elif usage == Usage.kVelocityOnly:
            config.signals.primaryEncoderVelocityPeriodMs(20)
            config.signals.primaryEncoderPositionPeriodMs(500)
            config.signals.analogVoltagePeriodMs(500)
        elif usage == Usage.kMinimal:
            config.signals.primaryEncoderVelocityPeriodMs(500)
            config.signals.primaryEncoderPositionPeriodMs(500)
            config.signals.analogVoltagePeriodMs(500)
