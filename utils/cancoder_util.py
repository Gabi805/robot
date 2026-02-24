from phoenix6.hardware import CANcoder
from enum import Enum


class CCUsage(Enum):
    kAll = 1
    kSensorDataOnly = 2
    kFaultsOnly = 3
    kMinimal = 4


# Sets status frames for the CTRE CANCoder. #
class CANCoderUtil:
    @staticmethod
    def set_cancoder_bus_usage(cancoder: CANcoder, usage: CCUsage):
        if usage == CCUsage.kAll:
            cancoder.get_position().set_update_frequency(10)
        elif usage == CCUsage.kSensorDataOnly:
            cancoder.get_position().set_update_frequency(100)
        elif usage == CCUsage.kFaultsOnly:
            cancoder.get_position().set_update_frequency(100)
        elif usage == CCUsage.kMinimal:
            cancoder.get_position().set_update_frequency(100)
