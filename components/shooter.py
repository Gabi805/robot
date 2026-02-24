from consts.consts import Constants
from phoenix6.hardware import TalonFX
from phoenix6 import configs
from phoenix6.controls import MotionMagicVelocityVoltage
from utils.math_util import in_tolerance
from utils.lookup_table import lookup_from_xy
from wpilib import DigitalInput

class Shooter:

    master_motor: TalonFX
    slave_motor: TalonFX


    def __init__(self):
        self.motor_configs = configs.TalonFXConfiguration()
        self.configs = self.motor_configs.slot0
        self.fdb = self.motor_configs.feedback
        self.motion_magic_configs = self.motor_configs.motion_magic
        self.goal_speed = 0
        self.request = MotionMagicVelocityVoltage(0)

    def apply_motion_magic(self) -> None:
        self.configs.k_s = Constants.Shooter.ks
        self.configs.k_v = Constants.Shooter.kv
        self.configs.k_a = Constants.Shooter.ka
        self.configs.k_p = Constants.Shooter.kp
        self.configs.k_i = Constants.Shooter.ki
        self.configs.k_d = Constants.Shooter.kd

        self.fdb.sensor_to_mechanism_ratio = Constants.Shooter.gear_ratio

        self.motion_magic_configs.motion_magic_acceleration = Constants.Shooter.acceleration
        self.motion_magic_configs.motion_magic_jerk = Constants.Shooter.jerk

        self.master_motor.configurator.apply(self.motor_configs)

    def set_speed(self, speed: float) -> None:
        self.goal_speed = speed

    def shoot(self, x: float, y: float) -> None:
        self.goal_speed = lookup_from_xy(x, y)

    def get_speed(self) -> float:
        return (self.master_motor.get_velocity().value + self.slave_motor.get_velocity().value) / 2

    def at_speed(self, speed: float) -> bool:
        return in_tolerance(speed, self.get_speed(), Constants.Shooter.TOLERANCE)

    def execute(self):
        # self.master_motor.set_control(self.request.with_velocity(self.goal_speed))
        self.master_motor.set(-0.5)