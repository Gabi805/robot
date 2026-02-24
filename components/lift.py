from phoenix6.hardware import TalonFX
from wpilib import DigitalInput
from phoenix6.controls import DutyCycleOut
from wpimath import controller
from consts import Constants
from phoenix6.controls import DutyCycleOut
from phoenix6.controls import VoltageOut
from phoenix6 import configs
from phoenix6.controls import MotionMagicVoltage
from phoenix6.signals import GravityTypeValue


class Lift:
    motor: TalonFX
    limit_switch: DigitalInput
    mag_sensor: DigitalInput
    motor_out = DutyCycleOut(0)
    motor_speed = -0.1


    # motor_max_amper = 60
    # motor_min_amper = -60
    lift_controller: controller.PIDController



    def __init__(self):
        self.speed = 0
        self.target = 0
        self.lift_motor_config = configs.TalonFXConfiguration()

        self.fdb = self.lift_motor_config.feedback
        self.fdb.sensor_to_mechanism_ratio = (1 / 5.61) * 142.835  # 12.8 rotor rotations per mechanism rotation
        self.fdb.feedback_rotor_offset = -1 / 4
        self.voltage = MotionMagicVoltage(0)


    def get_length(self):
         return self.motor.get_position().value * (1 / 5.61) * 142.835



    def is_docked(self):
        return self.limit_switch.get()

    def lower(self):
        self.speed = -0.08

    def get_motor_amp(self):
        return self.motor.get_supply_current().value

    def lower_lift(self):
        if abs(self.get_length() - Constants.Lift.Tolerance) >= Constants.Lift.up:
            self.speed = -0.2
        else:
            self.speed = -0.08

    def set_length(self, length):
        if abs(self.get_length() - length) > Constants.Lift.Tolerance:
            self.speed = self.lift_controller.calculate(self.get_length(), length)
        else:
            self.speed = Constants.Lift.motor_kg * (
                self.get_length() / Constants.Lift.UP
            )

    def lift_up(self):
        self.speed = 0.1

    def lift_down(self):
        self.speed = - 0.1

    def zero_length(self):
        if self.mag_sensor.get():
            self.motor.set_position(0)

    def config_motion_magic(self):
        self.lift_motor_slot0_configs = self.lift_motor_config.slot0

        self.lift_motor_slot0_configs.k_s = 0
        self.lift_motor_slot0_configs.k_v = 0
        self.lift_motor_slot0_configs.k_a = 0
        self.lift_motor_slot0_configs.k_p = 0
        self.lift_motor_slot0_configs.k_i = 0
        self.lift_motor_slot0_configs.k_d = 0
        self.lift_motor_slot0_configs.with_gravity_type(GravityTypeValue.ELEVATOR_STATIC)
        self.lift_motor_slot0_configs.k_g = 0

        self.motion_magic_configs = self.lift_motor_config

        self.motion_magic_configs.motion_magic_cruise_velocity = 0  # Target cruise velocity of 80 rps
        self.motion_magic_configs.motion_magic_acceleration = 0 # Target acceleration of 160 rps/s (0.5 seconds)
        self.motion_magic_configs.motion_magic_jerk = 0

    def execute(self):
        # self.motor.set_control(self.voltage.with_position(self.target).with_slot(0))
        self.motor.set_control(DutyCycleOut(self.speed))
        self.speed = 0
        # self.zero_length()

