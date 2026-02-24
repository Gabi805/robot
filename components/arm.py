from phoenix6.signals import GravityTypeValue
from utils.double_solenoid_piston import DoubleSolenoidPiston
from phoenix6.hardware import TalonFX
from phoenix6.controls import DutyCycleOut
from phoenix6.controls import VoltageOut
from phoenix6 import configs
from phoenix6.controls import MotionMagicVoltage
from wpilib import  DigitalInput
from components.lift import Lift
from consts import Constants
from wpimath import controller
from math import cos, radians

class Arm:

    lift: Lift
    claw: DoubleSolenoidPiston
    angel_motor: TalonFX

    distance: DigitalInput
    arm_controller: controller.PIDController
    controller: controller.PIDController

    IS_OPENED = True


    def __init__(self):
        self.motor_speed = 0
        self.target = 0
        self.motor_configs = configs.TalonFXConfiguration()

        self.fdb = self.motor_configs.feedback
        self.fdb.sensor_to_mechanism_ratio = (1/18.21728515625) * 360 # 12.8 rotor rotations per mechanism rotation
        self.fdb.feedback_rotor_offset = -1/4

        self.voltage = MotionMagicVoltage(0)



    def get_angel(self):
        return self.angel_motor.get_position().value * 360

    def motion_magic_cfg(self):
        self.slot0_configs = self.motor_configs.slot0

        self.slot0_configs.k_s = Constants.ARM.motor_ks
        self.slot0_configs.k_v = Constants.ARM.motor_kv
        self.slot0_configs.k_a = Constants.ARM.motor_ka
        self.slot0_configs.k_p = Constants.ARM.motor_kp
        self.slot0_configs.k_i = Constants.ARM.motor_ki
        self.slot0_configs.k_d = Constants.ARM.motor_kd
        self.slot0_configs.with_gravity_type(GravityTypeValue.ARM_COSINE)
        self.slot0_configs.k_g = Constants.ARM.motor_kg

        self.motion_magic_configs = self.motor_configs.motion_magic

        self.motion_magic_configs.motion_magic_cruise_velocity = Constants.ARM.motor_cruise_velocity
        self.motion_magic_configs.motion_magic_acceleration = Constants.ARM.motor_acceleration
        self.motion_magic_configs.motion_magic_jerk = Constants.ARM.motor_jerk



    def open(self):
        self.claw.open()

    def close(self):
        self.claw.close()

    def change_claw(self):
        self.claw.change_mode()

    def zero_angle(self):
        if abs(self.lift.get_length() - Constants.Lift.Tolerance) >= 600:
            self.set_angle(-90)
        if (
            abs(self.lift.get_length() - Constants.Lift.Tolerance)
            <= Constants.Lift.up_l4
        ):
            self.set_angle(-92)

    def motion_set_angle(self, target):
        self.target = target


    def set_l4_angle(self, angle):
        if abs(self.get_angel() - angle) > Constants.ARM.TOLERANCE:
            self.motor_speed = self.controller.calculate(self.get_angel(), angle) + abs(
                cos(radians(self.get_angel())) * Constants.ARM.motor_kg
            )
        else:
            self.motor_speed = abs(
                cos(radians(self.get_angel())) * Constants.ARM.motor_kg
            )

    def set_angle(self, angle):
        if abs(self.get_angel() - angle) > Constants.ARM.TOLERANCE:
            self.motor_speed = self.arm_controller.calculate(self.get_angel(), angle) + abs(
                cos(radians(self.get_angel())) * Constants.ARM.motor_kg)
        else:
            self.motor_speed = abs(cos(radians(self.get_angel())) * Constants.ARM.motor_kg)

    def is_in(self):
        if not self.distance.get():
            self.lift.set_length(0)
            self.close()

    def is_opened(self):
        if self.open():
            return self.IS_OPENED
        else:
            return not self.IS_OPENED

    def angle(self):
        self.angel_motor.set_position(-0.25)


    def execute(self):
        self.angel_motor.set_control(self.voltage.with_position(self.target).with_slot(0))
