from utils.double_solenoid_piston import DoubleSolenoidPiston
from rev import SparkMax


class Intake:

    motor: SparkMax
    piston: DoubleSolenoidPiston

    out_speed = -0.5

    def __init__(self):
        self.motor_speed = 0

    def release(self):
        self.motor_speed = self.out_speed

    def intake(self):
        self.motor_speed = -self.out_speed

    def has_caught(self):
        self.motor_speed = 0.1

    def open(self):
        self.piston.open()

    def close(self):
        self.piston.close()

    def change_mode(self):
        self.piston.change_mode()

    def execute(self):
        self.motor.set(self.motor_speed)
        self.motor_speed = 0
