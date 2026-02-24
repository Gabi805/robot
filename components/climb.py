from rev import SparkMax
from wpilib import DigitalInput
from utils.double_solenoid_piston import DoubleSolenoidPiston


class Climb:
    climb_motor: SparkMax
    limit_switch: DigitalInput
    balance: DoubleSolenoidPiston

    MOTOR_SPEED = -1

    def __init__(self):
        self.speed_in = 0

    def climb(self):
        self.speed_in = self.MOTOR_SPEED

    def go_down(self):
        self.speed_in = -self.MOTOR_SPEED

    def docked(self):
        return self.limit_switch.get()

    def has_climbed(self):
        if self.docked():
            self.climb()
        else:
            self.speed_in = -0.04

    def execute(self):
        self.climb_motor.set(self.speed_in)
        self.speed_in = 0