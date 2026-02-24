from rev import SparkMax
from consts.consts import Constants
from wpilib import DutyCycleEncoder , DigitalInput

class Intake:
    intake_motor: SparkMax
    opening_motor: SparkMax


    def __init__(self):
        self.intake_speed = 0
        self.opening_speed = 0

    def intake(self):
        self.intake_speed = Constants.Intake.intake_speed

    def outtake(self):
        self.intake_speed = -Constants.Intake.intake_speed

    def execute(self):
        self.intake_motor.set(self.intake_speed)
        self.opening_motor.set(self.opening_speed)
        self.intake_speed = 0
        self.opening_speed = 0
