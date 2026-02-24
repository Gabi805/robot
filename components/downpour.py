from utils.double_solenoid_piston import DoubleSolenoidPiston
from wpilib import DigitalInput
from components.lift import Lift
from components.arm import Arm


class Downpour:
    L1: DoubleSolenoidPiston
    arm: Arm
    lift: Lift
    distance1: DigitalInput

    def __init__(self):
        pass

    def get_dist(self):
        return not self.distance1.get()

    def take_from_human(self):
        if self.get_dist():
            self.lift.set_length(60)
            self.arm.open()

    def open(self):
        self.L1.open()

    def close(self):
        self.L1.close()

    def execute(self):
         self.take_from_human()

