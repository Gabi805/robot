from wpilib import Solenoid


class SingleSolenoidPiston:
    solenoid: Solenoid

    CLOSED = False

    def __init__(self):
        self.value = self.CLOSED

    def change_mode(self):
        self.value = not self.value

    def open(self):
        self.value = not self.CLOSED

    def is_closed(self):
        return self.value == self.CLOSED

    def execute(self):
        self.solenoid.set(self.value)
        self.value = self.CLOSED
