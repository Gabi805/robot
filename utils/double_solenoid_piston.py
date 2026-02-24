from wpilib import DoubleSolenoid


class DoubleSolenoidPiston:
    solenoid: DoubleSolenoid

    CLOSED = DoubleSolenoid.Value.kForward

    def __init__(self):
        self.should_change_mode = False

    def is_closed(self):
        return self.solenoid.get() == self.CLOSED

    def open(self):
        if self.is_closed():
            self.solenoid.toggle()

    def close(self):
        if not self.is_closed():
            self.solenoid.toggle()

    def change_mode(self):
        self.should_change_mode = True

    def execute(self):
        if self.solenoid.get() == DoubleSolenoid.Value.kOff:
            self.solenoid.set(self.CLOSED)

        if self.should_change_mode:
            self.solenoid.toggle()
            self.should_change_mode = False
