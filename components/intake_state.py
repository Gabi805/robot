from magicbot import StateMachine, state, timed_state
from components.lift import Lift
from components.arm import Arm
from components.downpour import Downpour


class IntakeState(StateMachine):
    lift: Lift
    arm: Arm
    downpour: Downpour

    def __init__(self):
        self.has_finished = False
        self.has_seen = False

    def intake_start(self):
        self.engage()

    @state(first=True)
    def intake_coral(self):
        if self.downpour.get_dist():
            self.lift.set_length(80)
            self.arm.open()
            self.has_seen = True
            self.next_state_now("is_in")

    @timed_state(duration=1.4, next_state="intake")
    def is_in(self):
        if not self.downpour.get_dist():
            self.has_seen = False

    @timed_state(duration=1, next_state="done_state")
    def intake(self):
        if not self.arm.distance.get() and not self.has_seen:
            self.arm.is_in()

    @state()
    def done_state(self):
        self.has_finished = True
        self.done()
