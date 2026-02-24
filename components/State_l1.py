from magicbot import StateMachine, state, timed_state
from consts import Constants
from components.lift import Lift
from components.arm import Arm
from components.downpour import Downpour


class StateMachineL1(StateMachine):
    lift: Lift
    arm: Arm
    downpour: Downpour

    def __init__(self):
        self.has_finished = False

    def put_l1(self):
        self.engage()

    @state(first=True)
    def open(self):
        self.arm.open()
        self.next_state_now("wait")

    @timed_state(duration=0.5, next_state="lift")
    def wait(self):
        self.lift.set_length(80)

    @state()
    def lift_up(self):
        self.lift.set_length(80)
        if abs(Constants.Lift.up - self.lift.get_length()) <= Constants.Lift.Tolerance:
            self.next_state_now("angle")

    @state()
    def up_angle(self):
        self.arm.set_angle(Constants.ARM.angle_l2)
        if abs(-2 - self.arm.get_angel()) <= Constants.ARM.TOLERANCE:
            self.next_state_now("put")

    @state()
    def put(self):
        self.downpour.open()


