from magicbot import StateMachine, state
from consts import Constants
from components.lift import Lift
from components.arm import Arm


class StateMachineL3(StateMachine):
    lift: Lift
    arm: Arm

    def __init__(self):
        self.has_finished = False

    def put_l3(self):
        self.engage()

    @state(first=True)
    def up_l3(self):
        self.lift.set_length(80)
        if abs(Constants.Lift.up - self.lift.get_length()) <= Constants.Lift.Tolerance:
            self.next_state_now("up")

    @state()
    def up_angle(self):
        self.lift.set_length(80)
        self.arm.set_angle(52)
