from magicbot import StateMachine, state
from consts import Constants
from components.lift import Lift
from components.arm import Arm


class StateMachineL4(StateMachine):
    lift: Lift
    arm: Arm

    def __init__(self):
        self.has_finished = False

    def put_l4(self):
        self.engage()

    @state(first=True)
    def up_lift(self):
        self.lift.set_length(675)
        if (
            abs(Constants.Lift.Tolerance - self.lift.get_length())
            >= Constants.Lift.up_l4
        ):
            self.next_state_now("up_angle")

    @state()
    def up_angle(self):
        self.arm.set_l4_angle(Constants.ARM.angle_l4)
        self.lift.set_length(675)

