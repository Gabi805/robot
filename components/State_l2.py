from magicbot import StateMachine, state
from consts import Constants
from components.lift import Lift
from components.arm import Arm


class StateMachineL2(StateMachine):
    lift: Lift
    arm: Arm

    def __init__(self):
        self.has_finished = False

    def put_l2(self):
        self.engage()

    @state(first=True)
    def up_l2(self):
        self.lift.set_length(80)
        if abs(Constants.Lift.up - self.lift.get_length()) <= Constants.Lift.Tolerance:
            self.next_state_now("angle")

    @state()
    def up_angle(self):
        self.arm.set_angle(Constants.ARM.angle_l2)
        if (
            abs(Constants.ARM.angle_l2 - self.arm.get_angel())
            <= Constants.ARM.TOLERANCE
        ):
            self.next_state_now("put")

    @state()
    def put(self):
        self.lift.set_length(10)
        self.arm.set_angle(Constants.ARM.angle_l2)


