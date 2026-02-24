from magicbot import MagicRobot
from phoenix6.hardware import TalonFX
from components.limelight import Vision
from rev import SparkMax
from components.lift import Lift
from components.arm import Arm
from components.downpour import Downpour
from components.climb import Climb
from utils.double_solenoid_piston import DoubleSolenoidPiston
from components.algae_intake import Intake
from wpimath.controller import PIDController
from components.State_l4 import StateMachineL4
from components.State_l2 import StateMachineL2
from components.State_l3 import StateMachineL3
from components.State_l1 import StateMachineL1
from components.auto_drive import AutoAlign
from components.limelight_helpers import LimelightHelpers
from components.intake_state import IntakeState
import wpilib.shuffleboard
import ntcore
from wpilib import DigitalInput, DutyCycleEncoder
from wpimath import applyDeadband
from wpimath.geometry import Translation2d
from consts import Constants
from components.swerve import Swerve
from components.swerve_module import SwerveModule
from autonomous.traj_gen import Traj_gen
from autonomous.Holonomic_follower import HolonomicFollower
import wpilib
from phoenix6.signals import NeutralModeValue


class MyRobot(MagicRobot):
    lift: Lift
    swerve: Swerve
    arm: Arm
    downpour: Downpour
    arm_claw: DoubleSolenoidPiston
    piston: DoubleSolenoidPiston
    L1: DoubleSolenoidPiston
    balance: DoubleSolenoidPiston
    intake: Intake
    climb: Climb
    auto_align: AutoAlign
    intake_state: IntakeState
    vision: Vision
    limelight_helpers: LimelightHelpers
    holonomic_follower: HolonomicFollower
    traj_gen: Traj_gen


    state_l4: StateMachineL4
    state_l2: StateMachineL2
    state_l3: StateMachineL3
    state_l1: StateMachineL1

    def createObjects(self) -> None:
        self.ntint = ntcore.NetworkTableInstance.getDefault()
        self.ntint.startClient4("")
        self.ntint.setServerTeam(5654)
        self.ntint.startDSClient()

        #SWERVE
        self.swerve_module0 = SwerveModule(0, Constants.Swerve.Mod0.constants)
        self.swerve_module1 = SwerveModule(1, Constants.Swerve.Mod1.constants)
        self.swerve_module2 = SwerveModule(2, Constants.Swerve.Mod2.constants)
        self.swerve_module3 = SwerveModule(3, Constants.Swerve.Mod3.constants)

        self.phub = wpilib.PneumaticHub()

        #LIFt
        self.lift_motor = TalonFX(Constants.Lift.motor_id)
        self.lift_motor.setNeutralMode(NeutralModeValue.BRAKE)
        self.lift_limit_switch = DigitalInput(Constants.Lift.limit_switch_id)
        self.lift_mag_sensor = DigitalInput(Constants.Lift.mag_sensor_id)
        self.lift_controller = PIDController(Constants.Lift.motor_kp, Constants.Lift.motor_ki, Constants.Lift.motor_kd)


        #Climb
        self.climb_climb_motor = SparkMax(Constants.Climb.climb_motor_id, SparkMax.MotorType.kBrushless)
        self.climb_limit_switch = DigitalInput(Constants.Climb.limit_switch_id)
        self.balance_solenoid = self.phub.makeDoubleSolenoid(*Constants.Climb.balance_sol_id)


        #ARM
        self.arm_angel_motor = TalonFX(Constants.ARM.Angel_motor_id)
        self.arm_angel_motor.setNeutralMode(NeutralModeValue.BRAKE)
        self.arm_distance = DigitalInput(Constants.ARM.distance_id)
        self.arm_abs_encoder = DutyCycleEncoder(Constants.ARM.encoder_id)
        self.arm_controller = PIDController(Constants.ARM.motor_kp, Constants.ARM.motor_ki, Constants.ARM.motor_kd)
        self.controller = PIDController(Constants.ARM.l4_kp, Constants.ARM.l4_ki, Constants.ARM.l4_kd)
        self.arm_claw_solenoid = self.phub.makeDoubleSolenoid(*Constants.ARM.claw_pistons_id)

        self.L1_solenoid = self.phub.makeDoubleSolenoid(*Constants.Downpour.L1_id)
        self.intake_motor = SparkMax(Constants.Downpour.intake_id, SparkMax.MotorType.kBrushless)
        self.piston_solenoid = self.phub.makeDoubleSolenoid(*Constants.Downpour.intake_sol_id)
        self.downpour_distance1 = DigitalInput(Constants.Downpour.distance1_id)



        self.driving_controller = wpilib.PS5Controller(0)
        self.mech_controller = wpilib.PS5Controller(1)



    def teleopInit(self) -> None:
        self.swerve_module0.reset_to_absolute()
        self.swerve_module1.reset_to_absolute()
        self.swerve_module2.reset_to_absolute()
        self.swerve_module3.reset_to_absolute()




    def teleopPeriodic(self):
        # Swerve #
        translationVal = applyDeadband(
             0.5 * (-self.driving_controller.getLeftY()) ** 3 + 0.5 * (-self.driving_controller.getLeftY()), Constants.Swerve.stickDeadband
        )

        strafeVal = applyDeadband(
           0.5 * (-self.driving_controller.getLeftX()) ** 3 + 0.5 * (-self.driving_controller.getLeftX()), Constants.Swerve.stickDeadband
        )
        rotationVal = applyDeadband(
            -self.driving_controller.getRightX(), Constants.Swerve.stickDeadband
        )
        mod = 0.8

        if self.driving_controller.getR1Button():
            mod = 0.2

        if -0.1 <= self.driving_controller.getLeftX() >= 0.1 or -0.1 <= self.driving_controller.getLeftY() >= 0.1:
            self.auto_align.is_driving = True
        else:
            self.auto_align.is_driving = False


        if self.driving_controller.getCircleButton():
             self.auto_align.start_drive_to(translationVal * Constants.Swerve.maxSpeed * mod, True)

        elif self.driving_controller.getSquareButton():
             self.auto_align.start_drive_to(translationVal * Constants.Swerve.maxSpeed * mod, False)

        elif self.driving_controller.getSquareButtonReleased() or self.driving_controller.getCircleButtonReleased():
            self.auto_align.reset()

        else:
            self.swerve.drive(
                Translation2d(translationVal, strafeVal) * Constants.Swerve.maxSpeed * mod,
                rotationVal ** Constants.Swerve.angularVelocityScale
                * Constants.Swerve.maxAngularVelocityTele,
                True,
            )


        if self.driving_controller.getL1ButtonPressed():
            self.swerve.zero_gyro()

        if self.driving_controller.getL2ButtonPressed():
            self.swerve_module0.reset_to_absolute()
            self.swerve_module1.reset_to_absolute()
            self.swerve_module2.reset_to_absolute()
            self.swerve_module3.reset_to_absolute()

        if self.driving_controller.getR2ButtonPressed():
            self.arm.change_claw()

        if self.mech_controller.getR2ButtonPressed():
            self.arm.change_claw()
        elif self.mech_controller.getCircleButton():
            self.state_l4.put_l4()
            if self.mech_controller.getL2Button():
                self.arm.set_angle(-304)
            if self.mech_controller.getL1Button():
                self.arm.set_angle(-286)
            if self.mech_controller.getL2ButtonReleased() or self.mech_controller.getL1ButtonReleased():
                self.arm.set_angle(Constants.ARM.angle_l4)
        elif self.mech_controller.getCrossButton():
           self.arm.open()
           self.lift.set_length(80)
           if abs(70 - self.lift.get_length()) <= Constants.Lift.Tolerance:
               self.arm.set_angle(Constants.ARM.angle_l2)
               self.downpour.open()
        elif self.mech_controller.getTriangleButton():
            self.state_l3.put_l3()
            if self.mech_controller.getL2Button():
                self.arm.set_angle(62)
            if self.mech_controller.getL1Button():
                self.arm.set_angle(42)
            if self.mech_controller.getL2ButtonReleased() or self.mech_controller.getL1ButtonReleased():
                self.arm.set_angle(Constants.ARM.angle_l3)
        elif self.mech_controller.getSquareButton():
            self.state_l2.put_l2()
            if self.mech_controller.getL2Button():
                self.arm.set_angle(9)
            if self.mech_controller.getL1Button():
                self.arm.set_angle(-9)
                if self.mech_controller.getL2ButtonReleased() or self.mech_controller.getL1ButtonReleased():
                    self.arm.set_angle(Constants.ARM.angle_l2)
        elif self.mech_controller.getSquareButtonReleased():
            self.lift.set_length(80)
        elif self.mech_controller.getL2Button():
            self.arm.angle()
        elif self.mech_controller.getL1Button():
           self.intake.intake()
           self.intake.open()
        elif self.mech_controller.getLeftY() < -0.1:
            self.climb.go_down()
        elif self.mech_controller.getLeftY() > 0.1:
            self.climb.has_climbed()
        elif self.mech_controller.getR1Button():
            self.intake.open()
        elif self.mech_controller.getL1Button() and self.mech_controller.getL2Button():
            self.arm.angle()
        elif self.mech_controller.getPOV() == 0:
             self.lift.set_length(100)
        elif self.mech_controller.getPOV() == 90:
            self.intake.has_caught()
            self.intake.close()
        elif self.mech_controller.getPOV() == 180:
            self.lift.set_length(470)
            self.arm.set_angle(Constants.ARM.angle_l2)
            if abs(self.lift.get_length() - Constants.Lift.Tolerance) >= 430:
                self.arm.close()
            else:
                self.arm.open()
        elif self.mech_controller.getPOV() == 270:
            self.lift.lower_lift()
            if self.lift.mag_sensor.get():
                self.lift.speed = 0

        else:
            self.downpour.close()
            self.arm.zero_angle()
            self.intake.close()
            self.intake_state.intake_start()





if __name__ == "__main__":
    wpilib.run(MyRobot)