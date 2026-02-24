from magicbot import MagicRobot
from components.limelight import Vision
from utils.limelight_helpers import LimelightHelpers
import ntcore
from rev import SparkMax , ResetMode , PersistMode
from wpimath import applyDeadband
from wpimath.geometry import Translation2d
from consts.consts import Constants
from components.swerve import Swerve
from components.swerve_module import SwerveModule
import wpilib
from phoenix6.hardware import TalonFX
from phoenix6.signals import NeutralModeValue , MotorAlignmentValue
from phoenix6.controls import Follower
from wpilib import DigitalInput , DutyCycleEncoder
from autonomous.auto_align import AutoAlign
from logger.log import Log
from components.shooter import Shooter
from components.intake import Intake
from components.storage import Storage
from autonomous.holonomic_follower import HolonomicFollower
from autonomous.traj_gen import TrajGen

class MyRobot(MagicRobot):
    swerve: Swerve
    vision: Vision
    limelight_helpers: LimelightHelpers
    auto_align: AutoAlign
    log: Log
    shooter: Shooter
    intake: Intake
    storage: Storage

    #AUTO
    holonomic_follower: HolonomicFollower
    traj_gen: TrajGen
    #STATE

    def createObjects(self) -> None:
        self.ntint = ntcore.NetworkTableInstance.getDefault()
        self.ntint.startClient4("")
        self.ntint.setServerTeam(5654)
        self.ntint.startDSClient()

        # SWERVE
        self.module0 = SwerveModule(0, Constants.Swerve.Mod0.constants)
        self.module1 = SwerveModule(1, Constants.Swerve.Mod1.constants)
        self.module2 = SwerveModule(2, Constants.Swerve.Mod2.constants)
        self.module3 = SwerveModule(3, Constants.Swerve.Mod3.constants)


        #INTAKE
        self.intake_intake_motor = SparkMax(Constants.Intake.intake_id, SparkMax.MotorType.kBrushless)
        self.intake_opening_motor = SparkMax(Constants.Intake.open_id, SparkMax.MotorType.kBrushless)

        #SHOOTER
        self.shooter_master_motor = TalonFX(Constants.Shooter.master_motor_id)
        self.shooter_master_motor.setNeutralMode(NeutralModeValue.COAST)
        self.shooter_slave_motor = TalonFX(Constants.Shooter.slave_motor_id)
        self.shooter_slave_motor.setNeutralMode(NeutralModeValue.COAST)
        self.shooter_slave_motor.set_control(Follower(Constants.Shooter.master_motor_id, MotorAlignmentValue.ALIGNED))

        #STORAGE
        self.storage_passer_motor = SparkMax(Constants.Storage.passer_motor_id, SparkMax.MotorType.kBrushless)


        self.driving_controller = wpilib.PS5Controller(0)
        self.mech_controller = wpilib.PS5Controller(1)

    def disabledPeriodic(self):
        pass

    def teleopInit(self) -> None:
        self.module0.reset_to_absolute()
        self.module1.reset_to_absolute()
        self.module2.reset_to_absolute()
        self.module3.reset_to_absolute()

    def teleopPeriodic(self):
        # Swerve #
        translation_val = applyDeadband(
            0.5 * (-self.driving_controller.getLeftY()) ** 3
            + 0.5 * (-self.driving_controller.getLeftY()),
            Constants.Swerve.stickDeadband,
        )

        strafe_val = applyDeadband(
            0.5 * (-self.driving_controller.getLeftX()) ** 3
            + 0.5 * (-self.driving_controller.getLeftX()),
            Constants.Swerve.stickDeadband,
        )
        rotation_val = applyDeadband(
            -self.driving_controller.getRightX(), Constants.Swerve.stickDeadband
        )
        mod = 0.7

        if self.driving_controller.getR1Button():
            mod = 0.2

        if self.driving_controller.getCircleButtonPressed():
            self.auto_align.is_driving = False
            self.auto_align.locked_x = self.swerve.get_pose().x
            self.auto_align.locked_y = self.swerve.get_pose().y

        elif self.driving_controller.getCircleButton():
            self.auto_align.start_drive_to(
                0,
                strafe_val * Constants.Swerve.maxSpeed * mod,
            )
            if self.auto_align.theta_controller.atSetpoint():
                self.auto_align.reset_theta_controller()


        elif self.driving_controller.getCircleButtonReleased():
            self.auto_align.reset_all_controllers()

        else:
            self.auto_align.is_driving = True
            self.swerve.drive(
                Translation2d(translation_val, strafe_val)
                * Constants.Swerve.maxSpeed
                * mod,
                rotation_val**Constants.Swerve.angularVelocityScale
                * Constants.Swerve.maxAngularVelocityTele,
                True,
            )

        if self.driving_controller.getL1ButtonPressed():
            self.swerve.zero_gyro()

        if self.driving_controller.getL2ButtonPressed():
            self.module0.reset_to_absolute()
            self.module1.reset_to_absolute()
            self.module2.reset_to_absolute()
            self.module3.reset_to_absolute()

if __name__ == "__main__":
    wpilib.run(MyRobot)
