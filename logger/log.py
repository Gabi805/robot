
from components.swerve import Swerve
from components.arm import Arm
from components.lift import Lift
from wpilib import DataLogManager
from wpilib import SmartDashboard , DriverStation
from components.climb import Climb
from components.limelight import Vision
from components.downpour import Downpour
from wpimath.geometry import Pose3d , Pose2d
from wpimath.kinematics import SwerveModuleState
from ntcore import NetworkTableInstance



class Log:
    swerve: Swerve
    arm: Arm
    lift : Lift
    climb: Climb
    vision: Vision
    downpour: Downpour


    def __init__(self):
        self.bot_pose3d_publisher = NetworkTableInstance.getDefault().getStructTopic("MyPose_3d", Pose3d).publish()
        self.swerve_module_publisher = NetworkTableInstance.getDefault().getStructArrayTopic("MyState", SwerveModuleState).publish()
        self.bot_pose2d_publisher = NetworkTableInstance.getDefault().getStructTopic("MyPose", Pose2d).publish()


    def swerve_logs(self):
        self.bot_pose3d_publisher.set(self.vision.get_pose3d())
        self.swerve_module_publisher.set(self.swerve.get_states())
        self.bot_pose2d_publisher.set(self.vision.get_pose2d())


    def start_bot_log(self):
        if DriverStation.isEnabled():
            DataLogManager.start(DataLogManager.getLog())



    def dashboard_logs(self):
        SmartDashboard.putNumber("Arm Angle ", self.arm.get_angel())
        SmartDashboard.putNumber("tag area", self.vision.get_target_area())
        SmartDashboard.putBoolean("Coral in Intake ", self.arm.distance.get())
        SmartDashboard.putBoolean("Coral in arm ", self.downpour.distance1.get())
        SmartDashboard.putNumber("Lift", self.lift.get_length())
        SmartDashboard.putBoolean("Lift's sensor", self.lift.mag_sensor.get())
        SmartDashboard.putNumber(
            "Battery ", DriverStation.getBatteryVoltage()
        )
        SmartDashboard.putNumber(
            "Lift's Motor Current", self.lift.motor.get_supply_current().value
        )
        SmartDashboard.putNumber("Lift's Motor Voltage" ,
                                 self.lift.motor.get_supply_voltage().value)


        SmartDashboard.putNumber("Lift Motor Temp" , self.lift.motor.get_device_temp().value)
        SmartDashboard.putNumber(
            "Arm's Motor Current", self.arm.angel_motor.get_stator_current().value
        )
        SmartDashboard.putNumber(
            "Mach Time", DriverStation.getMatchTime()
        )
        SmartDashboard.putBoolean("Climb sensor", self.climb.docked())
        SmartDashboard.putNumber("Get Volt Climb Motor" ,
                                 self.climb.climb_motor.getBusVoltage())
        SmartDashboard.putNumber("Climb Motor temp" ,
                                 self.climb.climb_motor.getMotorTemperature())

    def end_bot_log(self):
        if DriverStation.isEnabled():
            DataLogManager.stop()


    def execute(self):
        pass

