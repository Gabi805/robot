
import math
from math import pi, radians
from wpimath.geometry import Rotation2d, Translation2d
from wpimath.kinematics import SwerveDrive4Kinematics
from wpimath.trajectory import TrapezoidProfileRadians
from utils.swerve_module_consts import SwerveModuleConstants
from rev import SparkBaseConfig

class Constants:
    class Swerve:
        stickDeadband = 0.1

        pigeonID = 18
        invertGyro = False  # Always ensure Gyro is CCW+ CW-

        # Drivetrain Constants #
        # trackWidth = 0.577
        # wheelBase = 0.577
        trackWidth = 0.593
        wheelBase = 0.593
        wheelDiameter = 0.0502 * 2
        wheelCircumference = wheelDiameter * pi
        driveBaseRadius = math.sqrt((wheelBase / 2) ** 2 + (trackWidth / 2) ** 2)

        openLoopRamp = 0.25
        closedLoopRamp = 0.0

        driveGearRatio = 6.75 / 1.0
        angleGearRatio = 12.8 / 1.0

        mod0 = Translation2d(wheelBase / 2.0, trackWidth / 2.0)  # fl
        mod1 = Translation2d(wheelBase / 2.0, -trackWidth / 2.0)  # fr
        mod2 = Translation2d(-wheelBase / 2.0, trackWidth / 2.0)  # bl
        mod3 = Translation2d(-wheelBase / 2.0, -trackWidth / 2.0)  # br

        oldSwerveKinematics = SwerveDrive4Kinematics(mod0, mod1, mod2, mod3)

        # Swerve Voltage Compensation #
        voltageComp = 12.0

        angleContinuousCurrentLimit = 20
        driveContinuousCurrentLimit = 40

        # Angle Motor PID Values #
        angleKP = 0.1  # 0.12669
        angleKI = 0.0
        angleKD = 0.0
        angleKFF = 0.0

        # Drive Motor PID Values #
        driveKP = 0.00014575  # 1.4458E-09  # 1.6985E-18
        driveKI = 0.0
        driveKD = 0.0
        driveKFF = 0.0

        # Theta PID Values
        thetaKP = 0.01
        thetaKI = 0.0
        thetaKD = 0.008

        # Drive Motor Characterization Values #
        driveKS = 0.3734  # 0.33947#0.41841 # 0.2191
        driveKV = 2.5731  # 2.7578 #2.9513 # 3.1035
        driveKA = 0.1671 # 0.65073 #0.65724#0.23998 # 0.26639

        # Angle Motor Characterization Values #
        angleKS = 0.28394
        angleKV = 0.0044533
        angleKA = 0.00020852

        # Drive Motor Conversion Factors #
        driveConversionPositionFactor = (wheelDiameter * pi) / driveGearRatio
        driveConversionVelocityFactor = driveConversionPositionFactor / 60.0
        angleConversionFactor = 360.0 / angleGearRatio

        # Swerve Profiling Values #
        maxSpeed = 4.6
        maxAngularVelocity = 12

        maxAngularVelocityTele = 2.5 * pi
        angularVelocityScale = 3

        # Neutral Modes #
        angleNeutralMode = SparkBaseConfig.IdleMode.kBrake
        driveNeutralMode = SparkBaseConfig.IdleMode.kBrake

        # Motor Inverts ##
        driveInvert = False
        angleInvert = False

        # Angle Encoder Invert #
        canCoderInvert = False

        # Module Specific Constants  #

        # Back Right Module - Module 3 #
        class Mod3:
            driveMotorID = 8
            angleMotorID = 7

            canCoderID = 14
            angleOffset = Rotation2d.fromDegrees(
                0.498779 * 360 + 180
            )  # 110.303)#110.479)#201.918)#201.094)#20.479)#201.094) # 200.742)  # 198.633
            constants = SwerveModuleConstants(
                driveMotorID, angleMotorID, canCoderID, angleOffset
            )

        # Front Right Module - Module 1 #
        class Mod1:
            driveMotorID = 2
            angleMotorID = 1
            canCoderID = 11
            angleOffset = Rotation2d.fromDegrees(
                0.148193 * 360 + 180
            )  # 139.307)#229.340)#228.779)#48.428)#228.779) #235.283)  # 233.174
            constants = SwerveModuleConstants(
                driveMotorID, angleMotorID, canCoderID, angleOffset
            )

        # Front Left Module - Module 0 #
        class Mod0:
            driveMotorID = 4
            angleMotorID = 3
            canCoderID = 12
            angleOffset = Rotation2d.fromDegrees(
                0.484863 * 360
            )  # 102.217)#284.502)#279.668)#99.932)#278.350) #278.701)  # 281.250
            constants = SwerveModuleConstants(
                driveMotorID, angleMotorID, canCoderID, angleOffset
            )

        # Back Left Module - Module 2 #
        class Mod2:
            driveMotorID = 6
            angleMotorID = 5
            canCoderID = 13
            angleOffset = Rotation2d.fromDegrees(
                -0.192871 * 360 + 180
            )  # 171.650 )#173.584)#353.848)#174.287)#354.463)#356.396)  # 354.463
            constants = SwerveModuleConstants(
                driveMotorID, angleMotorID, canCoderID, angleOffset
            )

    class AutoConstants:
        kMaxSpeedMetersPerSecond = 4.6
        kMaxAccelerationMetersPerSecondSquared = 2.5
        kMaxAngularSpeedRadiansPerSecond = 3 * pi
        kMaxAngularSpeedRadiansPerSecondSquared = 3 * pi

        kPXController = 0.9
        kPYController = 2.0
        kPThetaController = 5.0

        # Constraint for the motion profiled robot angle controller #
        kThetaControllerConstraints = TrapezoidProfileRadians.Constraints(
            kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared
        )
        kControllerConstrains = (
            kMaxSpeedMetersPerSecond,
            kMaxAccelerationMetersPerSecondSquared,
        )

    class AutoAlign:
        kp_x: float = 5.0
        ki_x: float= 0.0
        kd_x: float = 0.0
        tolerance_x: float = 0.05

        kp_y: float = 2.0
        ki_y: float = 0.0
        kd_y: float = 0.0
        tolerance_y: float = 0.035

        kp_theata: float = 5.0
        ki_theata: float = 0.0
        kd_theata: float = 0.0
        tolerance_theata: float = radians(2)

    class Vision:
        ll_left_name: str = "limelight"
        ll_right_name: str = "limelight-second"

        min_target_area: float = 0.3
        std_dev_left: float = 0.3
        std_dev_right: float = 2.4

    class Storage:
        passer_motor_id: int = 9

        passer_speed: int = 0.05

    class Intake:
        intake_id: int = 17
        open_id: int = 10

        gear_ratio : float = 18/44
        open_speed: float = 0.2
        intake_speed: float = 0.5

        tolerance: int = 1
        open_angle: int = 40
        close_angle: int = 120

    class Shooter:
        master_motor_id: int = 15
        slave_motor_id: int = 16
        motorNeutralMode = SparkBaseConfig.IdleMode.kCoast

        ks: float = 0.0
        kv: float = 0.0
        ka: float = 0.0

        kp: float = 0.0
        ki: float = 0.0
        kd: float = 0.0
        kf: float = 0.0

        acceleration: float = 0.0
        jerk: float = 0.0

        gear_ratio: float = 0.0

        shoot_speed: float = 0.5

        TOLERANCE: float = 0.0
