from math import pi
from wpimath.geometry import Rotation2d, Translation2d
from wpimath.kinematics import SwerveDrive4Kinematics
from wpimath.trajectory import TrapezoidProfileRadians
from utils.swerve_module_consts import SwerveModuleConstants
from rev import SparkBaseConfig


class Constants:
    class Swerve:
        stickDeadband = 0.1

        pigeonID = 42
        invertGyro = False  # Always ensure Gyro is CCW+ CW-

        # Drivetrain Constants #
        # trackWidth = 0.577
        # wheelBase = 0.577
        trackWidth = 0.58985
        wheelBase = 0.56985
        wheelDiameter = 4.0 * 0.0254
        wheelCircumference = wheelDiameter * pi
        driveBaseRadius = 0.408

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

        # Swerve Current Limiting #
        angleContinuousCurrentLimit = 20
        driveContinuousCurrentLimit = 40

        # Angle Motor PID Values #
        angleKP = 0.1  # 0.12669
        angleKI = 0.0
        angleKD = 0.0
        angleKFF = 0.0

        # Drive Motor PID Values #
        driveKP = 5.2781e-05  # 1.4458E-09  # 1.6985E-18
        driveKI = 0.0
        driveKD = 0.0
        driveKFF = 0.0

        # Theta PID Values
        thetaKP = 0.01
        thetaKI = 0.0
        thetaKD = 0.008

        # Drive Motor Characterization Values #
        driveKS = 0.66408  # 0.33947#0.41841 # 0.2191
        driveKV = 2.3251  # 2.7578 #2.9513 # 3.1035
        driveKA = 0.43706  # 0.65073 #0.65724#0.23998 # 0.26639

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
            driveMotorID = 6
            angleMotorID = 7

            canCoderID = 16
            angleOffset = Rotation2d.fromDegrees(
                -160.75
            )  # 110.303)#110.479)#201.918)#201.094)#20.479)#201.094) # 200.742)  # 198.633
            constants = SwerveModuleConstants(
                driveMotorID, angleMotorID, canCoderID, angleOffset
            )

        # Front Right Module - Module 1 #
        class Mod1:
            driveMotorID = 12
            angleMotorID = 3
            canCoderID = 4
            angleOffset = Rotation2d.fromDegrees(
                -127.7
            )  # 139.307)#229.340)#228.779)#48.428)#228.779) #235.283)  # 233.174
            constants = SwerveModuleConstants(
                driveMotorID, angleMotorID, canCoderID, angleOffset
            )

        # Front Left Module - Module 0 #
        class Mod0:
            driveMotorID = 5
            angleMotorID = 2
            canCoderID = 9
            angleOffset = Rotation2d.fromDegrees(
                -179.2
            )  # 102.217)#284.502)#279.668)#99.932)#278.350) #278.701)  # 281.250
            constants = SwerveModuleConstants(
                driveMotorID, angleMotorID, canCoderID, angleOffset
            )

        # Back Left Module - Module 2 #
        class Mod2:
            driveMotorID = 13
            angleMotorID = 14
            canCoderID = 11
            angleOffset = Rotation2d.fromDegrees(
                84.99
            )  # 171.650 )#173.584)#353.848)#174.287)#354.463)#356.396)  # 354.463
            constants = SwerveModuleConstants(
                driveMotorID, angleMotorID, canCoderID, angleOffset
            )

    class AutoConstants:
        kMaxSpeedMetersPerSecond = 4.6
        kMaxAccelerationMetersPerSecondSquared = 2.5
        kMaxAngularSpeedRadiansPerSecond = 3 * pi
        kMaxAngularSpeedRadiansPerSecondSquared = 3 * pi

        kPXController = 1.5
        kPYController = 2
        kPThetaController = 5

        # Constraint for the motion profiled robot angle controller #
        kThetaControllerConstraints = TrapezoidProfileRadians.Constraints(
            kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared
        )
        kControllerConstrains = (
            kMaxSpeedMetersPerSecond,
            kMaxAccelerationMetersPerSecondSquared,
        )

    class Lift:
        motor_id = 17
        limit_switch_id = 10
        mag_sensor_id = 0
        Tolerance = 4  # 10
        UP = 670
        up = 70
        up_l4 = 270

        # motor_ks = 0.2
        # motor_kv = 2.3
        # motor_ka = 0.1
        # motor_kp = 0  # 0.0051
        # motor_ki = 0
        # motor_kd = 0.01
        # motor_kg = 0.5
        # motor_cruise_velocity = 6
        # motor_acceleration = 10
        # motor_jerk = 100

        motor_kp = 0.0039  # 0.0047
        motor_ki = 0  # 0
        motor_kd = 0.00017  # 0.00015
        motor_kg = 0.074



    class ARM:

        # ID
        Angel_motor_id = 18
        claw_pistons_id = (5, 7)
        distance_id = 1
        encoder_id = 6
        # limit_switch_id = 1

        TOLERANCE = 1  # 6
        motor_ks = 0.2
        motor_kv = 2.3
        motor_ka = 0.1
        motor_kp = 0  # 0.0051
        motor_ki = 0
        motor_kd = 0.01
        motor_kg = 0.5
        motor_cruise_velocity = 6
        motor_acceleration = 10
        motor_jerk = 100


        l4_kp = 0.0017
        l4_ki = 0
        l4_kd = 0.000015


        TALON_OFFSET = 90
        encoder_offset = 0

        GEAR_RATIO = 1 / 18.37
        angle_l4 = -295
        angle_l3 = 52
        angle_l2 = 0

    class Downpour:
        L1_id = (15, 8)
        intake_id = 8
        intake_sol_id = (13, 3)
        distance1_id = 3

    class Climb:
        climb_motor_id = 1
        limit_switch_id = 5
        balance_sol_id = (2, 6)
