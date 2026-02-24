from wpimath.geometry import Rotation2d, Translation2d
from wpimath.kinematics import ChassisSpeeds, SwerveModuleState
from math import hypot, pi, atan2, cos, sin


class CustomKinematics:
    def __init__(
        self,
        mod0: Translation2d,
        mod1: Translation2d,
        mod2: Translation2d,
        mod3: Translation2d,
    ):
        self.numModules = 4
        self.modules = [mod0, mod1, mod2, mod3]
        self.prevCoR = Translation2d()
        self.moduleDistances = []
        self.rotationVectorAngles = []

        for mod in self.modules:
            self.moduleDistances.append(hypot(mod.x, mod.y))
            self.rotationVectorAngles.append(pi - atan2(mod.x, mod.y))

    def toSwerveModuleStates(
        self,
        chassisSpeeds: ChassisSpeeds,
        centerOfRotationMeters: Translation2d = Translation2d(),
    ):
        if centerOfRotationMeters != self.prevCoR:
            self.moduleDistances[0] = hypot(
                self.modules[0].x - centerOfRotationMeters.x,
                self.modules[0].y - centerOfRotationMeters.y,
            )
            self.rotationVectorAngles[0] = pi - atan2(
                self.modules[0].x - centerOfRotationMeters.x,
                self.modules[0].y - centerOfRotationMeters.y,
            )

            self.moduleDistances[1] = hypot(
                self.modules[1].x - centerOfRotationMeters.x,
                self.modules[1].y - centerOfRotationMeters.y,
            )
            self.rotationVectorAngles[1] = pi - atan2(
                self.modules[1].x - centerOfRotationMeters.x,
                self.modules[1].y - centerOfRotationMeters.y,
            )
            self.moduleDistances[2] = hypot(
                self.modules[2].x - centerOfRotationMeters.x,
                self.modules[2].y - centerOfRotationMeters.y,
            )
            self.rotationVectorAngles[2] = pi - atan2(
                self.modules[2].x - centerOfRotationMeters.x,
                self.modules[2].y - centerOfRotationMeters.y,
            )
            self.moduleDistances[3] = hypot(
                self.modules[3].x - centerOfRotationMeters.x,
                self.modules[3].y - centerOfRotationMeters.y,
            )
            self.rotationVectorAngles[3] = pi - atan2(
                self.modules[3].x - centerOfRotationMeters.x,
                self.modules[3].y - centerOfRotationMeters.y,
            )

            self.prevCoR = centerOfRotationMeters

        swerveModuleStates = []

        x = (
            chassisSpeeds.omega
            * self.moduleDistances[0]
            * cos(self.rotationVectorAngles[0])
            + chassisSpeeds.vx
        )
        y = (
            chassisSpeeds.omega
            * self.moduleDistances[0]
            * sin(self.rotationVectorAngles[0])
            + chassisSpeeds.vy
        )
        swerveModuleStates.append(SwerveModuleState(hypot(x, y), Rotation2d(x, y)))
        x = (
            chassisSpeeds.omega
            * self.moduleDistances[1]
            * cos(self.rotationVectorAngles[1])
            + chassisSpeeds.vx
        )
        y = (
            chassisSpeeds.omega
            * self.moduleDistances[1]
            * sin(self.rotationVectorAngles[1])
            + chassisSpeeds.vy
        )
        swerveModuleStates.append(SwerveModuleState(hypot(x, y), Rotation2d(x, y)))
        x = (
            chassisSpeeds.omega
            * self.moduleDistances[2]
            * cos(self.rotationVectorAngles[2])
            + chassisSpeeds.vx
        )
        y = (
            chassisSpeeds.omega
            * self.moduleDistances[2]
            * sin(self.rotationVectorAngles[2])
            + chassisSpeeds.vy
        )
        swerveModuleStates.append(SwerveModuleState(hypot(x, y), Rotation2d(x, y)))
        x = (
            chassisSpeeds.omega
            * self.moduleDistances[3]
            * cos(self.rotationVectorAngles[3])
            + chassisSpeeds.vx
        )
        y = (
            chassisSpeeds.omega
            * self.moduleDistances[3]
            * sin(self.rotationVectorAngles[3])
            + chassisSpeeds.vy
        )
        swerveModuleStates.append(SwerveModuleState(hypot(x, y), Rotation2d(x, y)))

        return swerveModuleStates
