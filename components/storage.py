from rev import SparkMax , SparkMaxConfig , SparkBaseConfig
from consts.consts import Constants


class Storage:
    passer_motor: SparkMax


    def __init__(self):
        self.passer_speed: int = 0

    def pass_shooter(self):
        self.passer_speed = Constants.Storage.passer_speed

    def pull(self):
        self.passer_speed = -Constants.Storage.passer_speed

    def execute(self):
        self.passer_motor.set(-1)
        self.passer_speed = 0
