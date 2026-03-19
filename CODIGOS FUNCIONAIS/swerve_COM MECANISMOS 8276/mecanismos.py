
from phoenix5 import WPI_TalonSRX, ControlMode

# ids
SHOOTER_ID = 9
INTAKE_ARM_LEFT_ID = 10
INTAKE_ARM_RIGHT_ID = 11
INTAKE_ROLLER_ID = 12
INDEXER_ID = 13

class Shooter:
    def __init__(self, id=SHOOTER_ID):
        self.motor = WPI_TalonSRX(id)
        # garante parado
        self.motor.set(ControlMode.PercentOutput, 0.0)

    def set_percent(self, pct):
        """pct entre -1.0 e 1.0"""
        self.motor.set(ControlMode.PercentOutput, pct)

    def stop(self):
        self.motor.set(ControlMode.PercentOutput, 0.0)

class Intake:
    def __init__(self, arm_left=INTAKE_ARM_LEFT_ID, arm_right=INTAKE_ARM_RIGHT_ID, roller=INTAKE_ROLLER_ID):
        self.arm_left = WPI_TalonSRX(arm_left)
        self.arm_right = WPI_TalonSRX(arm_right)
        self.roller = WPI_TalonSRX(roller)
        # garante parados
        self.arm_left.set(ControlMode.PercentOutput, 0.0)
        self.arm_right.set(ControlMode.PercentOutput, 0.0)
        self.roller.set(ControlMode.PercentOutput, 0.0)
        # se necessário inverte um braço
        # self.arm_right.setInverted(True)

    # braços: abrem/fecham (no seu código A/B eram 1/-1)
    def arms_open(self):
        self.arm_left.set(ControlMode.PercentOutput, 1.0)
        self.arm_right.set(ControlMode.PercentOutput, 1.0)

    def arms_close(self):
        self.arm_left.set(ControlMode.PercentOutput, -1.0)
        self.arm_right.set(ControlMode.PercentOutput, -1.0)

    def arms_stop(self):
        self.arm_left.set(ControlMode.PercentOutput, 0.0)
        self.arm_right.set(ControlMode.PercentOutput, 0.0)

    # rolete do intake (LT/LB proporcional)
    def roller_set(self, pct):
        self.roller.set(ControlMode.PercentOutput, pct)

    def roller_stop(self):
        self.roller.set(ControlMode.PercentOutput, 0.0)

class Indexer:
    def __init__(self, id=INDEXER_ID):
        self.motor = WPI_TalonSRX(id)
        self.motor.set(ControlMode.PercentOutput, 0.0)

    def feed(self, speed=1.0):
        self.motor.set(ControlMode.PercentOutput, speed)

    def stop(self):
        self.motor.set(ControlMode.PercentOutput, 0.0)
