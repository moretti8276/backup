import wpilib
from wpilib.drive import DifferentialDrive
from phoenix5 import WPI_TalonSRX, FeedbackDevice, ControlMode, NeutralMode

class AutonomousTest1:
    """
    Teste 1:
      - Estado 0: Tração se move por 2 segundos a 70% de velocidade.
      - Estado 1: Motor parado por 1.5 segundos.
      - Estado 2: Finaliza (motor parado).
    """
    def __init__(self, drive, tower_motor, garra):
        self.drive      =   drive
        self.tower_motor = tower_motor
        self.garra         =    garra
        self.state = 0
        self.start_time = 0

    def start(self):
        self.state = 0
        self.start_time = wpilib.Timer.getFPGATimestamp()

    def run(self):
        current_time = wpilib.Timer.getFPGATimestamp()
        match self.state:
            case 0:
                self.drive.arcadeDrive(0.6, 0) #move a tração
                if current_time - self.start_time >= 6.0:
                    self.state = 1
                    self.start_time = current_time
            case 1:
                self.drive.arcadeDrive(0, 0) #para a tração
                self.garra.set(ControlMode.PercentOutput, 0.6)#liga garra
                if current_time - self.start_time >= 1.5:
                    self.state = 2
                    self.start_time = current_time
            case 2:
                self.drive.arcadeDrive(0, 0) #para a tração a tração
                self.garra.set(ControlMode.PercentOutput, 0.0)#desliga garra

class AutonomousTest2:
    """
    Teste 2:
      - Estado 0: Tração se move por 2 segundos a -70% de velocidade.
      - Estado 1: Motor parado por 1.5 segundos.
      - Estado 2: Finaliza (motor parado).
    """
    def __init__(self, drive, tower_motor):
        self.drive      =   drive
        self.tower_motor = tower_motor
        self.state = 0
        self.start_time = 0

    def start(self):
        self.state = 0
        self.start_time = wpilib.Timer.getFPGATimestamp()

    def run(self):
        current_time = wpilib.Timer.getFPGATimestamp()
        match self.state:
            case 0:
                self.drive.arcadeDrive(-0.6, 0) #move a tração
                if current_time - self.start_time >= 4.0:
                    self.state = 1
                    self.start_time = current_time
            case 1:
                self.drive.arcadeDrive(0, 0) #para a tração a tração
                if current_time - self.start_time >= 1.5:
                    self.state = 2
                    self.start_time = current_time
            case 2:
                self.drive.arcadeDrive(0, 0) #para a tração a tração

class AutonomousTest3:
    """
    Teste 1:
      - Estado 0: Tração se move por 6 segundos a 70% de velocidade.
      - Estado 1: Motor parado por 1.5 segundos.
      - Estado 2: Finaliza (motor parado).
    """
    def __init__(self, drive, tower_motor, garra, motor_dir):
        self.drive      =   drive
        self.tower_motor = tower_motor
        self.garra         =    garra
        self.motor_dir      = motor_dir
        self.state = 0
        self.start_time = 0

    def start(self):
        self.state = 0
        self.start_time = wpilib.Timer.getFPGATimestamp()

    def run(self):
        current_time = wpilib.Timer.getFPGATimestamp()
        pos_atual = self.tower_motor.getSelectedSensorPosition()
        match self.state:
            case 0:
                self.drive.arcadeDrive(0.6, 0) #move a tração
                if current_time - self.start_time >= 5.0:
                    self.state = 1
                    self.start_time = current_time
            case 1:
                self.drive.arcadeDrive(0, 0) #para a tração
                self.tower_motor.set(ControlMode.Position, 22100)#move torre para L4

                if current_time - self.start_time >= 4.5:  # Se estiver próximo da posição
                    self.state = 2
                    self.start_time = current_time

            case 2:
                self.motor_dir.set(ControlMode.Position, -500)#inclina garra para deposito de L4
                if current_time - self.start_time >= 2.0:  # Se estiver próximo da posição
                    self.state = 3
                    self.start_time = current_time

            case 3: 
                self.garra.set(ControlMode.PercentOutput, 0.6)#liga garra
                if current_time - self.start_time >= 2.0: 
                        self.state = 4
                        self.start_time = current_time
            
            case 4: 
                self.drive.arcadeDrive(-0.6, 0) #anda pra tras por 2 segundos
                if current_time - self.start_time >= 1.2: 
                        self.state = 5
                        self.start_time = current_time
            case 5: 
                self.drive.arcadeDrive(0, 0) #para a tração a tração
                self.garra.set(ControlMode.PercentOutput, 0.0)#desliga garra
                self.motor_dir.set(ControlMode.PercentOutput, 0.0)#desliga angulação garra
                self.tower_motor.set(ControlMode.PercentOutput, 0.0)#desliga motor torre
