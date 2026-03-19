import wpilib
import rev
from wpilib.drive import DifferentialDrive
from phoenix5 import WPI_TalonSRX, FeedbackDevice, ControlMode, NeutralMode, WPI_VictorSPX

class AutonomousTest1:

    def __init__(self, drive, shooter, shooter_assist, indexer):
        self.drive = drive
        self.shooter = shooter
        self.shooter_assist = shooter_assist
        self.indexer = indexer
        self.state = 0
        self.start_time = 0

    def start(self):
        self.state = 0
        self.start_time = wpilib.Timer.getFPGATimestamp()

    def run(self):

        current_time = wpilib.Timer.getFPGATimestamp()

        match self.state:

            case 0:   # anda para tras
                self.drive.arcadeDrive(0, 0.6)

                if current_time - self.start_time >= 2.1:
                    self.drive.arcadeDrive(0,0)
                    self.state = 1
                    self.start_time = current_time

            case 1:   # spin shooter
                self.shooter.set(-0.75)
                self.indexer.set(ControlMode.PercentOutput, 1.0)

                if current_time - self.start_time >= 1.5:
                    self.state = 2
                    self.start_time = current_time

            case 2:   # alimenta bola
                self.shooter.set(-0.75)
                self.shooter_assist.set(ControlMode.PercentOutput, 1.0)
                self.indexer.set(ControlMode.PercentOutput, 1.0)

                if current_time - self.start_time >= 10:
                    self.state = 3
                    self.start_time = current_time

            case 3:   # para tudo
                self.drive.arcadeDrive(0,0)
                self.shooter.set(0)
                self.shooter_assist.set(ControlMode.PercentOutput,0)
                self.indexer.set(ControlMode.PercentOutput,0)


class AutonomousTest2:

    def __init__(self, drive, shooter, shooter_assist, indexer):
        self.drive = drive
        self.shooter = shooter
        self.shooter_assist = shooter_assist
        self.indexer = indexer
        self.state = 0
        self.start_time = 0

    def start(self):
        self.state = 0
        self.start_time = wpilib.Timer.getFPGATimestamp()

    def run(self):

        current_time = wpilib.Timer.getFPGATimestamp()

        match self.state:

            case 0:   # spin shooter
                self.shooter.set(1.0)

                if current_time - self.start_time >= 4:
                    self.state = 1
                    self.start_time = current_time

            case 1:   # alimenta
                self.shooter.set(1.0)
                self.shooter_assist.set(ControlMode.PercentOutput,1.0)
                self.indexer.set(ControlMode.PercentOutput,1.0)

                if current_time - self.start_time >= 5:
                    self.state = 2
                    self.start_time = current_time

            case 2:   # para tudo
                self.shooter.set(0)
                self.shooter_assist.set(ControlMode.PercentOutput,0)
                self.indexer.set(ControlMode.PercentOutput,0)


class AutonomousTest3:

    def __init__(self, drive, shooter, shooter_assist, indexer):

        self.drive = drive
        self.shooter = shooter
        self.shooter_assist = shooter_assist
        self.indexer = indexer

        self.state = 0
        self.start_time = 0

    def start(self):
        self.state = 0
        self.start_time = wpilib.Timer.getFPGATimestamp()

    def run(self):

        current_time = wpilib.Timer.getFPGATimestamp()

        match self.state:

            case 0:
                self.shooter.set(1)

                if current_time - self.start_time >= 1.5:
                    self.state = 1
                    self.start_time = current_time


            case 1:
                self.shooter.set(1)
                self.shooter_assist.set(ControlMode.PercentOutput,1)
                self.indexer.set(ControlMode.PercentOutput,1)

                if current_time - self.start_time >= 5:
                    self.state = 2
                    self.start_time = current_time


            case 2:
                self.shooter.set(0)
                self.shooter_assist.set(ControlMode.PercentOutput,0)
                self.indexer.set(ControlMode.PercentOutput,0)

                self.drive.arcadeDrive(0,-0.7)

                if current_time - self.start_time >= 2:
                    self.state = 3
                    self.start_time = current_time


            case 3:
                self.drive.arcadeDrive(-0.5,0)

                if current_time - self.start_time >= 1:
                    self.state = 4
                    self.start_time = current_time


            case 4:
                self.drive.arcadeDrive(0,0.7)

                if current_time - self.start_time >= 3:
                    self.state = 5
                    self.start_time = current_time


            case 5:
                self.drive.arcadeDrive(0.5,0)

                if current_time - self.start_time >= 1:
                    self.state = 6
                    self.start_time = current_time


            case 6:
                self.drive.arcadeDrive(0,1)

                if current_time - self.start_time >= 3:
                    self.state = 7
                    self.start_time = current_time


            case 7:
                self.drive.arcadeDrive(0,0)