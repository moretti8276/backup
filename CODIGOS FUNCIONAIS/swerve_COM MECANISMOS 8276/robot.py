# robot.py
import wpilib
from swerve import SwerveDrive, apply_deadzone, MAX_SPEED, MAX_ROT, DEADZONE
from mecanismos import Intake, Shooter, Indexer

class MyRobot(wpilib.TimedRobot):
    def robotInit(self):
        # inicializa swerve (SparkMAX 1..8)
        self.swerve = SwerveDrive()

        # inicializa mecanismos (Talon SRX a partir do ID 9)
        self.intake = Intake()
        self.shooter = Shooter()
        self.indexer = Indexer()

        # controle
        self.controller = wpilib.XboxController(0)

        # opcional: desativa safety se quiser
        # (swerve usa SparkMax set direto; caso ative safety, gerencie output)
        # wpilib.RobotController.setEnabled(True)

    def teleopPeriodic(self):
        # ---- SWERVE INPUTS ----
        vx = -apply_deadzone(self.controller.getLeftY(), DEADZONE) * MAX_SPEED
        vy = apply_deadzone(self.controller.getLeftX(), DEADZONE) * MAX_SPEED
        omega = apply_deadzone(self.controller.getRightX(), DEADZONE) * MAX_ROT
        self.swerve.drive(vx, vy, omega)

        # ---- INTAKE ARMS (A/B) ----
        if self.controller.getAButton():
            self.intake.arms_open()
        elif self.controller.getBButton():
            self.intake.arms_close()
        else:
            self.intake.arms_stop()

        # ---- SHOOTER (RT proportional, RB reverse) ----
        rt = self.controller.getRightTriggerAxis()
        rb = self.controller.getRightBumperButton()
        if rt > 0:
            self.shooter.set_percent(rt)
            self.indexer.feed(1.0)  # alimenta enquanto atira
        elif rb:
            self.shooter.set_percent(-1.0)
            self.indexer.stop()
        else:
            self.shooter.stop()
            # indexer control fica por X/Y abaixo

        # ---- INTAKE ROLLER (LT proportional, LB reverse) ----
        lt = self.controller.getLeftTriggerAxis()
        lb = self.controller.getLeftBumperButton()
        if lt > 0:
            self.intake.roller_set(lt)
        elif lb:
            self.intake.roller_set(-1.0)
        else:
            self.intake.roller_stop()

        # ---- INDEXER (X/Y) ----
        if self.controller.getXButton():
            self.indexer.feed(1.0)
        elif self.controller.getYButton():
            self.indexer.feed(-1.0)
        else:
            # se shooter estiver acionado via RT, indexer já alimenta acima
            # aqui só garantir que paro caso nada de indexacao esteja pedindo
            if not (rt > 0):
                self.indexer.stop()

        # Telemetria simples
        wpilib.SmartDashboard.putNumber("shooter_trigger", rt)
        wpilib.SmartDashboard.putNumber("intake_trigger", lt)

if __name__ == "__main__":
    wpilib.run(MyRobot)
