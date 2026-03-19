#!/usr/bin/env python3
import wpilib
import wpilib.drive
import rev  # robotpy-rev

class Robot(wpilib.TimedRobot):
    def robotInit(self):
        # IDs CAN dos seus SPARKs (mude para os IDs que você usou)
        left_id = 1
        right_id = 2

        # Cria os objetos SparkMax (NEO -> brushless)
        # Note o uso de rev._rev.SparkLowLevel.MotorType.kBrushless na assinatura doc
        self.left_motor = rev.SparkMax(left_id, rev._rev.SparkLowLevel.MotorType.kBrushless)
        self.right_motor = rev.SparkMax(right_id, rev._rev.SparkLowLevel.MotorType.kBrushless)

        # Inverte um lado se necessário (a maioria dos robôs precisa inverter direita ou esquerda)
        self.right_motor.setInverted(True)

        # Constrói o DifferentialDrive com os dois controllers
        # SparkMax implementa a interface MotorController usada pelo WPILib
        self.drive = wpilib.drive.DifferentialDrive(self.left_motor, self.right_motor)

        # Controle (joystick/controle Xbox)
        self.controller = wpilib.Joystick(0)

        # Segurança do drive (opcional)
        self.drive.setSafetyEnabled(True)

    def teleopPeriodic(self):
        # Leitura simples de eixo para tank drive
        # Exemplo usando eixos do joystick: eixo 1 = esquerda, eixo 5 = direita (ajuste conforme seu joystick)
        left_speed = -self.controller.getRawAxis(1)
        right_speed = -self.controller.getRawAxis(5)
        self.drive.tankDrive(left_speed, right_speed, squaredInputs=False)

if __name__ == "__main__":
    wpilib.run(Robot)
