# controlar shooter com o copiloto no DPAD

import wpilib
import wpilib.drive
import rev
from wpilib import SmartDashboard
from phoenix5 import WPI_TalonSRX, ControlMode
from wpilib.cameraserver import CameraServer
from Autonomo import AutonomousTest1, AutonomousTest2, AutonomousTest3  

#-------------------------------- DEFININDO MOTORES ----------------------------------------

class TankRobot(wpilib.TimedRobot):
    def robotInit(self):
        # define motores de acordo com o ID do phoenix turner
        # motores da esquerda
        self.left_front  = WPI_TalonSRX(9)
        self.left_back   = WPI_TalonSRX(10)
        
        #motores da direita
        self.right_front = WPI_TalonSRX(4)
        self.right_back  = WPI_TalonSRX(5)

        #motor mecanismo do intake
        self.intake_esquerda = WPI_TalonSRX(6)
        self.intake_direita = WPI_TalonSRX(1)
        self.intake_direita.configOpenloopRamp(0.3)

        #motor do intake
        self.intake = rev.SparkMax(8, rev._rev.SparkLowLevel.MotorType.kBrushless)

        #motor indexer
        self.indexer = WPI_TalonSRX(7)

        #motor do shooter (ALTERAR NO PHOENIX TURNER POIS LA, O SHOOTER AINDA ESTA COMO TALON 3)
        self.shooter = rev.SparkMax(3, rev._rev.SparkLowLevel.MotorType.kBrushless)

        #eixo com os flaps
        self.shooter_assist = WPI_TalonSRX(2)

        # ----------===---- DEFININDO CONTROLE -----------------------

        # Separando em Piloto e Copiloto
        self.pilot = wpilib.XboxController(0)
        self.copilot = wpilib.XboxController(1)

        # Timer e flag para a automação do shooter no RT do piloto
        self.shooter_timer = wpilib.Timer()
        self.pilot_rt_last = False

        # ----------------------- DRIVE TRAIN ------------------------------

        #define motores da esquerda
        self.left = wpilib.MotorControllerGroup(self.left_front, self.left_back)
        #define motres da direita 
        self.right = wpilib.MotorControllerGroup(self.right_front, self.right_back)

        #inverter os motores da direita
        self.right.setInverted(True)

        #cria a tração
        self.drive = wpilib.drive.DifferentialDrive(self.left, self.right)
        #modo de segurança 
        self.drive.setSafetyEnabled(True)

        # ----------------------- MECANISMO INTAKE -------------------------------

        #junta os 2 motores do intake em 1 so mecanismo
        self.mecanismo_intake = wpilib.MotorControllerGroup(
            self.intake_direita, self.intake_esquerda
        )

        #inverte um motor do mecanismo
        self.intake_direita.setInverted(True)

        # --------------------- ININCIANDO MECANISMOS ----------------------------------
     
        # garante que o shooter e intake comecem parados(robotinit)
        self.shooter.set(0.0)
        self.intake.set(0.0)
        self.intake_direita.set(ControlMode.PercentOutput, 0.0)
        self.intake_esquerda.set(ControlMode.PercentOutput, 0.0)
        self.shooter_assist.set(ControlMode.PercentOutput, 0.0)

        #liga a camera
        CameraServer().launch()
        
        # Configuração do SendableChooser para selecionar o modo autônomo
        self.auto_chooser = wpilib.SendableChooser()
        self.auto_chooser.setDefaultOption("Tras", "tras")
        self.auto_chooser.addOption("Shooter", "shooter")
        self.auto_chooser.addOption("Shooter-tras", "shooter-tras")
        wpilib.SmartDashboard.putData("Modo Autônomo", self.auto_chooser)
        self.auto_selected = None

        # Cria os objetos autônomos com as lógicas de Frente e frente
        self.auto_test1 = AutonomousTest1(self.drive ,self.shooter, self.shooter_assist, self.indexer)
        self.auto_test2 = AutonomousTest2(self.drive ,self.shooter, self.shooter_assist, self.indexer)
        self.auto_test3 = AutonomousTest3(self.drive ,self.shooter, self.shooter_assist, self.indexer)


    def autonomousInit(self):
        self.auto_selected = self.auto_chooser.getSelected()
        print("AUTO ESCOLHIDO:", self.auto_selected)
        if self.auto_selected == "tras":
            self.auto_test1.start()
        elif self.auto_selected == "shooter":
            self.auto_test2.start()
        elif self.auto_selected == "shooter-tras":
            self.auto_test3.start()
    
    def autonomousPeriodic(self):
        if self.auto_selected == "tras":
            self.auto_test1.run()
        elif self.auto_selected == "shooter":
            self.auto_test2.run()
        elif self.auto_selected == "shooter-tras":
            self.auto_test3.run()

# ------------------------------- TELEOPINIT --------------------------------------

    #faz com que mecanismos iniciem parados (agora no teleoperado)
    def teleopInit(self):
        self.drive.arcadeDrive(0, 0)
        self.shooter.set(0.0)
        self.intake.set(0.0)
        self.intake_direita.set(ControlMode.PercentOutput, 0.0)
        self.intake_esquerda.set(ControlMode.PercentOutput, 0.0)
        
        # Reseta as variáveis da automação para garantir que não comece rodando nada
        self.shooter_timer.stop()
        self.shooter_timer.reset()
        self.pilot_rt_last = False

# ----------------------------- TELEOPPERIODIC -------------------------------------
 
    def teleopPeriodic(self):
        # ------------------------- TRAÇÃO (PILOTO) -----------------------------
        speed = self.pilot.getLeftY() #frente / trás
        turn = self.pilot.getRightX() #esquerda / direita

        pov = self.pilot.getPOV()

        # D-pad (Seta) override da tração
        if pov == 0:     # Seta pra cima: frente
            self.drive.arcadeDrive(0, -0.4) 
        elif pov == 180: # Seta pra baixo: trás
            self.drive.arcadeDrive(0, 0.4)
        elif pov == 270: # Seta esquerda
            self.drive.arcadeDrive(-0.4, 0)
        elif pov == 90:  # Seta direita
            self.drive.arcadeDrive(0.4, 0)
        else:
            self.drive.arcadeDrive(turn, speed)

        # --- Variáveis para definir a velocidade final de cada motor (evita conflitos) ---
        shooter_out = 0.0
        intake_out = 0.0
        indexer_out = 0.0
        shooter_assist_out = 0.0

        # ------------------------- CONTROLES DO COPILOTO (Manual) -----------------------------
        
        # Shooter (RT positivo, RB negativo)
        if self.copilot.getRightTriggerAxis() > 0.1:
            shooter_out = -0.75
        elif self.copilot.getRightBumper():
            shooter_out = 0.75
            
        # Intake (LT positivo, LB negativo)
        if self.copilot.getLeftTriggerAxis() > 0.1:
            intake_out = 1
        elif self.copilot.getLeftBumper():
            intake_out = -1
            
        # Indexer (Y positivo, X negativo)
        if self.copilot.getYButton():
            indexer_out = 1.0
        elif self.copilot.getXButton():
            indexer_out = -1.0
            
        # Shooter Assist / Flap (A positivo, B negativo)
        if self.copilot.getAButton():
            shooter_assist_out = 1.0
        elif self.copilot.getBButton():
            shooter_assist_out = -1.0

        # ------------------------- CONTROLES DO PILOTO (Automação e Overrides) -----------------------------
        
        pilot_lt = self.pilot.getLeftTriggerAxis() > 0.1
        pilot_lb = self.pilot.getLeftBumper()
        pilot_rt = self.pilot.getRightTriggerAxis() > 0.1
        pilot_y = self.pilot.getYButton()

        # LT / LB do Piloto (sobrescreve os valores do copiloto para Intake e Indexer simultaneamente)
        if pilot_lt:
            intake_out = 1
            indexer_out = 1
        elif pilot_lb:
            intake_out = -1
            indexer_out = -1

        # Botão Y do Piloto cancela a automação do Shooter
        if pilot_y:
            self.shooter_timer.stop()
            self.shooter_timer.reset()

        # Automação do Shooter no RT (só roda se o Y não estiver pressionado)
        if pilot_rt and not pilot_y:
            # Detecta se é a primeira vez que apertou nessa sequência
            if not self.pilot_rt_last:
                self.shooter_timer.reset()
                self.shooter_timer.start()

            # Lógica do TEMPO PARA SHOOTAR
            if self.shooter_timer.get() < 1.5:
                shooter_out = -0.75
                # Indexer e assist mantêm o valor do copiloto ou zero
            else:
                shooter_out = -0.75
                indexer_out = 1.0
                shooter_assist_out = 1.0
        else:
            self.shooter_timer.stop()
            self.shooter_timer.reset()

        self.pilot_rt_last = pilot_rt

        # --- Enviando a velocidade final para os motores ---
        self.shooter.set(shooter_out)
        self.intake.set(intake_out)
        self.indexer.set(ControlMode.PercentOutput, indexer_out)
        self.shooter_assist.set(ControlMode.PercentOutput, shooter_assist_out)


        # -------------------------- MECANISMO INTAKE (Botões A/B do Piloto) -----------------------------------
        # Mantido no Piloto para não bater com o Shooter Assist do Copiloto
        if self.pilot.getAButton():
            self.mecanismo_intake.set(1.0)
        elif self.pilot.getBButton():
            self.mecanismo_intake.set(-1.0)
        else:
            self.mecanismo_intake.set(0.0)

        #--------------------------- CONFIGURAÇOES DASHBOARD ---------------------------------

        #elastic
        #tempo de partida
        tempo = wpilib.Timer.getMatchTime()
        SmartDashboard.putNumber("tempo de partida", tempo)

        # Lê do controle do piloto agora para a dashboard
        valor_shooter = self.pilot.getRightTriggerAxis()
        wpilib.SmartDashboard.putNumber("shooter", valor_shooter)
        
        valor_intake = self.pilot.getLeftTriggerAxis()
        wpilib.SmartDashboard.putNumber("intake", valor_intake)

if __name__ == "__main__":
    wpilib.run(TankRobot)