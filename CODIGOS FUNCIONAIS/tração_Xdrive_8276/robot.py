import wpilib
import wpilib.drive
import math
from wpilib import SmartDashboard, XboxController
from phoenix5 import WPI_TalonSRX, NeutralMode, ControlMode, FeedbackDevice
from wpilib.cameraserver import CameraServer

def deadband_threshold(value : float, threshold : float = 0.22) -> float:
        """
        Zera valores cujo modulo seja menor que 'threshold'.
        Ex: threshold = 0.20 -> qualquer valor entre -0.22 e 0.22 vira 0
        """
    
        return 0.0 if abs(value) < threshold else value 


class MyRobot(wpilib.TimedRobot):
    def robotInit(self):
        # ------------------ DEFINIR MOTORES ------------------
        # motores esquerda
        self.left_front = WPI_TalonSRX(5)
        self.left_back  = WPI_TalonSRX(4)

        # motores direita
        self.right_front = WPI_TalonSRX(6)
        self.right_back  = WPI_TalonSRX(7)

        # motor shooter
        self.shooter = WPI_TalonSRX(1)

        #motor shooter hood
        self.shooter_hood = WPI_TalonSRX(10)
        # Configura o encoder incremental como sensor de feedback
        self.shooter_hood.configSelectedFeedbackSensor(FeedbackDevice.QuadEncoder, 0, 10)
        # Definir o modo Brake para evitar quedas bruscas
        self.shooter_hood.setNeutralMode(NeutralMode.Brake)
        # Resetar o encoder
        self.shooter_hood.setSelectedSensorPosition(0, 0, 10)
        #garantir que encoder e motor estão na mesma direção
        self.shooter_hood.setSensorPhase(True)

        # mecanismo intake
        self.intake_esquerda = WPI_TalonSRX(3)
        self.intake_direita = WPI_TalonSRX(8)

        #motor intake
        self.intake = WPI_TalonSRX(2)

        #motor indexer
        self.indexer = WPI_TalonSRX(9)

        # ------------------ DEFINIR CONTROLE ----------------

        # joystick
        self.controller = XboxController(0)

        # ---------------------- GERAL -------------------------

        # Inverte os motores da direita pois sao inversos fisicamente
        self.right_front.setInverted(True)
        self.right_back.setInverted(True)

        # Configure open-loop ramp para os motores de tração (uma vez)
        self.left_front.configOpenloopRamp(0.25, 10)
        self.left_back.configOpenloopRamp(0.25, 10)
        self.right_front.configOpenloopRamp(0.25, 10)
        self.right_back.configOpenloopRamp(0.25, 10)

        # Colocar modos neutros em Brake por segurança
        self.left_front.setNeutralMode(NeutralMode.Brake)
        self.left_back.setNeutralMode(NeutralMode.Brake)
        self.right_front.setNeutralMode(NeutralMode.Brake)
        self.right_back.setNeutralMode(NeutralMode.Brake)

        # limita os motores das duraominis (andymark)
        self.left_front.configPeakOutputForward(0.60, 10)
        self.left_front.configPeakOutputReverse(-0.60, 10)

        self.right_back.configPeakOutputForward(0.60, 10)
        self.right_back.configPeakOutputReverse(-0.60, 10)       

        # ------------------- CONFIGURAR MECANISMOS -----------------------

        #junta os 2 motores do intake em 1 so mecanismo
        self.mecanismo_intake = wpilib.MotorControllerGroup(
            self.intake_direita, self.intake_esquerda
        )

        # ---------------------------------------------------------

        # garante que os mecanismos iniciem parados
        self.shooter.set(ControlMode.PercentOutput, 0.0)
        self.intake.set(ControlMode.PercentOutput, 0.0)
        self.intake_direita.set(ControlMode.PercentOutput, 0.0)
        self.intake_esquerda.set(ControlMode.PercentOutput, 0.0)
        self.shooter_hood.set(ControlMode.PercentOutput, 0.0)

        # liga a camera
        CameraServer().launch()

        #ENCODER
        self.position = 0

        # ------------------- TELEOPERADO -------------------------

    def teleopInit(self):
        # Inicia todos motores parados (agora no teleoperado)
        self.left_front.set(ControlMode.PercentOutput, 0.0)
        self.left_back.set(ControlMode.PercentOutput, 0.0)
        self.right_front.set(ControlMode.PercentOutput, 0.0)
        self.right_back.set(ControlMode.PercentOutput, 0.0)

        self.shooter.set(ControlMode.PercentOutput, 0.0)
        self.intake.set(ControlMode.PercentOutput, 0.0)
        self.intake_direita.set(ControlMode.PercentOutput, 0.0)
        self.intake_esquerda.set(ControlMode.PercentOutput, 0.0)
        self.shooter_hood.set(ControlMode.PercentOutput, 0.0)

# ----------------------------------------------------------------------------

    def teleopPeriodic(self):
        
        # Entradas do joystick
        raw_y = -self.controller.getLeftY()   # avanço/recua
        raw_x = self.controller.getLeftX() # deslocamento lateral
        raw_rot = self.controller.getRightX()   # rotação

        fwd    = deadband_threshold(raw_y, 0.22)
        strafe = deadband_threshold(raw_x, 0.22)
        rot    = deadband_threshold(raw_rot, 0.22)

        # Fórmulas para Xdrive (cada roda combina fwd, strafe e rot)
        lf = fwd + strafe + rot
        rf = fwd - strafe - rot
        lb = fwd - strafe + rot
        rb = fwd + strafe - rot

        # Faz com que os motores nao recebam um motor maior que 1 ou menor que -1
        maxv = max(abs(lf), abs(rf), abs(lb), abs(rb), 1.0)
        lf /= maxv
        rf /= maxv
        lb /= maxv
        rb /= maxv

        # Enviar comandos aos Talons
        self.left_front.set(lf)
        self.left_back.set(lb)
        self.right_front.set(rf)
        self.right_back.set(rb)

        # ----------------------- MECANISMOS ------------------------

        #Controle mecanismo intake
        a = self.controller.getAButton()
        b = self.controller.getBButton()

        #se A for presionado mecanismo abre se B for pressionado mecanismo fecha
        if a:
            self.mecanismo_intake.set(1)
        elif b:
            self.mecanismo_intake.set(-1)
        else:
            self.mecanismo_intake.set(0.0)

        #controle do shooter:
        #RT-motor gira para um sentido 
        #RB-motor gira para o outro sentido
        rt = self.controller.getRightTriggerAxis()
        rb = self.controller.getRightBumperButton()

        if rt > 0: #RT controla o shooter de forma proporcional ao quanto aperta
            self.shooter.set(ControlMode.PercentOutput, rt)
        elif rb:
         #RB gira o shooter no sentido contrário
            self.shooter.set(ControlMode.PercentOutput, -1.0)
        else:
            self.shooter.set(ControlMode.PercentOutput, 0.0)


        #controle do intake:
        #LT-intake gira em um sentido 
        #LB-intake gira no sentido contrario
        lt = self.controller.getLeftTriggerAxis()
        lb = self.controller.getLeftBumperButton()

        if lt > 0:
            # LT controla o intake de forma proporcional ao quanto aperta
            self.intake.set(ControlMode.PercentOutput, lt)
        elif lb:
            # LB gira o intake no sentido contrário
            self.intake.set(ControlMode.PercentOutput, -1.0)
        else:
            self.intake.set(ControlMode.PercentOutput, 0.0)


        #controle indexer
        #X-indexer gira em um sentido
        #Y-indexer gira no sentido contrario
        x = self.controller.getXButton()
        y = self.controller.getYButton()

        #se X for presionado mecanismo abre se y for pressionado mecanismo fecha
        if x:
            self.indexer.set(ControlMode.PercentOutput, 1)
        elif y:
            self.indexer.set(ControlMode.PercentOutput -1)
        else:
            self.indexer.set(ControlMode.PercentOutput, 0.0)


        pov = self.controller.getPOV()
        #-------------------------PID-------------------------------------
         #//--------------------//-----------------------controle de posição torre----------------//-------------------//----------------------
        if self.shooter_hood.getSelectedSensorPosition(0) <=  self.position:# Aplicar os novos valores ao PID
                self.shooter_hood.config_kP(0, 2, 10)
                self.shooter_hood.config_kI(0, 0, 10)
                self.shooter_hood.config_kD(0, 1, 10)
                self.shooter_hood.config_kF(0, 0, 10)
                self.shooter_hood.configClosedLoopPeakOutput(0, 0.7, 10)  #potência máxima permitida definida pela smartdashboard
        
        elif self.shooter_hood.getSelectedSensorPosition(0) >  self.position:
                self.shooter_hood.config_kP(0, 0.7, 10)
                self.shooter_hood.config_kI(0, 0, 10)
                self.shooter_hood.config_kD(0, 0.8, 10)
                self.shooter_hood.config_kF(0, 0, 10)
                self.shooter_hood.configClosedLoopPeakOutput(0, 0.8, 10)  #potência máxima permitida definida pela smartdashboard

        
        #Controle mecanismo hood SHOOTER
        #seta para cima: mecanismo abre
        #seta para baixo: mecanismo fecha
    
        if pov == 90:  # Botão 1 -> comanda o motor para ir até ponto de Pega
            self.shooter_hood.set(ControlMode.Position, 0)
            self.position = 0

        elif pov == 270:  # Botão 2 -> comanda motor para ir até L2
            self.shooter_hood.set(ControlMode.Position, 400)
            self.position = 150
        
        else:
            self.shooter_hood.set(ControlMode.PercentOutput, 0.0)

        if pov == 0:          # seta pra cima
            self.shooter_hood.set(ControlMode.PercentOutput, 0.5)
        elif pov == 180:      # seta pra baixo
            self.shooter_hood.set(ControlMode.PercentOutput, -0.5)

        # ------------------------ DASHBOARD -------------------------

        # Shuffleboard/SmartDashboard
        SmartDashboard.putNumber("Esq. frente", lf)
        SmartDashboard.putNumber("Dir. frente", rf)
        SmartDashboard.putNumber("Esq. tras", lb)
        SmartDashboard.putNumber("Dir. tras", rb)

    def robotPeriodic(self):

        # ----------------------- ELASTIC -------------------------

        # Mostra saídas atuais
        SmartDashboard.putNumber("Esq. frente", self.left_front.get())
        SmartDashboard.putNumber("Dir. frente", self.right_front.get())
        SmartDashboard.putNumber("Esq. tras", self.left_back.get())
        SmartDashboard.putNumber("Dir. tras", self.right_back.get())

        #tempo de partida
        tempo = wpilib.Timer.getMatchTime()
        SmartDashboard.putNumber("tempo de partida", tempo)

        #shooter
        valor_shooter = self.controller.getRightTriggerAxis()
        wpilib.SmartDashboard.putNumber("shooter",valor_shooter)
        
        #intake
        valor_intake = self.controller.getLeftTriggerAxis()
        wpilib.SmartDashboard.putNumber("intake", valor_intake)

        # **Ler posição do encoder**
        self.encoder_position_shooter_hood = self.shooter_hood.getSelectedSensorPosition(0)
        # **Enviar valor do encoder para a Dashboard**
        SmartDashboard.putNumber("Shooter Hooter Posição (ticks)", self.encoder_position_shooter_hood)


if __name__ == "__main__":
    wpilib.run(MyRobot)
