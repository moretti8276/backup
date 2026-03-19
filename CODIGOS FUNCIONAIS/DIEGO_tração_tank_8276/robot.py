import wpilib 
import wpilib.drive 
from wpilib import SmartDashboard, XboxController, DigitalInput 
from wpilib.shuffleboard import Shuffleboard 
from phoenix5 import WPI_TalonSRX, FeedbackDevice, ControlMode, NeutralMode  
from Autonomo import AutonomousTest1, AutonomousTest2, AutonomousTest3  

class MyRobot(wpilib.TimedRobot):
    def robotInit(self):

        #//------------------DEFINIR MOTORES--------------------//--------------------------//

        #motores esquerda
        self.left_front = WPI_TalonSRX(5)
        self.left_back  = WPI_TalonSRX(4)

        #motores direita
        self.right_front = WPI_TalonSRX(6)
        self.right_back  = WPI_TalonSRX(7)

        #motor da torre
        self.tower_motor = WPI_TalonSRX(2)

        #motores regulagem da garra
        self.garra_esq = WPI_TalonSRX(3)
        self.garra_dir = WPI_TalonSRX(8)

        #motor garra
        self.garra = WPI_TalonSRX(1)

        #//-----------------------//---------------------------//--------------------------//
        
        #//------------------DEFINIR CONFIGURAÇÕES DE MOTORES--------------------//--------------------------//

        # MotorControllerGroup
        #define motores do grupo da esquerda. Logo, um comando para self.left comanda todos aqueles do grupo
        self.left = wpilib.MotorControllerGroup(
            self.left_front, self.left_back
        )

        #define motores do grupo da direita. Logo, um comando para self.left comanda todos aqueles do grupo
        self.right = wpilib.MotorControllerGroup(
            self.right_front, self.right_back
        )

        #inverte os motores do grupo da direita
        self.right.setInverted(True)
        
        #cria a tração
        self.robotDrive = wpilib.drive.DifferentialDrive(
            self.left, self.right
        )

        # Configura o encoder da torre como sensor de feedback (QuadEncoder) e reseta
        self.tower_motor.configSelectedFeedbackSensor(FeedbackDevice.QuadEncoder, 0, 10)
        #self.tower_motor.setSelectedSensorPosition(0, 0, 10)
        self.tower_motor.setNeutralMode(NeutralMode.Brake)
        self.tower_motor.setSensorPhase(True)
        
        # configuração motores e encoder da garra
        self.garra_dir.configSelectedFeedbackSensor(FeedbackDevice.QuadEncoder, 0, 10)
        self.garra_dir.setSelectedSensorPosition(0, 0, 10)
        self.garra_esq.setNeutralMode(NeutralMode.Brake)
        self.garra_dir.setNeutralMode(NeutralMode.Brake)
        self.garra.setNeutralMode(NeutralMode.Brake)
        self.garra_dir.setSensorPhase(True)

        self.tower_motor.configClosedloopRamp(0.0, 10)
        
       

        #inverte o motor da esquerda e o torna escravo da direita
        self.garra_esq.follow(self.garra_dir)
        self.garra_esq.setInverted(True)

        # Configuração fixa dos parâmetros PID para o modo Position da Garra
        self.garra_dir.config_kP(0, 3.5, 10)
        self.garra_dir.config_kI(0, 0.0, 10)
        self.garra_dir.config_kD(0, 1.0, 10)
        self.garra_dir.config_kF(0, 0.0, 10)

        # 0.5 segundos para ir de 0% a 100%
        #self.tower_motor.configClosedloopRamp(0.0, 10)

        #//-----------------------//---------------------------//--------------------------//

        #//------------------GERAL--------------------//--------------------------//

        # Configuração do SendableChooser para selecionar o modo autônomo
        self.auto_chooser = wpilib.SendableChooser()
        self.auto_chooser.setDefaultOption("Frente", "frente")
        self.auto_chooser.addOption("Atras", "atras")
        self.auto_chooser.addOption("L4", "L4")
        wpilib.SmartDashboard.putData("Modo Autônomo", self.auto_chooser)
        self.auto_selected = None
        
      # Criar aba na Shuffleboard para exibir o sensor
        self.shuffleboard_tab = Shuffleboard.getTab("Sensores")


        # Cria os objetos autônomos com as lógicas de Frente e frente
        self.auto_test1 = AutonomousTest1(self.robotDrive ,self.tower_motor, self.garra)
        self.auto_test2 = AutonomousTest2(self.robotDrive ,self.tower_motor)
        self.auto_test3 = AutonomousTest3(self.robotDrive ,self.tower_motor, self.garra, self.garra_dir)

        # Sensor de limite inicio da torre (DIO 0)
        self.TORRE = DigitalInput(0)

        # Sensor fim de curso de limite superior da torre (DIO 1)
        self.tubo = DigitalInput(2)

        # Sensor garra (DIO 2)
        self.bola = DigitalInput(1)

        # Sensor Reset torre (DIO 3)
        self.teste4 = DigitalInput(3)

        self.piloto = XboxController(0)  # Controle de Xbox Piloto
        self.co_piloto = XboxController(1)  # Controle de Xbox Co-piloto

        self.position = 0

        

        #//-----------------------//---------------------------//--------------------------//

    def teleopInit(self):
        #inicia a tração no modo arcade drive e parada
        self.robotDrive.arcadeDrive(0, 0)

    def teleopPeriodic(self):
        self.robotDrive.arcadeDrive(
            -self.piloto.getLeftY(),
            self.piloto.getRightX(),
        )

        self.left_front.configOpenloopRamp(0.25, 10)
        self.left_back.configOpenloopRamp(0.25, 10)

        self.right_front.configOpenloopRamp(0.25, 10)
        self.right_back.configOpenloopRamp(0.25, 10)

 #//--------------------//-----------------------controle de posição torre----------------//-------------------//----------------------
        if self.tower_motor.getSelectedSensorPosition(0) <=  self.position:# Aplicar os novos valores ao PID
                self.tower_motor.config_kP(0, 0.3, 10)
                self.tower_motor.config_kI(0, 0, 10)
                self.tower_motor.config_kD(0, 1.5, 10)
                self.tower_motor.config_kF(0, 0, 10)
                self.tower_motor.configClosedLoopPeakOutput(0, 1.0, 10)  #potência máxima permitida definida pela smartdashboard
        
        elif self.tower_motor.getSelectedSensorPosition(0) >  self.position:
                self.tower_motor.config_kP(0, 0.3, 10)
                self.tower_motor.config_kI(0, 0, 10)
                self.tower_motor.config_kD(0, 1.5, 10)
                self.tower_motor.config_kF(0, 0, 10)
                self.tower_motor.configClosedLoopPeakOutput(0, 0.25, 10)  #potência máxima permitida definida pela smartdashboard
        
    
        if self.co_piloto.getRawButton(4):  # Botão 1 -> comanda o motor para ir até ponto de Pega
            self.tower_motor.set(ControlMode.Position, 200)
            self.garra_dir.set(ControlMode.Position, -40)
            self.position = 1300

        elif self.co_piloto.getRawButton(2):  # Botão 2 -> comanda motor para ir até L2
            self.tower_motor.set(ControlMode.Position, 4000)
            self.garra_dir.set(ControlMode.Position, -40)
            self.position = 4000
            
        elif self.co_piloto.getRawButton(1):  # Botão 2 -> comanda motor para ir até L3
            self.tower_motor.set(ControlMode.Position, 11200)
            self.garra_dir.set(ControlMode.Position, -40)
            self.position = 11200

        elif self.co_piloto.getRawButton(3):  # Botão 2 -> comanda motor para ir até L4
            self.tower_motor.set(ControlMode.Position, 22100)
            self.garra_dir.set(ControlMode.Position, -400)
            self.position = 21900
        
        else:
            self.tower_motor.set(ControlMode.PercentOutput, 0.0)

        if self.co_piloto.getPOV(0) == 0:  # Botão 3 -> Subir manualmente com 100% de potência
            self.tower_motor.set(ControlMode.PercentOutput, 1.0)

        elif self.co_piloto.getPOV(0) == 180:  # Botão 2 -> Descer manualmente com 20% de potência
            self.tower_motor.set(ControlMode.PercentOutput, -0.3)
        

        #elif not self.controller.getRawButton(4): #Para segurânça em testes de PID, caso o botão 4 não esteja apertado, o motor irá parar de girar 
         #   self.tower_motor.set(ControlMode.PercentOutput, 0.0)



 #//--------------------//-----------------------rotação garra----------------//-------------------//----------------------

        if self.co_piloto.getRawButton(5):  # Botão 1 -> comanda o motor para ir até ponto 0
            self.garra_dir.set(ControlMode.Position, -40)
            self.garra_dir.configClosedLoopPeakOutput(0, 1.0, 10)  #potência máxima permitida definida pela smartdashboard

        elif self.co_piloto.getRawButton(6):  # Botão 2 -> comanda motor para ir até ponto -1860
            self.garra_dir.set(ControlMode.Position, -1860)
            self.garra_dir.configClosedLoopPeakOutput(0, 1.0, 10)  #potência máxima permitida definida pela smartdashboard   
        
        else:
            self.garra_dir.set(ControlMode.PercentOutput, 0.0)

        if self.co_piloto.getPOV(0) == 90: #Rotaciona garra para trás
            self.garra_dir.set(ControlMode.PercentOutput, 1.0)

        elif self.co_piloto.getPOV(0) == 270: #Rotaciona garra para frente
            self.garra_dir.set(ControlMode.PercentOutput, -1.0)

        
           

#//--------------------//-----------------------pega tubo----------------//-------------------//----------------------
        if self.piloto.getRawButton(6) and not self.sensor_tubo: #Pega peça de jogo
                # Se o sensor estiver ativo por 0,1s ou mais, pare o motor
                    # Caso contrário, mantenha o motor em 70%
                    # 0.5 segundos para ir de 0% a 100%
                    self.tower_motor.configOpenloopRamp(0.3, 10)
                    self.garra.set(ControlMode.PercentOutput, 0)

        elif self.piloto.getRawButton(6) and self.sensor_tubo: #Pega peça de jogo
            # Se o sensor estiver ativo por 0,1s ou mais, pare o motor
                    # Caso contrário, mantenha o motor em 70%
                    # 0.3 segundos para ir de 0% a 100%
                    self.tower_motor.configOpenloopRamp(0.3, 10)
                    self.garra.set(ControlMode.PercentOutput, 0.6)

        elif self.piloto.getRawButton(5): #Solta peça de jogo
            self.garra.set(ControlMode.PercentOutput, 0.60)

        elif self.piloto.getRawButton(3): #puxa peça de jogo
            self.garra.set(ControlMode.PercentOutput, -0.60)
        
        else :
            self.garra.set(ControlMode.PercentOutput, 0.0)

#//--------------------//-----------------------pega bola----------------//-------------------//----------------------
        if not self.piloto.getRawButton(3) and self.sensor_bola: #Mantém o motor da garra com pequena força para manter a bola na garra após sensor de bola ter sido acionado
           self.garra.set(ControlMode.PercentOutput, -0.10)


    def autonomousInit(self):
        self.auto_selected = self.auto_chooser.getSelected()
        print(f"Modo autônomo selecionado: {self.auto_selected}")
        if self.auto_selected == "frente":
            self.auto_test1.start()
        elif self.auto_selected == "atras":
            self.auto_test2.start()
        elif self.auto_selected == "L4":
            self.auto_test3.start()
    
    def autonomousPeriodic(self):
        if self.auto_selected == "frente":
            self.auto_test1.run()
        elif self.auto_selected == "atras":
            self.auto_test2.run()
        elif self.auto_selected == "L4":
            self.auto_test3.run()

    def robotPeriodic(self):

        # **Ler posição do encoder**
        self.encoder_position_torre = self.tower_motor.getSelectedSensorPosition(0)
        self.encoder_position_garra = self.garra_dir.getSelectedSensorPosition(0)

        # **Enviar valor do encoder para a Dashboard**
        SmartDashboard.putNumber("Torre Posição (ticks)", self.encoder_position_torre)
        SmartDashboard.putNumber("Garra posição (ticks)", self.encoder_position_garra)


        sensor_status_bola = self.bola.get()
        SmartDashboard.putBoolean("Sensor bola", self.bola.get())

        sensor_status_tubo = self.tubo.get()
        SmartDashboard.putBoolean("Sensor tubo", self.tubo.get())

        sensor_status_down = self.bola.get()
        SmartDashboard.putBoolean("Sensor torre", self.TORRE.get())

        SmartDashboard.putBoolean("Sensor reset", self.teste4.get())

        self.sensor_tubo  = self.tubo.get()
        self.sensor_bola  = self.bola.get()

        if self.co_piloto.getRawButton(9): 
            self.garra_dir.setSelectedSensorPosition(0, 0, 10)
        
        if self.co_piloto.getRawButton(10): 
            self.tower_motor.setSelectedSensorPosition(0, 0, 10)

if __name__ == "__main__":
    wpilib.run(MyRobot)

