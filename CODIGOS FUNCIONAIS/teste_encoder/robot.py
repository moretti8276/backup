from wpilib import TimedRobot, XboxController, SmartDashboard, SendableChooser
from phoenix5 import WPI_TalonSRX, ControlMode, NeutralMode, FeedbackDevice
from wpilib.shuffleboard import Shuffleboard
import time

class Robot(TimedRobot):
    def robotInit(self):
        #configura qual talon para teste
        self.tower_motor = WPI_TalonSRX(10)

        # Configura o encoder incremental como sensor de feedback
        self.tower_motor.configSelectedFeedbackSensor(FeedbackDevice.QuadEncoder, 0, 10)

        # Definir o modo Brake para evitar quedas bruscas
        self.tower_motor.setNeutralMode(NeutralMode.Brake)

        # Resetar o encoder
        self.tower_motor.setSelectedSensorPosition(0, 0, 10)

        self.tower_motor.setSensorPhase(True)


        self.controller = XboxController(0)  # Controle de Xbox
        self.co_piloto = XboxController(1)  # Controle de Xbox

        # Configuração do SendableChooser para escolher o modo autônomo
        self.auto_chooser = SendableChooser()
        self.auto_chooser.setDefaultOption("Teste 1", "teste1")
        self.auto_chooser.addOption("Teste 2", "teste2")
        SmartDashboard.putData("Modo Autônomo", self.auto_chooser)


        # Variáveis de controle do modo autônomo
        self.auto_selected = None
        self.start_time = None
        self.auto_state = 0  # Estado da máquina de estados do autônomo

        # Criar entradas para ajuste de PID na Shuffleboard
        self.shuffleboard_tab = Shuffleboard.getTab("Torre")
        self.p_entry = self.shuffleboard_tab.add("P Gain", 0.1).getEntry()
        self.i_entry = self.shuffleboard_tab.add("I Gain", -10.0).getEntry()
        self.d_entry = self.shuffleboard_tab.add("D Gain", 3.0).getEntry()
        self.f_entry = self.shuffleboard_tab.add("F Gain", 0.0).getEntry()


        self.position_entry = self.shuffleboard_tab.add("Position", 0.0).getEntry() #comanda posição escolhida
        self.peak_entry = self.shuffleboard_tab.add("Output", 0.7).getEntry()       #comanda pico máximo permitido
                            


    def teleopPeriodic(self):

        """Controla a torre baseado nos botões"""

        # **Atualizar os valores do PID em tempo real**
        p_gain = self.p_entry.getDouble(0.1)
        i_gain = self.i_entry.getDouble(-10.0)
        d_gain = self.d_entry.getDouble(3)
        f_gain = self.f_entry.getDouble(0.0)
        position = self.position_entry.getDouble(0.0)
        self.output  =   self.peak_entry.getDouble(0.0)

        # Aplicar os novos valores ao PID
        self.tower_motor.config_kP(0, p_gain, 10)
        self.tower_motor.config_kI(0, i_gain, 10)
        self.tower_motor.config_kD(0, d_gain, 10)
        self.tower_motor.config_kF(0, f_gain, 10)

        if self.controller.getAButton():  # Botão 1 -> comanda o motor para ir até ponto 0
            self.tower_motor.set(ControlMode.Position, 0)
            self.tower_motor.configClosedLoopPeakOutput(0, self.output, 10)  #potência máxima permitida definida pela smartdashboard

        elif self.controller.getYButton():  # Botão 2 -> comanda motor para ir até ponto -54000
            self.tower_motor.set(ControlMode.Position, position)
            self.tower_motor.configClosedLoopPeakOutput(0, self.output, 10)  #potência máxima permitida definida pela smartdashboard

        elif self.controller.getRightBumper():  # Botão 3 -> Subir manualmente com 50% de potência
           self.tower_motor.set(ControlMode.PercentOutput, 1.0)

        elif self.controller.getLeftBumper():  # Botão 2 -> Descer manualmente com 50% de potência
            self.tower_motor.set(ControlMode.PercentOutput, -1.0)

        elif not self.controller.getXButton(): #Para segurânça em testes de PID, caso o botão 4 não esteja apertado, o motor irá parar de girar 
            self.tower_motor.set(ControlMode.PercentOutput, 0.0)

        
    

        # **Enviar valor do encoder para a Dashboard**
        SmartDashboard.putNumber("Torre Posição (ticks)", self.encoder_position_torre)


    def robotPeriodic(self):
       self.encoder_position_torre = self.tower_motor.getSelectedSensorPosition(0)

       if self.controller.getBButton(): # **Reseta o encoder caso o botão 3 seja pressionado**
        self.tower_motor.setSelectedSensorPosition(0, 0, 10)

