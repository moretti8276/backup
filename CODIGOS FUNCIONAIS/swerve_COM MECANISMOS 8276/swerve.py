import math
import rev
import wpilib
from wpimath.controller import PIDController

#------------------ CONFIGURAÇÕES -------------------------

# IDs dos Spark MAX
DRIVE_IDS = [1, 3, 5, 7]    # motor de propulsão
STEER_IDS = [2, 4, 6, 8]    # motor de angulação

# Encoders SRX mag ligados ao roboRIO (DIO pairs)
ENCODER_DIO = [
    (0, 1),  # FL
    (2, 3),  # FR
    (4, 5),  # BL
    (6, 7),  # BR
]

#Pulsos do magcoder
SRX_MAG_CPR = 4096

# Dimensões do robo
WHEELBASE = 0.69
TRACKWIDTH = 0.69

#Velocidades maximas (propulçao e angulação)
MAX_SPEED = 3.0  # m/s
MAX_ROT = 3.0    # rad/s

#Ajuste no PID de rotação
STEER_kP = 4.0
STEER_kI = 0.0
STEER_kD = 0.1

#Zona morta para o controle
DEADZONE = 0.2

# ----------------------------------------------------------
def normalize_angle(angle):
    
    """
    Normaliza um angulo para o intervalo -pi ate +pi
    Evita o modulo dar voltas desnecessarias
    """

    return (angle + math.pi) % (2 * math.pi) - math.pi

# ----------- deadzone analogico ----------------
def apply_deadzone(value, deadzone):
    
    """
    Aplica deadzone em um valor de joystick
    """

    if abs(value) < deadzone:
        return 0.0
    return value

# ---------------------------------------------------------------------------------------

class SwerveModule:

    """
    Representa um modulo swerve 
    -1 motor propulsão
    -1 motor angulação
    -1 magcoder
    """

    def __init__(self, drive_id, steer_id, dio_a, dio_b, name):
        self.name = name
        
        # ----- Propulsão -----
        self.drive = rev.SparkMax(drive_id, rev.SparkLowLevel.MotorType.kBrushless)
        
        # ----- Angulação -----
        self.steer = rev.SparkMax(steer_id, rev.SparkLowLevel.MotorType.kBrushless)
        
        # ----- Magcoder -----
        self.encoder = wpilib.Encoder(dio_a, dio_b)
        self.encoder.setDistancePerPulse(2 * math.pi / SRX_MAG_CPR)

        # ----- PID angulo -----
        self.pid = PIDController(STEER_kP, STEER_kI, STEER_kD)
        self.pid.enableContinuousInput(-math.pi, math.pi)

#---------------------------------------------------------------------------------

    def get_angle(self):
        
        """
        Retorna o angulo atual do modulo em radianos
        """

        return normalize_angle(self.encoder.getDistance())

    def set(self, speed, target_angle):
        current_angle = self.get_angle()
        steer_output = self.pid.calculate(current_angle, target_angle)
        # otimização 180°
        delta = normalize_angle(target_angle - current_angle)
        if abs(delta) > math.pi / 2:
            speed *= -1
            target_angle = normalize_angle(target_angle + math.pi)
            steer_output = self.pid.calculate(current_angle, target_angle)
        self.drive.set(speed)
        self.steer.set(steer_output)

class SwerveDrive:
    def __init__(self):
        names = ["FL", "FR", "BL", "BR"]
        self.modules = []
        for i in range(4):
            self.modules.append(
                SwerveModule(
                    DRIVE_IDS[i],
                    STEER_IDS[i],
                    ENCODER_DIO[i][0],
                    ENCODER_DIO[i][1],
                    names[i]
                )
            )
 
#-------------------------------------------------------------------


    def drive(self, vx, vy, omega):
        # cinemática swerve (mesma lógica do seu código original)
        L = WHEELBASE
        W = TRACKWIDTH

        A = vx - omega * (L / 2)
        B = vx + omega * (L / 2)
        C = vy - omega * (W / 2)
        D = vy + omega * (W / 2)

        speeds = [
            math.hypot(B, D),  # FL
            math.hypot(B, C),  # FR
            math.hypot(A, D),  # BL
            math.hypot(A, C),  # BR
        ]

        angles = [
            math.atan2(D, B),
            math.atan2(C, B),
            math.atan2(D, A),
            math.atan2(C, A),
        ]

        # normaliza se passou de 1
        max_speed = max(speeds)
        if max_speed > 1:
            speeds = [s / max_speed for s in speeds]

        for i in range(4):
            self.modules[i].set(speeds[i], angles[i])

        # atualiza visualização
        self.fl.setAngle(math.degrees(angles[0]))
        self.fr.setAngle(math.degrees(angles[1]))
        self.bl.setAngle(math.degrees(angles[2]))
        self.br.setAngle(math.degrees(angles[3]))
