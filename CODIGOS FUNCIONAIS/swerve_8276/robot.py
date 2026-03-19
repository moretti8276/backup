import math
import rev
import wpilib
from wpilib import SmartDashboard
from wpimath.controller import PIDController

# ----------------- CONFIG ----------------------

DRIVE_IDS = [1, 3, 5, 7]    # IDs dos SPARK MAX propulção
STEER_IDS = [2, 4, 6, 8]    # IDs dos SPARK MAX angulação

# SRX Mag Encoder
ENCODER_DIO = [
    (0, 1),  # FL Esq. frente
    (2, 3),  # FR Dir. frente
    (4, 5),  # BL Esq. tras
    (6, 7),  # BR Dir. tras
]

# Pulsos do magcoder
SRX_MAG_CPR = 4096

# Dimençoes do robo (em metros)
WHEELBASE = 0.69
TRACKWIDTH = 0.69

# Limite de velocidade
MAX_SPEED = 3.0  # Propulsão (m/s)
MAX_ROT = 3.0    # angulação (rad/s)

# Constantes do PID de rotação
STEER_kP = 4.0
STEER_kI = 0.0
STEER_kD = 0.1

# Valor da deadzone dos analógicos
# Qualquer valor do joystick entre -0.2 e +0.2 será ignorado
DEADZONE = 0.2


# ------------ Funçoes Auxiliares ------------------

def normalize_angle(angle):
    """
    Normaliza um angulo para o intervalo -pi ate +pi
    Evita o modulo dar voltas desnecessarias
    """
    return (angle + math.pi) % (2 * math.pi) - math.pi


def apply_deadzone(value, deadzone):
    """
    Aplica deadzone em um valor de joystick.
    """
    if abs(value) < deadzone:
        return 0.0
    return value


# -----------------------------------------------------

class SwerveModule:
    """
    Representa UM modulo swerve:
    - 1 motor de propulção (drive)
    - 1 motor de angulação (steer)
    - 1 magcoder absoluto (opcional)
    - 1 encoder relativo interno do NE0 (sempre presente)
    """

    def __init__(
        self,
        drive_id,
        steer_id,
        dio_a,
        dio_b,
        name,
        has_abs=True,
        steer_ratio=1.0,
    ):
        """
        Novo signature:
        - drive_id, steer_id: IDs dos SPARKs
        - dio_a, dio_b: portas DIO do mag encoder (ou None, None se não existir)
        - name: string para debug/dashboard
        - has_abs: True se existir magcoder absoluto nesse módulo
        - steer_ratio: quantas rotações do motor equivalem a 1 rotação do eixo do modulo.
        """
        self.name = name
        self.has_abs = has_abs
        self.offset = 0.0  # usado apenas para módulos sem absoluto
        self.steer_ratio = steer_ratio
        self.calibrated = has_abs  # se tiver absoluto já está calibrado; relativo precisa calibrar

        # ---- Tração ----
        self.drive = rev.SparkMax(drive_id, rev.SparkLowLevel.MotorType.kBrushless)

        # ---- Giro ----
        self.steer = rev.SparkMax(steer_id, rev.SparkLowLevel.MotorType.kBrushless)

        # Encoder relativo interno do NEO (sempre disponível)
        # método getEncoder() retorna o RelativeEncoder do SparkMax (posição em rotações)
        try:
            self.steer_encoder = self.steer.getEncoder()
        except Exception:
            # fallback caso API diferente; evita crash na importação/sim
            self.steer_encoder = None

        # ---- SRX Mag Encoder (absoluto) ----
        if has_abs and (dio_a is not None and dio_b is not None):
            self.encoder = wpilib.Encoder(dio_a, dio_b)
            # configure para retornar radianos por chamada getDistance()
            self.encoder.setDistancePerPulse(2 * math.pi / SRX_MAG_CPR)
        else:
            self.encoder = None

        # ---- PID de ângulo ----
        self.pid = PIDController(STEER_kP, STEER_kI, STEER_kD)
        self.pid.enableContinuousInput(-math.pi, math.pi)

    def get_angle(self):
        """
        Retorna o angulo atual do modulo em radianos, normalizado entre -pi..pi.
        - Se existir encoder absoluto (magcoder) usamos ele.
        - Caso contrario, usamos o encoder relativo do motor convertendo rotações -> radianos
          e aplicamos o offset definido na calibração.
        """
        if self.has_abs and (self.encoder is not None):
            # encoder absoluto já está configurado para retornar radianos
            angle = self.encoder.getDistance()
            return normalize_angle(angle)
        else:
            # relativo: converter rotações do motor -> ângulo do módulo
            if self.steer_encoder is None:
                # sem encoder relativo disponível: retorna 0 e avisa no dashboard
                SmartDashboard.putString(f"Swerve/{self.name}/Error", "No steer encoder")
                return 0.0
            motor_rotations = self.steer_encoder.getPosition()  # rotações do motor
            # converte motor rotations -> module rotations: / steer_ratio
            module_rotations = motor_rotations / self.steer_ratio
            module_angle = module_rotations * 2 * math.pi  # rotações -> radianos
            # aplica offset salvo na calibração
            return normalize_angle(module_angle - self.offset)

    def calibrate_zero(self):
        """
        Calibra a posição atual do módulo (apenas para módulos sem absoluto).
        Define a posição atual do encoder relativo como 'zero'.
        """
        if self.has_abs:
            # nada a fazer: absoluto já tem posição conhecida
            return
        if self.steer_encoder is None:
            SmartDashboard.putString(f"Swerve/{self.name}/CalibError", "No steer encoder")
            return
        motor_rotations = self.steer_encoder.getPosition()
        module_rotations = motor_rotations / self.steer_ratio
        module_angle = module_rotations * 2 * math.pi
        self.offset = module_angle  # agora essa posição será tratada como zero
        self.calibrated = True
        SmartDashboard.putString(f"Swerve/{self.name}/Calibrated", "true")

    def set(self, speed, target_angle):
        """
        Define:
        - speed: velocidade de propulsão em escala -1..1 (spark.set espera esse range)
        - target_angle: angulo desejado do modulo (rad)
        """
        # garanta que temos calibração para módulos sem absoluto
        if not self.calibrated:
            # não mexe nos motores de direção nem tração até calibrar
            self.drive.set(0)
            self.steer.set(0)
            SmartDashboard.putString(f"Swerve/{self.name}/Status", "wait_calib")
            return

        current_angle = self.get_angle()
        # PID calcula saida de controle (pode estar em qualquer escala - clamparemos)
        steer_output = self.pid.calculate(current_angle, target_angle)

        # Otimização de 180 graus:
        delta = normalize_angle(target_angle - current_angle)
        if abs(delta) > math.pi / 2:
            speed *= -1
            target_angle = normalize_angle(target_angle + math.pi)
            steer_output = self.pid.calculate(current_angle, target_angle)

        # clamp nas saídas para segurança
        if steer_output > 1.0:
            steer_output = 1.0
        elif steer_output < -1.0:
            steer_output = -1.0

        # envia comandos
        self.drive.set(speed)
        self.steer.set(steer_output)

# --------------------------- codigo do robo --------------------------------

class SwerveRobot(wpilib.TimedRobot):
    def robotInit(self):
        # Define controle como Xbox
        self.controller = wpilib.XboxController(0)

        # Lista dos modulos swerve
        self.modules = []
        names = ["FL", "FR", "BL", "BR"]

        # Ajuste: especifique qual módulo NÃO tem magcoder absoluto.
        # Exemplo: vamos assumir que BR não tem absoluto.
        has_abs_list = [True, True, True, False]

        # Se você tiver uma relação de engrenagens para o steer, preencha aqui:
        # (motor_rotations_per_module_rotation). Ex.: 10.71 se o motor gira 10.71x por 1x do módulo
        steer_ratio_list = [1.0, 1.0, 1.0, 1.0]  # ajuste conforme sua mecânica

        # Cria os 4 modulos swerve (colocar dentro do robotInit é importante)
        for i in range(4):
            dio_ports = ENCODER_DIO[i] if has_abs_list[i] else (None, None)
            self.modules.append(
                SwerveModule(
                    DRIVE_IDS[i],
                    STEER_IDS[i],
                    dio_ports[0],
                    dio_ports[1],
                    names[i],
                    has_abs=has_abs_list[i],
                    steer_ratio=steer_ratio_list[i],
                )
            )

        # Mensagem inicial no dashboard
        SmartDashboard.putString("Swerve/Instruction", "apos deixar a roda em 0 aperte BACK para resetala")

    def teleopPeriodic(self):
        # ---------------- LEITURA DOS ANALOGICOS ----------------
        vx = -apply_deadzone(self.controller.getLeftY(), DEADZONE) * MAX_SPEED  # Frente / tras
        vy = apply_deadzone(self.controller.getLeftX(), DEADZONE) * MAX_SPEED   # Esquerda / direita
        omega = apply_deadzone(self.controller.getRightX(), DEADZONE) * MAX_ROT  # Rotacao do robo

        # ---------------- CINEMATICA SWERVE ----------------
        L = WHEELBASE
        W = TRACKWIDTH

        A = vx - omega * (L / 2)
        B = vx + omega * (L / 2)
        C = vy - omega * (W / 2)
        D = vy + omega * (W / 2)

        speeds = [
            math.hypot(B, D),  # FL (m/s)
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

        # Normalizacao correta: garantir que não exceda MAX_SPEED (em m/s)
        max_speed = max(speeds)
        if max_speed > MAX_SPEED:
            # reduz proporcionalmente para não exceder MAX_SPEED
            speeds = [s * (MAX_SPEED / max_speed) for s in speeds]

        # converte para comandos -1..1 para os SPARKs
        motor_commands = [s / MAX_SPEED for s in speeds]

        # --- Calibração: botão BACK do Xbox calibra módulos sem absoluto ---
        # Quando pressionado, calibra somente módulos que possuem has_abs == False
        if self.controller.getRawButtonPressed(7):
            for m in self.modules:
                if not m.has_abs:
                    # antes de calibrar, idealmente o operador deve posicionar o modulo na posição que
                    # deseja considerar "zero" (ex: roda alinhada reto para frente)
                    m.calibrate_zero()
                    SmartDashboard.putString(f"Swerve/{m.name}/CalibAction", "calibrated_by_user")

        # Se existir módulo sem absoluto que ainda não foi calibrado, bloqueamos o drive por segurança
        all_calibrated = all(m.calibrated for m in self.modules)
        if not all_calibrated:
            # exibimos no dashboard e não enviamos comandos de movimento
            SmartDashboard.putString("Swerve/Status", "waiting_for_calibration")
            for i, m in enumerate(self.modules):
                SmartDashboard.putNumber(f"Swerve/{m.name}/SpeedCmd", 0.0)
                SmartDashboard.putNumber(f"Swerve/{m.name}/AngleCmd", angles[i])
                SmartDashboard.putNumber(f"Swerve/{m.name}/Encoder", m.get_angle())
                # garante que não ande
                m.set(0.0, angles[i])
            return  # sai sem aplicar movimento

        # Envia os comandos para cada modulo (tudo calibrado)
        for i in range(4):
            SmartDashboard.putNumber(f"Swerve/{self.modules[i].name}/Speed", motor_commands[i])
            SmartDashboard.putNumber(f"Swerve/{self.modules[i].name}/Angle", angles[i])
            SmartDashboard.putNumber(f"Swerve/{self.modules[i].name}/Encoder", self.modules[i].get_angle())
            self.modules[i].set(motor_commands[i], angles[i])

        #advantagescope
        SmartDashboard.putNumber("Swerve/Vx", vx)
        SmartDashboard.putNumber("Swerve/Vy", vy)
        SmartDashboard.putNumber("Swerve/Omega", omega)


# -------------------- MAIN --------------------------
if __name__ == "__main__":
    wpilib.run(SwerveRobot)