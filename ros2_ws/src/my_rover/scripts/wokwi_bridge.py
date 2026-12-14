#!/usr/bin/env python3
# Librerie standard Python
import math                   # Per calcoli trigonometrici usati sull'IMU
import socket                 # Per la comunicazione di rete via pacchetti UDP
import time                   # Per gestire timeout e intervalli temporali
from urllib.parse import urlparse # Per estrarre indirizzo IP e porta da stringhe 

# Librerie ROS 2 e messaggi standard
import rclpy
from geometry_msgs.msg import Twist               # Messaggio per i comandi di velocità (lineare/angolare)
from rclpy.node import Node                       # Classe base per creare un nodo ROS 2
from rclpy.qos import qos_profile_sensor_data     # Profilo QoS "Best Effort" compatibile con i sensori Gazebo
from sensor_msgs.msg import Imu, LaserScan        # Messaggi per dati IMU e sensori ad ultrasuoni/Laser
import serial                                     # Libreria pyserial per comunicazione USB o RFC2217 (Wokwi)


class UdpTransport:
    """
    Wrapper minimalista che incapsula un socket UDP esponendo gli stessi metodi
    (.write() e .close()) della libreria pyserial. Permette al resto del codice
    di trattare allo stesso modo una porta seriale USB/Wokwi e una connessione Wi-Fi UDP.
    """

    def __init__(self, host: str, port: int):
        self.addr = (host, port) # Tupla (IP_destinazione, Porta_UDP)
        # Crea un socket IPv4 (AF_INET) di tipo datagramma senza connessione (SOCK_DGRAM = UDP)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def write(self, data: bytes):
        # Invia i byte direttamente all'ESP32 via Wi-Fi
        self.sock.sendto(data, self.addr)

    def close(self):
        # Chiude il socket alla terminazione del nodo
        self.sock.close()


class WokwiBridge(Node):
    """
    Nodo ponte (Bridge) e arbitro dei comandi:
    1. Riceve i comandi dalla guida autonoma (/cmd_vel_auto) e dalla tastiera (/cmd_vel_manual).
    2. Dà sempre precedenza assoluta alla tastiera se attiva.
    3. Inoltra il comando vincente sia a Gazebo (/cmd_vel) sia all'ESP32 (via Seriale/Wokwi o UDP).
    4. Monitora i 3 ultrasuoni e l'IMU per accendere il LED di allarme sull'ESP32.
    """

    def __init__(self):
        super().__init__('wokwi_bridge')

        # Parametro ROS 2 configurabile da launch file: definisce dove inviare i dati all'ESP32
        # Esempi: 'rfc2217://localhost:4000' (Wokwi), '/dev/ttyUSB0' (cavo), 'udp://192.168.1.X:4210' (Wi-Fi)
        self.declare_parameter('wokwi_url', 'rfc2217://localhost:4000')
        self.url = (
            self.get_parameter('wokwi_url').get_parameter_value().string_value
        )

        self.transport = None # Connessione attiva (Seriale o UDP), inizialmente non aperta

        # Flag booleani di allarme per i 3 sensori ad ultrasuoni e l'assetto IMU
        self.obstacle_front = False
        self.obstacle_left = False
        self.obstacle_right = False
        self.imu_tilt_alarm = False

        self.last_warn_time = 0.0 # Timestamp per limitare la frequenza dei log di avviso (anti-spam)

        # Variabili per il multiplexing (arbitraggio) tra guida manuale e guida autonoma
        self.last_manual_time = 0.0 # Istante dell'ultimo comando ricevuto da tastiera
        self.manual_timeout = 0.50  # Dopo 500 ms senza tasti premuti, restituisce il controllo all'autonomo
        self.manual_active = False  # Stato attuale della modalità manuale

        # Publisher verso Gazebo: pubblica il comando finale sul topic letto dal plugin DiffDrive
        self.pub_gz_cmd = self.create_publisher(Twist, '/cmd_vel', 10)

        # Subscriber per i comandi generati dal nodo C++ RoverController
        self.sub_auto = self.create_subscription(
            Twist, '/cmd_vel_auto', self.auto_cmd_callback, 10
        )

        # Subscriber per i comandi generati dal nodo teleop_keyboard (ha la precedenza)
        self.sub_manual = self.create_subscription(
            Twist, '/cmd_vel_manual', self.manual_cmd_callback, 10
        )

        # Subscriber ai 3 sensori ad ultrasuoni (usano qos_profile_sensor_data per compatibilità con Gazebo)
        self.sub_us_front = self.create_subscription(
            LaserScan, '/us_front/scan', self.us_front_callback, qos_profile_sensor_data
        )
        self.sub_us_left = self.create_subscription(
            LaserScan, '/us_left/scan', self.us_left_callback, qos_profile_sensor_data
        )
        self.sub_us_right = self.create_subscription(
            LaserScan, '/us_right/scan', self.us_right_callback, qos_profile_sensor_data
        )

        # Subscriber al sensore IMU
        self.sub_imu = self.create_subscription(
            Imu, '/imu', self.imu_callback, qos_profile_sensor_data
        )

        # Tenta subito di aprire il canale di comunicazione verso l'ESP32
        self.connect()

    def connect(self):
        """Apre (o riapre in caso di caduta) la connessione Seriale/Wokwi oppure UDP."""
        if self.transport is not None:
            return True # Già connesso

        try:
            if self.url.startswith('udp://'):
                # Modalità Wi-Fi UDP: estrae IP e porta dall'URL
                parsed = urlparse(self.url)
                host = parsed.hostname or '127.0.0.1'
                port = parsed.port or 4210
                self.transport = UdpTransport(host, port)
                self.get_logger().info(f'Pronto invio UDP verso {host}:{port}')
            else:
                # Modalità Seriale fisica (/dev/ttyUSB0) o simulata via rete (rfc2217:// per Wokwi)
                self.transport = serial.serial_for_url(
                    self.url, baudrate=115200, timeout=0.1
                )
                self.get_logger().info(f'Connesso a Wokwi/Serial su {self.url}')
            return True
        except Exception as e:
            # Se Wokwi o la seriale non sono ancora pronti, avvisa ogni 3 secondi senza bloccare il nodo
            now = time.time()
            if now - self.last_warn_time > 3.0:
                self.get_logger().warn(f'In attesa su {self.url}: {e}')
                self.last_warn_time = now
            self.transport = None
            return False

    def _check_obstacle(self, msg: LaserScan, threshold: float) -> bool:
        """Metodo helper: filtra le letture valide del cono ultrasuoni e verifica se c'è un ostacolo sotto soglia."""
        valid = [
            r for r in msg.ranges
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max
        ]
        return min(valid) < threshold if valid else False

    def us_front_callback(self, msg: LaserScan):
        """Callback sensore anteriore centrale: soglia allarme a 0.90 m."""
        self.obstacle_front = self._check_obstacle(msg, 0.90)

    def us_left_callback(self, msg: LaserScan):
        """Callback sensore anteriore sinistro: soglia allarme a 0.75 m."""
        self.obstacle_left = self._check_obstacle(msg, 0.75)

    def us_right_callback(self, msg: LaserScan):
        """Callback sensore anteriore destro: soglia allarme a 0.75 m."""
        self.obstacle_right = self._check_obstacle(msg, 0.75)

    def imu_callback(self, msg: Imu):
        """Callback sensore IMU: converte il quaternione in Roll/Pitch e controlla il rischio ribaltamento."""
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w

        # Normalizza il quaternione
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm > 1e-6:
            qx /= norm
            qy /= norm
            qz /= norm
            qw /= norm

            # Calcolo angolo di Rollio (inclinazione laterale)
            sinr_cosp = 2.0 * (qw * qx + qy * qz)
            cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
            roll = math.atan2(sinr_cosp, cosr_cosp)

            # Calcolo angolo di Beccheggio (inclinazione avanti/indietro)
            sinp = 2.0 * (qw * qy - qz * qx)
            pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

            # Attiva l'allarme se l'inclinazione supera ~25.7 gradi (0.45 radianti)
            self.imu_tilt_alarm = (abs(roll) > 0.45) or (abs(pitch) > 0.45)

    def manual_cmd_callback(self, msg: Twist):
        """Riceve comandi dalla tastiera: ha SEMPRE la precedenza assoluta."""
        self.last_manual_time = time.time() # Aggiorna il timer di attività manuale
        if not self.manual_active:
            self.manual_active = True
            self.get_logger().info('Modalità MANUALE (Tastiera attiva)')

        # Inoltra immediatamente sia a Gazebo che all'ESP32
        self.pub_gz_cmd.publish(msg)
        self.send_to_esp32(msg)

    def auto_cmd_callback(self, msg: Twist):
        """Riceve comandi dall'algoritmo autonomo C++."""
        # Se l'utente ha usato la tastiera negli ultimi 0.40s, ignora i comandi autonomi
        if (time.time() - self.last_manual_time) < self.manual_timeout:
            return

        # Segnala a log il ritorno alla guida autonoma una sola volta
        if self.manual_active:
            self.manual_active = False
            self.get_logger().info('Ritorno in modalità Automatica')

        # Inoltra i comandi autonomi sia a Gazebo che all'ESP32
        self.pub_gz_cmd.publish(msg)
        self.send_to_esp32(msg)

    def send_to_esp32(self, msg: Twist):
        """Formatta e spedisce il pacchetto ASCII 'linear_x,angular_z,ostacolo\\n' all'ESP32."""
        if not self.connect():
            return

        # Il bit 'obstacle' (1 o 0) pilota il LED onboard dell'ESP32 (GPIO 2)
        obstacle = 1 if (
            self.obstacle_front
            or self.obstacle_left
            or self.obstacle_right
            or self.imu_tilt_alarm
        ) else 0

        # Costruisce la stringa attesa dalla funzione elabora_comando() sul firmware ESP32
        payload = f'{msg.linear.x:.3f},{msg.angular.z:.3f},{obstacle}\n'

        try:
            self.transport.write(payload.encode('ascii'))
        except Exception as e:
            # In caso di disconnessione improvvisa, chiude e azzera transport per riconnettersi al ciclo dopo
            self.get_logger().warn(f'Errore invio dati ({e}), riconnessione...')
            try:
                self.transport.close()
            except Exception:
                pass
            self.transport = None

    def stop_rover(self):
        """Invia un comando di arresto di emergenza all'ESP32 prima di chiudere il nodo."""
        if self.transport is not None:
            try:
                self.transport.write(b'0.000,0.000,0\n')
                self.transport.close()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = WokwiBridge()
    try:
        rclpy.spin(node) # Mantiene il nodo in esecuzione continua
    except KeyboardInterrupt:
        pass # Gestisce  Ctrl+C senza stampare errori
    finally:
        # Garantisce che i motori del rover fisico si fermino sempre alla chiusura del programma
        node.stop_rover()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
