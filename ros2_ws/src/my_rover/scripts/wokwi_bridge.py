#!/usr/bin/env python3
import socket
import time
from urllib.parse import urlparse

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import serial


class UdpTransport:
    """Wrapper minimalista per inviare pacchetti UDP con la stessa interfaccia di pyserial."""

    def __init__(self, host: str, port: int):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def write(self, data: bytes):
        self.sock.sendto(data, self.addr)

    def close(self):
        self.sock.close()


class WokwiBridge(Node):

    def __init__(self):
        super().__init__('wokwi_bridge')

        self.declare_parameter('wokwi_url', 'rfc2217://localhost:4000')
        self.url = (
            self.get_parameter('wokwi_url').get_parameter_value().string_value
        )

        self.transport = None
        self.obstacle_front = False
        self.obstacle_rear = False
        self.last_warn_time = 0.0

        #diamo priorità ai comandi ricevuti da tastiera 

        self.last_manual_time = 0.0
        self.manual_timeout = 0.40
        self.manual_active = False

        #pubblico su gazebo
        self.pub_gz_cmd = self.create_publisher(Twist, '/cmd_vel', 10)

        #sottoscrizione comando autonomo
        self.sub_auto = self.create_subscription(
            Twist, '/cmd_vel_auto', self.auto_cmd_callback, 10
        )

        #sottoscrizione comando manuale
        self.sub_manual = self.create_subscription(
            Twist, '/cmd_vel_manual', self.auto_cmd_callback, 10

        )

        #sensore lidar
        self.sub_front = self.create_subscription(
            LaserScan, '/front_sensor/scan', self.front_scan_callback, 10
        )
        self.sub_rear = self.create_subscription(
            LaserScan, '/rear_sensor/scan', self.rear_scan_callback, 10
        )

        self.connect()

    def connect(self):
        if self.transport is not None:
            return True

        try:
            if self.url.startswith('udp://'):
                parsed = urlparse(self.url)
                host = parsed.hostname or '127.0.0.1'
                port = parsed.port or 4210
                self.transport = UdpTransport(host, port)
                self.get_logger().info(f'Pronto invio UDP verso {host}:{port}')
            else:
                self.transport = serial.serial_for_url(
                    self.url, baudrate=115200, timeout=0.1
                )
                self.get_logger().info(f'Connesso a Wokwi/Serial su {self.url}')
            return True
        except Exception as e:
            now = time.time()
            if now - self.last_warn_time > 5.0:
                self.get_logger().warn(f'In attesa su {self.url}: {e}')
                self.last_warn_time = now
            self.transport = None
            return False

    def front_scan_callback(self, msg: LaserScan):
        valid = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max]
        self.obstacle_front = min(valid) < 0.8 if valid else False

    def rear_scan_callback(self, msg: LaserScan):
        valid = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max]
        self.obstacle_rear = min(valid) < 0.8 if valid else False

    def manual_cmd_callback(self,msg: Twist):
        """Riceve comandi dalla tastiera: ha SEMPRE la precedenza. """
        self.last_manual_time = time.time()
        if not self.manual_active:
            self.manual_active = True
            self.get_logger().info('Modalità MANUALE (Tastiera attiva)')

        self.pub_gz_cmd.publish(msg)
        self.send_to_esp32(msg)

    def auto_cmd_callback(self, msg: LaserScan):
        """RIceve comandi dall'algoritmo autonomo """
        if(time.time() - self.last_manual_time) < self.manual_timeout:
            return #ignoro l'autonomo se sto usando la tastiera

        if self.manual_active:
            self.manual_active = False
            self.get_logger().info('Ritorno in modalità Automatica')

        self.pub_gz_cmd.publish(msg)
        self.send_to_esp32(msg)

    def send_to_esp32(self, msg:Twist):
        if not self.connect():
            return
 
        obstacle = 1 if (self.obstacle_front or self.obstacle_rear) else 0
        payload = f'{msg.linear.x:.3f},{msg.angular.z:.3f},{obstacle}\n'

        try:
            self.transport.write(payload.encode('ascii'))
        except Exception as e:
            self.get_logger().warn(f'Errore invio dati ({e}), riconnessione...')
            try:
                self.transport.close()
            except Exception:
                pass
            self.transport = None

    def stop_rover(self):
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
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_rover()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()