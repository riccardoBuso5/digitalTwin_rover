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

        self.sub_cmd = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )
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
                    self.url, baudrate=115200, timeout=0.1, write_timeout=0.1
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

    def cmd_vel_callback(self, msg: Twist):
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