#!/usr/bin/env python3
import curses
import time
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class KeyboardOverride(Node):

    def __init__(self):
        super().__init__('keyboard_override')
        self.pub = self.create_publisher(Twist, '/cmd_vel_manual', 10)


def main(stdscr):
    rclpy.init()
    node = KeyboardOverride()

    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)

    speed = 0.50
    linear_x = 0.0
    angular_z = 0.0
    last_key_time = 0.0
    hold_duration = 0.25  # Rilascio tasto -> restituisce il controllo

    try:
        while rclpy.ok():
            key = stdscr.getch()
            now = time.time()

        #q quit
        #w avanti
        #s indietro
        #d destra
        #a sinistra
        #  
            if key != -1:
                if key in (ord('q'), ord('Q'), 27):
                    #quit
                    break
                elif key in (ord('w'), ord('W'), curses.KEY_UP):
                    #avanti
                    linear_x, angular_z = speed, 0.0
                    last_key_time = now
                elif key in (ord('s'), ord('S'), curses.KEY_DOWN):
                    #indietro
                    linear_x, angular_z = -speed, 0.0
                    last_key_time = now
                elif key in (ord('a'), ord('A'), curses.KEY_LEFT):
                    #destra
                    linear_x, angular_z = 0.0, speed * 1.5
                    last_key_time = now
                elif key in (ord('d'), ord('D'), curses.KEY_RIGHT):
                    #sinitra
                    linear_x, angular_z = 0.0, -speed * 1.5
                    last_key_time = now
                elif key == ord(' '):  # Freno manuale forzato
                    #se non premo nulla, frena
                    linear_x, angular_z = 0.0, 0.0
                    last_key_time = now
                elif key in (ord('+'), ord('=')):
                    #accelera
                    speed = min(1.0, speed + 0.1)
                elif key in (ord('-'), ord('_')):
                    #decelera
                    speed = max(0.1, speed - 0.1)

            # Pubblica SOLO mentre stai premendo/tenendo premuto un tasto
            if (now - last_key_time) < hold_duration:
                msg = Twist()
                msg.linear.x = float(linear_x)
                msg.angular.z = float(angular_z)
                node.pub.publish(msg)
                mode_str = f"OVERRIDE ATTIVO -> lin={linear_x:+.2f}, ang={angular_z:+.2f}"
            else:
                mode_str = "IN ATTESA (Guida Autonoma Braitenberg attiva)"

            stdscr.erase()
            stdscr.addstr(0, 0, "=== OVERRIDE TASTIERA ROVER (ROS 2) ===")
            stdscr.addstr(2, 0, "[W/S/A/D o Frecce] Prendi il controllo manuale")
            stdscr.addstr(3, 0, "[SPAZIO]           Frena (tiene fermo finché premi)")
            stdscr.addstr(4, 0, "[+ / -]            Velocità manuale: {:.0f}%".format(speed * 100))
            stdscr.addstr(5, 0, "[Q]                Chiudi tastiera")
            stdscr.addstr(7, 0, f"Stato: {mode_str}")
            stdscr.refresh()

            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.05)  # 20 Hz

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    curses.wrapper(main)
