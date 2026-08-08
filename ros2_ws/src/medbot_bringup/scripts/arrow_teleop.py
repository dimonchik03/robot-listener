#!/usr/bin/env python3
"""Arrow-key teleop for /cmd_vel.

Hold an arrow key to drive (terminal auto-repeat keeps the command alive);
release and the robot stops after DEADMAN_S. Space = instant stop, q = quit.
WASD works as a fallback for terminals that swallow escape sequences.
"""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

LIN = 0.25   # m/s, matches Nav2 velocity caps
ANG = 0.45   # rad/s, pivot cap from the feasibility review
DEADMAN_S = 0.7
RATE_HZ = 15.0

HELP = """
Керування стрілками (тримайте клавішу):
  ↑ / w  — вперед        ↓ / s  — назад
  ← / a  — поворот вліво → / d  — поворот вправо
  пробіл — миттєвий стоп
  q або Ctrl+C — вихід
"""


class ArrowTeleop(Node):
    def __init__(self):
        super().__init__('arrow_teleop')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.twist = Twist()
        self.last_key_time = self.get_clock().now()

    def set_cmd(self, x, wz):
        self.twist.linear.x = x
        self.twist.angular.z = wz
        self.last_key_time = self.get_clock().now()

    def tick(self):
        elapsed = (self.get_clock().now() - self.last_key_time).nanoseconds / 1e9
        if elapsed > DEADMAN_S:
            self.twist = Twist()
        self.pub.publish(self.twist)


def read_key(timeout):
    """Return one key: 'UP'/'DOWN'/'LEFT'/'RIGHT', a char, or None."""
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        return None
    ch = sys.stdin.read(1)
    if ch != '\x1b':
        return ch
    # arrow keys arrive as ESC [ A/B/C/D
    ready, _, _ = select.select([sys.stdin], [], [], 0.02)
    if not ready:
        return ch
    if sys.stdin.read(1) != '[':
        return ch
    ready, _, _ = select.select([sys.stdin], [], [], 0.02)
    if not ready:
        return ch
    return {'A': 'UP', 'B': 'DOWN', 'C': 'RIGHT', 'D': 'LEFT'}.get(
        sys.stdin.read(1), ch)


def main():
    if not sys.stdin.isatty():
        print('arrow_teleop потребує інтерактивного терміналу (запустіть через make teleop)',
              file=sys.stderr)
        return 1

    rclpy.init()
    node = ArrowTeleop()
    print(HELP)

    old_attrs = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    try:
        while rclpy.ok():
            key = read_key(timeout=1.0 / RATE_HZ)
            if key in ('UP', 'w'):
                node.set_cmd(LIN, 0.0)
            elif key in ('DOWN', 's'):
                node.set_cmd(-LIN, 0.0)
            elif key in ('LEFT', 'a'):
                node.set_cmd(0.0, ANG)
            elif key in ('RIGHT', 'd'):
                node.set_cmd(0.0, -ANG)
            elif key == ' ':
                node.set_cmd(0.0, 0.0)
            elif key in ('q', '\x03'):
                break
            node.tick()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_attrs)
        node.pub.publish(Twist())  # stop the robot on exit
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
