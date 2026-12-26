#!/usr/bin/env python3
"""Offline fallback for twist_mux: e_stop lock > teleop (0.5s) > navigation (0.5s) -> /cmd_vel_mux."""
import time
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


class TwistMuxFallback(Node):
    def __init__(self):
        super().__init__('twist_mux')
        self.estop = False
        self.teleop = self.nav = (-float('inf'), Twist())
        self.timeout = 0.5
        self.last_zero_sent = True
        self.pub = self.create_publisher(Twist, '/cmd_vel_mux', 10)
        self.create_subscription(Twist, '/cmd_vel_teleop', self.on_teleop, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self.on_nav, 10)
        self.create_subscription(
            Bool, '/e_stop', self.on_estop,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_timer(1.0 / 30.0, self.tick)

    def on_estop(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            # Unlock is not a motion request, even within the 0.5 s input timeout.
            self.teleop = self.nav = (-float('inf'), Twist())
            self.pub.publish(Twist())
            self.last_zero_sent = True

    def on_teleop(self, msg):
        if self.estop:
            return
        self.teleop = (time.monotonic(), msg)
        self.tick()

    def on_nav(self, msg):
        if not self.estop:
            self.nav = (time.monotonic(), msg)

    def tick(self):
        if self.estop:
            return
        now = time.monotonic()
        if now - self.teleop[0] <= self.timeout:
            self.pub.publish(self.teleop[1])
            self.last_zero_sent = False
        elif now - self.nav[0] <= self.timeout:
            self.pub.publish(self.nav[1])
            self.last_zero_sent = False
        elif not self.last_zero_sent:
            self.pub.publish(Twist())
            self.last_zero_sent = True


def main():
    rclpy.init()
    node = TwistMuxFallback()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
