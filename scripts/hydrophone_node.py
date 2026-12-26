#!/usr/bin/env python3
"""Hydrophone simule. Message : [x_vrai, s_estime, signal(N), reference_vibration(N)]."""
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from common import Motor, environment, mission, spin


class Hydrophone(Node):
    def __init__(self):
        super().__init__('hydrophone_node')
        self.cfg = mission()
        self.rng = np.random.default_rng(1)
        self.motor = Motor(self.rng)
        self.x, self.v, self.s = None, 0.0, 0.0
        self.pub = self.create_publisher(Float32MultiArray, '/acoustic/raw', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Float32MultiArray, '/localization/s',
                                 lambda m: setattr(self, 's', m.data[0]), 10)
        self.create_timer(0.2, self.step)

    def on_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.v = msg.twist.twist.linear.x

    def step(self):
        if self.x is None:
            return
        leak = min(abs(self.x - p) for p in self.cfg['fuites'])
        ref, noise = self.motor.window(self.v)
        signal = environment(self.rng, leak, abs(self.x - self.cfg['bruit_parasite'])) + noise
        data = np.concatenate([[self.x, self.s], signal, ref]).astype(np.float32)
        self.pub.publish(Float32MultiArray(data=data.tolist()))


if __name__ == '__main__':
    spin(Hydrophone)
