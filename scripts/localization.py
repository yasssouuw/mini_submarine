#!/usr/bin/env python3
"""Abscisse curviligne : odometrie avec derive simulee, recalee sur les reperes (EXG-14)."""
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from common import mission, spin


class Localization(Node):
    def __init__(self):
        super().__init__('localization')
        self.cfg = mission()
        self.prev = None
        self.s = 0.0
        self.pub = self.create_publisher(Float32MultiArray, '/localization/s', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_odom(self, msg):
        x = msg.pose.pose.position.x
        if self.prev is None:
            self.prev = x
        dx = x - self.prev
        self.s += dx * (1 + self.cfg['erreur_odometrie'])   # glissement / etalonnage
        error_before = self.s - x
        for mark in self.cfg['reperes']:
            # detection simulee d'un repere connu (joint, vanne)
            if (self.prev - mark) * (x - mark) < 0:
                self.get_logger().info(f'Repere {mark:.0f} m : erreur {error_before:+.3f} m, recalage')
                self.s = mark + (x - mark)
        self.prev = x
        self.pub.publish(Float32MultiArray(data=[float(self.s), float(error_before)]))


if __name__ == '__main__':
    spin(Localization)
