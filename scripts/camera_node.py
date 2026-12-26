#!/usr/bin/env python3
"""Republie une image a 2 Hz pour l'enregistrement des evenements (EXG-43)."""
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from common import spin


class Camera(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.image = None
        self.pub = self.create_publisher(Image, '/camera/snapshot', 2)
        self.create_subscription(Image, '/camera/image_raw',
                                 lambda m: setattr(self, 'image', m), qos_profile_sensor_data)
        self.create_timer(0.5, self.step)

    def step(self):
        if self.image is not None:
            self.pub.publish(self.image)


if __name__ == '__main__':
    spin(Camera)
