#!/usr/bin/env python3
"""Mission aller-retour (ou teleoperation) et publication du TF odom -> base_link."""
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from common import mission, spin


class MotorDriver(Node):
    def __init__(self):
        super().__init__('motor_driver')
        self.cfg = mission()
        self.mode = self.declare_parameter('mode', 'auto').value
        self.speed = min(max(self.declare_parameter('speed', 0.2).value, 0.083), 0.25)
        self.x = None
        self.z0 = None
        self.manual = Twist()
        self.manual_time = 0.0
        self.state = 'attente'
        self.ready = False
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/odom_raw', self.on_odom, 10)
        self.create_subscription(Twist, '/cmd_vel_manual', self.on_manual, 10)
        self.create_subscription(String, '/classifier/ready', self.on_ready, 10)
        self.create_timer(0.05, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_ready(self, _):
        self.ready = True

    def on_manual(self, msg):
        self.manual, self.manual_time = msg, self.now()

    def on_odom(self, msg):
        # L'odometrie Gazebo demarre a 0 au point de depose : c'est l'origine de la conduite.
        self.x = msg.pose.pose.position.x
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        # le repere odom est place sur l'axe de la conduite
        if self.z0 is None:
            self.z0 = msg.pose.pose.position.z
        msg.pose.pose.position.z -= self.z0
        self.odom_pub.publish(msg)
        t = TransformStamped()
        t.header = msg.header
        t.child_frame_id = 'base_link'
        p = msg.pose.pose.position
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = msg.pose.pose.orientation
        self.tf.sendTransform(t)

    def step(self):
        if self.x is None:
            return
        v = 0.0
        if self.mode == 'manual':
            self.state = 'aller'
            if self.now() - self.manual_time < 0.6:
                v = min(max(self.manual.linear.x, -0.25), 0.25)
        else:
            if self.state == 'attente' and self.ready:
                self.state = 'aller'
            if self.state == 'aller':
                v = self.speed
                if self.x >= self.cfg['fin_mission']:
                    self.state, v = 'retour', 0.0
                    self.get_logger().info('Bout atteint : marche arriere')
            elif self.state == 'retour':
                v = -self.speed
                if self.x <= 0.05:
                    self.state, v = 'termine', 0.0
                    self.get_logger().info('Mission terminee : robot recupere')
        if (self.x >= self.cfg['longueur'] and v > 0) or (self.x <= 0.0 and v < 0):
            v = 0.0
        out = Twist()
        out.linear.x = float(v)
        self.cmd.publish(out)
        self.state_pub.publish(String(data=self.state))


if __name__ == '__main__':
    spin(MotorDriver)
