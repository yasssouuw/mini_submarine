#!/usr/bin/env python3
"""Conduite, reperes, fuites reelles et trajectoire pour RViz."""
import math

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from common import mission, spin


class Scene(Node):
    def __init__(self):
        super().__init__('scene_markers')
        self.cfg = mission()
        self.path = Path()
        self.path.header.frame_id = 'odom'
        self.pub = self.create_publisher(MarkerArray, '/scene/markers', 10)
        self.path_pub = self.create_publisher(Path, '/robot/path', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(1.0, self.publish)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if not self.path.poses or abs(p.x - self.path.poses[-1].pose.position.x) > 0.1:
            ps = PoseStamped()
            ps.header, ps.pose = msg.header, msg.pose.pose
            self.path.poses.append(ps)
            self.path_pub.publish(self.path)

    def marker(self, ident, kind, x, color):
        m = Marker()
        m.header.frame_id, m.ns, m.id, m.type = 'odom', 'scene', ident, kind
        m.pose.position.x, m.pose.orientation.w = float(x), 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = color
        return m

    def publish(self):
        out = MarkerArray()
        length = self.cfg['longueur']
        walls = self.marker(0, Marker.LINE_LIST, 0, (0.6, 0.6, 0.65, 1.0))
        walls.scale.x = 0.004
        for i in range(12):
            a = 2 * math.pi * i / 12
            y, z = 0.05 * math.cos(a), 0.05 * math.sin(a)
            walls.points += [Point(x=0.0, y=y, z=z), Point(x=length, y=y, z=z)]
        out.markers.append(walls)
        ident = 1
        for x in self.cfg['reperes']:
            m = self.marker(ident, Marker.TEXT_VIEW_FACING, x, (1.0, 1.0, 1.0, 1.0))
            m.pose.position.z, m.scale.z, m.text = -0.11, 0.06, f'{x:.0f} m'
            out.markers.append(m)
            ident += 1
        for x in self.cfg['fuites']:
            m = self.marker(ident, Marker.SPHERE, x, (0.1, 0.4, 1.0, 0.9))
            m.pose.position.z = -0.065
            m.scale.x = m.scale.y = m.scale.z = 0.05
            out.markers.append(m)
            ident += 1
        self.pub.publish(out)


if __name__ == '__main__':
    spin(Scene)
