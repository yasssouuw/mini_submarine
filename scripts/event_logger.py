#!/usr/bin/env python3
"""Regroupe les fenetres 'fuite' en evenements et les stocke a bord (EXG-46)."""
import csv
import os
import struct
import time
import zlib

from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

from common import spin


def save_png(path, msg):
    if msg.encoding not in ('rgb8', 'bgr8'):
        return False
    raw = bytes(msg.data)
    rows = b''
    for y in range(msg.height):
        line = bytearray(raw[y * msg.step:y * msg.step + 3 * msg.width])
        if msg.encoding == 'bgr8':
            line[0::3], line[2::3] = line[2::3], line[0::3]
        rows += b'\x00' + bytes(line)

    def chunk(tag, body):
        return struct.pack('>I', len(body)) + tag + body + struct.pack('>I', zlib.crc32(tag + body))

    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n'
                + chunk(b'IHDR', struct.pack('>IIBBBBB', msg.width, msg.height, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b''))
    return True


class EventLogger(Node):
    def __init__(self):
        super().__init__('event_logger')
        base = os.path.expanduser(self.declare_parameter('out_dir', '~/mini_sub_results').value)
        self.dir = os.path.join(base, time.strftime('%Y%m%d_%H%M%S'))
        os.makedirs(self.dir, exist_ok=True)
        with open(os.path.join(self.dir, 'events.csv'), 'w', newline='') as f:
            csv.writer(f).writerow(['id', 'position_m', 'score', 'niveau_rms', 'image', 'horodatage'])
        self.state, self.image = 'attente', None
        self.windows, self.gap, self.count = [], 0, 0
        self.markers = MarkerArray()
        self.event_pub = self.create_publisher(String, '/events', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/events/markers', 10)
        self.dir_pub = self.create_publisher(String, '/events/dir', 10)
        self.create_subscription(String, '/mission/state', self.on_state, 10)
        self.create_subscription(Image, '/camera/snapshot', lambda m: setattr(self, 'image', m), 2)
        self.create_subscription(Float32MultiArray, '/leak/result', self.on_result, 10)
        self.create_timer(1.0, self.heartbeat)
        self.get_logger().info(f'Resultats dans {self.dir}')

    def heartbeat(self):
        self.dir_pub.publish(String(data=self.dir))
        self.marker_pub.publish(self.markers)

    def on_state(self, msg):
        if self.state == 'aller' and msg.data != 'aller':
            self.close()
        self.state = msg.data

    def on_result(self, msg):
        if self.state != 'aller':
            return
        cls, score, rms, _, s = msg.data
        if int(cls) == 1 and score > 0.7:
            self.windows.append((rms, score, s, self.image))
            self.gap = 0
        elif self.windows:
            self.gap += 1
            if self.gap >= 4:
                self.close()

    def close(self):
        windows, self.windows, self.gap = self.windows, [], 0
        if len(windows) < 3:
            return
        self.count += 1
        # position : barycentre des fenetres pondere par l'energie
        weight = sum(w[0] ** 4 for w in windows)
        s = sum(w[2] * w[0] ** 4 for w in windows) / weight
        peak = max(windows, key=lambda w: w[0])
        name = ''
        if peak[3] is not None:
            name = f'fuite_{self.count}.png'
            if not save_png(os.path.join(self.dir, name), peak[3]):
                name = ''
        score = sum(w[1] for w in windows) / len(windows)
        with open(os.path.join(self.dir, 'events.csv'), 'a', newline='') as f:
            csv.writer(f).writerow([self.count, f'{s:.2f}', f'{score:.2f}', f'{peak[0]:.3f}',
                                    name, time.strftime('%Y-%m-%d %H:%M:%S')])
        self.get_logger().warn(f'FUITE {self.count} detectee a {s:.2f} m (score {score:.2f})')
        self.event_pub.publish(String(data=f'{self.count};{s:.3f};{score:.3f};{name}'))
        m = Marker()
        m.header.frame_id, m.ns, m.id = 'odom', 'detections', self.count
        m.type, m.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        m.pose.position.x, m.pose.position.z, m.pose.orientation.w = s, 0.2, 1.0
        m.scale.z = 0.09
        m.color.r, m.color.g, m.color.a = 1.0, 0.8, 1.0
        m.text = f'FUITE {self.count} : {s:.2f} m'
        self.markers.markers.append(m)


if __name__ == '__main__':
    spin(EventLogger)
