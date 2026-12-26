#!/usr/bin/env python3
"""Filtre adaptatif NLMS : la vibration (IMU) sert de reference (EXG-13)."""
import numpy as np
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray

from common import F0, FS, N, NH, spin


class LmsFilter(Node):
    TAPS, MU = 64, 0.01

    def __init__(self):
        super().__init__('lms_filter')
        self.w = np.zeros(self.TAPS)
        self.hist = np.zeros(self.TAPS - 1)
        self.pub = self.create_publisher(Float32MultiArray, '/acoustic/filtered', 10)
        self.db = self.create_publisher(Float32, '/lms/attenuation_db', 10)
        self.create_subscription(Float32MultiArray, '/acoustic/raw', self.on_window, 10)

    def on_window(self, msg):
        data = np.array(msg.data, dtype=float)
        meta, d, ref = data[:2], data[2:2 + N], data[2 + N:]
        x = np.concatenate([self.hist, ref])
        self.hist = x[-(self.TAPS - 1):]
        out = np.empty(N)
        w = self.w
        for n in range(N):
            u = x[n:n + self.TAPS][::-1]
            out[n] = d[n] - w @ u
            w += self.MU * out[n] * u / (u @ u + 1.0)
        if ref.std() > 0.5:                       # moteurs en marche
            f = np.fft.rfftfreq(N, 1 / FS)
            peak = f[np.argmax(np.abs(np.fft.rfft(ref)))]
            f0 = peak if peak > 20 else F0
            bins = [int(round(k * f0 * N / FS)) for k in range(1, NH + 1) if k * f0 < FS / 2]
            before = np.sum(np.abs(np.fft.rfft(d))[bins] ** 2)
            after = np.sum(np.abs(np.fft.rfft(out))[bins] ** 2)
            self.db.publish(Float32(data=float(10 * np.log10(before / (after + 1e-12)))))
        self.pub.publish(Float32MultiArray(data=np.concatenate([meta, out]).astype(np.float32).tolist()))


if __name__ == '__main__':
    spin(LmsFilter)
