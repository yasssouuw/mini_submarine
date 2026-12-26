#!/usr/bin/env python3
"""Classification normal / fuite / autre : petit reseau de neurones NumPy (EXG-15)."""
import numpy as np
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

from common import CLASSES, FS, N, environment, spin

EDGES = np.linspace(100, 5000, 25)


def features(x):
    power = np.abs(np.fft.rfft(x * np.hanning(N))) ** 2
    f = np.fft.rfftfreq(N, 1 / FS)
    bands = [power[(f >= a) & (f < b)].mean() for a, b in zip(EDGES[:-1], EDGES[1:])]
    return np.log10(np.array(bands) + 1e-6)


def train():
    rng = np.random.default_rng(0)
    X, Y = [], []
    for _ in range(450):
        for label in range(3):
            leak = rng.uniform(0, 0.5) if label == 1 else rng.uniform(1.2, 5)
            other = rng.uniform(0, 0.5) if label == 2 else rng.uniform(1.2, 5)
            x = environment(rng, leak, other)
            x += rng.uniform(0, 0.15) * rng.standard_normal(N)   # residu apres filtrage
            X.append(features(x))
            Y.append(label)
    X, Y = np.array(X), np.eye(3)[Y]
    mean, std = X.mean(0), X.std(0) + 1e-6
    X = (X - mean) / std
    w1, b1 = rng.normal(0, 0.2, (X.shape[1], 16)), np.zeros(16)
    w2, b2 = rng.normal(0, 0.2, (16, 3)), np.zeros(3)
    for _ in range(600):
        h = np.tanh(X @ w1 + b1)
        z = h @ w2 + b2
        p = np.exp(z - z.max(1, keepdims=True))
        p /= p.sum(1, keepdims=True)
        dz = (p - Y) / len(X)
        dh = (dz @ w2.T) * (1 - h ** 2)
        w2 -= 0.3 * (h.T @ dz)
        b2 -= 0.3 * dz.sum(0)
        w1 -= 0.3 * (X.T @ dh)
        b1 -= 0.3 * dh.sum(0)

    def predict(x):
        z = np.tanh((features(x) - mean) / std @ w1 + b1) @ w2 + b2
        p = np.exp(z - z.max())
        return p / p.sum()
    return predict


class Classifier(Node):
    def __init__(self):
        super().__init__('leak_classifier')
        self.predict = train()
        self.pub = self.create_publisher(Float32MultiArray, '/leak/result', 10)
        self.ready = self.create_publisher(String, '/classifier/ready', 10)
        self.create_subscription(Float32MultiArray, '/acoustic/filtered', self.on_window, 10)
        self.create_timer(0.5, lambda: self.ready.publish(String(data='ok')))
        self.last = 0
        self.get_logger().info('Classifieur entraine')

    def on_window(self, msg):
        data = np.array(msg.data, dtype=float)
        x = data[2:]
        p = self.predict(x)
        k = int(np.argmax(p))
        if k != self.last:
            self.get_logger().info(f'{CLASSES[k]} (p={p[k]:.2f}) a s={data[1]:.2f} m')
            self.last = k
        self.pub.publish(Float32MultiArray(
            data=[float(k), float(p[1]), float(x.std()), float(data[0]), float(data[1])]))


if __name__ == '__main__':
    spin(Classifier)
