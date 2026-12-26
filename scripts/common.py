"""Parametres partages et modele acoustique synthetique."""
import json
import os
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from ament_index_python.packages import get_package_share_directory

FS = 10240          # Hz (EXG-40 : >= 10 kHz)
N = 2048            # fenetre de 0,2 s
F0 = 150.0          # fondamentale moteur a 0,2 m/s
NH = 10             # nombre d'harmoniques
CLASSES = ('normal', 'fuite', 'autre')


def mission():
    path = os.path.join(get_package_share_directory('mini_submarine'), 'config', 'mission.json')
    with open(path) as f:
        return json.load(f)


def band_noise(rng, f1, f2):
    spec = np.fft.rfft(rng.standard_normal(N))
    f = np.fft.rfftfreq(N, 1 / FS)
    spec[(f < f1) | (f > f2)] = 0
    x = np.fft.irfft(spec, N)
    return x / (x.std() + 1e-12)


class Motor:
    """Vibration moteur (reference IMU) et bruit correle recu par l'hydrophone."""
    PATH = np.array([0.0, 0.0, 0.0, 0.8, -0.35, 0.2, 0.0, 0.1])   # chemin corps -> hydrophone

    def __init__(self, rng):
        self.rng = rng
        self.phase = 0.0
        self.tail = np.zeros(len(self.PATH) - 1)

    def window(self, speed):
        ratio = min(abs(speed) / 0.2, 1.5)
        ref = np.zeros(N)
        if ratio > 0.05:
            step = 2 * np.pi * F0 * ratio / FS
            ph = self.phase + step * np.arange(N)
            self.phase = (self.phase + step * N) % (2 * np.pi)
            for k in range(1, NH + 1):
                ref += np.sin(k * ph + 0.7 * k) / np.sqrt(k)
        ref += 0.02 * self.rng.standard_normal(N)
        ext = np.concatenate([self.tail, ref])
        self.tail = ref[-len(self.tail):]
        return ref, np.convolve(ext, self.PATH, mode='valid')


def environment(rng, leak_distance, other_distance):
    """Bruit de fond + fuite (large bande) + parasite (ton a 3,5 kHz)."""
    x = 0.05 * rng.standard_normal(N)
    leak_amp = 0.8 / (1 + (leak_distance / 0.35) ** 4)
    if leak_amp > 0.005:
        x += leak_amp * band_noise(rng, 800, 2500)
    other_amp = 0.7 / (1 + (other_distance / 0.35) ** 4)
    if other_amp > 0.005:
        t = np.arange(N) / FS
        x += other_amp * np.sin(2 * np.pi * 3500 * t + rng.uniform(0, 6.28))
    return x


def spin(node_class):
    rclpy.init()
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():          # une vraie erreur, pas l'arret en cours
            raise
    finally:
        rclpy.try_shutdown()
