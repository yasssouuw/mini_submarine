#!/usr/bin/env python3
"""Carte HTML, GeoJSON et rapport d'essai, reecrits pendant la mission (EXG-53)."""
import json
import os

from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, String

from common import mission, spin


class MapExport(Node):
    def __init__(self):
        super().__init__('map_export')
        self.cfg = mission()
        self.dir, self.state, self.events = None, 'attente', []
        self.tp = self.pos = self.fp = self.neg = 0
        self.db, self.before = [], 0.0
        self.create_subscription(String, '/events/dir', lambda m: setattr(self, 'dir', m.data), 10)
        self.create_subscription(String, '/mission/state', lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(String, '/events', self.on_event, 10)
        self.create_subscription(Float32MultiArray, '/leak/result', self.on_result, 10)
        self.create_subscription(Float32MultiArray, '/localization/s', self.on_loc, 10)
        self.create_subscription(Float32, '/lms/attenuation_db', lambda m: self.db.append(m.data), 10)
        self.create_timer(2.0, self.write)

    def on_loc(self, msg):
        x = msg.data[0] - msg.data[1]
        if x > 0.5 and self.state == 'aller':
            self.before = max(self.before, abs(msg.data[1]) / x)

    def on_event(self, msg):
        n, s, score, image = msg.data.split(';')
        self.events.append((int(n), float(s), float(score), image))
        self.write()

    def on_result(self, msg):
        if self.state != 'aller':
            return
        d = min(abs(msg.data[3] - p) for p in self.cfg['fuites'])
        found = int(msg.data[0]) == 1
        if d < 0.3:
            self.pos += 1
            self.tp += found
        elif d > 0.8:
            self.neg += 1
            self.fp += found

    def write(self):
        if self.dir is None:
            return
        length = self.cfg['longueur']
        svg = ['<svg viewBox="-20 0 1040 160" width="100%">',
               '<rect x="0" y="60" width="1000" height="40" fill="#9fd3ff" stroke="#333"/>']
        for mark in self.cfg['reperes']:
            x = 1000 * mark / length
            svg.append(f'<line x1="{x}" y1="55" x2="{x}" y2="105" stroke="#333"/>'
                       f'<text x="{x}" y="125" text-anchor="middle">{mark:.0f} m</text>')
        rows, features, report = [], [], []
        for n, s, score, image in self.events:
            x = 1000 * s / length
            error = min((s - p for p in self.cfg['fuites']), key=abs)
            svg.append(f'<circle cx="{x}" cy="80" r="12" fill="red"/>'
                       f'<text x="{x}" y="40" text-anchor="middle">F{n} : {s:.2f} m</text>')
            img = f'<img src="{image}" width="240">' if image else '-'
            rows.append(f'<tr><td>F{n}</td><td>{s:.2f}</td><td>{score:.2f}</td><td>{img}</td></tr>')
            features.append({'type': 'Feature',
                             'geometry': {'type': 'Point', 'coordinates': [3.18 + s / 90000, 36.71]},
                             'properties': {'id': n, 'abscisse_m': s, 'score': score,
                                            'georeference': 'FICTIVE'}})
            report.append(f'Fuite {n} : {s:.2f} m (ecart {error:+.2f} m)')
        html = ('<!doctype html><meta charset="utf-8"><title>Carte des fuites</title>'
                '<body style="font-family:sans-serif;margin:2em"><h1>Carte des fuites (simulation)</h1>'
                + ''.join(svg) + '</svg><table border="1" cellpadding="6"><tr><th>ID</th>'
                '<th>Position (m)</th><th>Score</th><th>Image</th></tr>' + ''.join(rows) + '</table>')
        rate = 100 * self.tp / self.pos if self.pos else 0.0
        false = 100 * self.fp / self.neg if self.neg else 0.0
        db = sum(self.db) / len(self.db) if self.db else 0.0
        report += [f'Taux de detection (fenetres a moins de 0,3 m) : {rate:.1f} % ({self.tp}/{self.pos})',
                   f'Fausses alarmes (fenetres a plus de 0,8 m) : {false:.1f} % ({self.fp}/{self.neg})',
                   f'Attenuation moyenne des harmoniques moteurs : {db:.1f} dB',
                   f'Erreur odometrique relative max avant recalage : {100 * self.before:.1f} %',
                   'Signaux SYNTHETIQUES : ces chiffres valident la logique, pas les performances reelles.']
        for name, text in (('carte.html', html),
                           ('fuites.geojson', json.dumps({'type': 'FeatureCollection', 'features': features})),
                           ('rapport.txt', '\n'.join(report) + '\n')):
            with open(os.path.join(self.dir, name), 'w') as f:
                f.write(text)


if __name__ == '__main__':
    spin(MapExport)
