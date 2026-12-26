#!/usr/bin/env python3
"""Regenere worlds/pipe.sdf a partir de config/mission.json."""
import json
import math
import os

root = os.path.join(os.path.dirname(__file__), '..')
cfg = json.load(open(os.path.join(root, 'config', 'mission.json')))
Z = 0.3          # hauteur de l'axe de la conduite
items = []


def box(name, x, y, z, roll, sx, sy, sz, color):
    items.append(f'<visual name="{name}"><pose>{x} {y:.4f} {z:.4f} {roll:.4f} 0 0</pose>'
                 f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
                 f'<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>')


def arc(name, x, radius, length, thick, color):
    # demi-conduite + paroi arriere : ouverte pour voir le robot
    for i, deg in enumerate(range(180, 421, 20)):
        a = math.radians(deg)
        box(f'{name}_{i}', x, radius * math.cos(a), Z + radius * math.sin(a), a - math.pi / 2,
            length, 2 * radius * math.tan(math.radians(10)) + 0.001, thick, color)


length = cfg['longueur']
for k in range(int(length) + 1):
    shade = '0.55 0.55 0.6' if k % 2 else '0.45 0.47 0.52'
    arc(f'tube{k}', k, 0.052, 1.0, 0.004, shade)
for k in range(int(length * 2)):
    arc(f'ring{k}', 0.25 + 0.5 * k, 0.0495, 0.008, 0.001, '0.2 0.22 0.25')
for k, x in enumerate(cfg['reperes']):
    arc(f'joint{k}', x, 0.049, 0.03, 0.002, '0.9 0.6 0.1')
for k, x in enumerate(cfg['fuites']):
    box(f'leak{k}', x, 0, Z - 0.049, 0, 0.04, 0.025, 0.002, '0.0 0.3 1.0')
    box(f'jet{k}', x, 0, Z - 0.085, 0, 0.008, 0.008, 0.065, '0.2 0.6 1.0')

gui_plugins = '''
    <gui fullscreen="false">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui><title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property></gz-gui>
        <engine>ogre2</engine><scene>scene</scene>
        <ambient_light>0.8 0.8 0.8</ambient_light><background_color>0.15 0.18 0.22</background_color>
        <camera_pose>0.1 -0.65 0.65 0 0.48 1.35</camera_pose>
        <camera_clip><near>0.01</near><far>100</far></camera_clip>
      </plugin>''' + ''.join(f'''
      <plugin filename="{p}" name="{p}">
        <gz-gui><property key="state" type="string">floating</property>
          <property key="width" type="double">5</property><property key="height" type="double">5</property>
          <property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>''' for p in ('GzSceneManager', 'InteractiveViewControl', 'CameraTracking',
                             'EntityContextMenuPlugin')) + '''
      <plugin filename="WorldControl" name="World control">
        <gz-gui><property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">72</property><property type="double" key="width">121</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View"><line own="left" target="left"/><line own="bottom" target="bottom"/></anchors>
        </gz-gui>
        <play_pause>true</play_pause><step>true</step><start_paused>false</start_paused>
      </plugin>
    </gui>'''

plugins = ''.join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}">{extra}</plugin>'
                  for f, n, extra in (
                      ('physics', 'Physics', ''), ('user-commands', 'UserCommands', ''),
                      ('scene-broadcaster', 'SceneBroadcaster', ''),
                      ('sensors', 'Sensors', '<render_engine>ogre2</render_engine>'),
                      ('imu', 'Imu', '')))

sdf = f'''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="pipe_world">
    <physics name="default" type="ignored"><max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor></physics>
    {plugins}
    {gui_plugins}
    <scene><ambient>0.8 0.8 0.8 1</ambient><background>0.15 0.18 0.22 1</background><shadows>false</shadows></scene>
    <light type="directional" name="sun"><pose>0 0 5 0 0 0</pose><diffuse>0.7 0.7 0.7 1</diffuse>
      <direction>0.3 0.4 -0.9</direction></light>
    <model name="conduite"><static>true</static><link name="link">
      {"".join(items)}
    </link></model>
  </world>
</sdf>
'''
open(os.path.join(root, 'worlds', 'pipe.sdf'), 'w').write(sdf)
