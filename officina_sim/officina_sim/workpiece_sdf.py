#!/usr/bin/env python3
"""Genera l'SDF della lamiera a partire da workpiece.yaml.

Perché generato e non scritto a mano: posizione/numero dei punti di
foratura stanno in un solo file yaml, letto sia da qui (texture dei tag
nel mondo) sia, più avanti, dal logger (ground truth per l'errore di
foratura). Una sola fonte di verità.

Uso stand-alone (stampa l'SDF):
  ros2 run officina_sim workpiece_sdf --config <workpiece.yaml>
"""
import argparse

import yaml


def load_config(path):
    with open(path, 'r') as f:
        return yaml.safe_load(f)['workpiece']


def _box_inertia(m, lx, ly, lz):
    return (m * (ly**2 + lz**2) / 12.0,
            m * (lx**2 + lz**2) / 12.0,
            m * (lx**2 + ly**2) / 12.0)


def _validate(cfg):
    lx, ly, _ = cfg['size']
    a = cfg['aruco']
    half_vis = a['marker_size'] * (6 + 2 * a['quiet_zone_modules']) / 6.0 / 2.0
    ids = [h['id'] for h in cfg['holes']]
    if len(ids) != len(set(ids)):
        raise ValueError('id dei fori duplicati')
    if 10 in ids:
        raise ValueError('id 10 riservato al tag di docking')
    for h in cfg['holes']:
        if abs(h['x']) + half_vis > lx / 2 or abs(h['y']) + half_vis > ly / 2:
            raise ValueError(f"tag id {h['id']} esce dalla lamiera")
    for i, h1 in enumerate(cfg['holes']):
        for h2 in cfg['holes'][i + 1:]:
            if (abs(h1['x'] - h2['x']) < 2 * half_vis and
                    abs(h1['y'] - h2['y']) < 2 * half_vis):
                raise ValueError(f"tag {h1['id']} e {h2['id']} sovrapposti")


def make_sdf(cfg):
    markers = cfg.get('markers', 'aruco')               # officina 5b: anche 'none'
    if markers not in ('aruco', 'none'):
        raise ValueError("markers: aruco | none")
    if markers == 'aruco':
        _validate(cfg)
    lx, ly, lz = cfg['size']
    m = cfg['mass']
    ixx, iyy, izz = _box_inertia(m, lx, ly, lz)
    r, g, b, a = cfg['color']
    mu = cfg.get('mu', 1.0)
    ar = cfg['aruco']
    vis_side = ar['marker_size'] * (6 + 2 * ar['quiet_zone_modules']) / 6.0
    tag_th = 0.0004          # spessore visual del tag (solo visual, niente collision)

    tags = []
    for h in (cfg['holes'] if markers == 'aruco' else []):   # officina 5b
        uri = ar['texture_uri'].format(id=h['id'])
        tags.append(f"""
      <visual name="tag_{h['id']}">
        <pose>{h['x']:.4f} {h['y']:.4f} {lz / 2 + tag_th / 2:.5f} 0 0 0</pose>
        <geometry><box><size>{vis_side:.4f} {vis_side:.4f} {tag_th}</size></box></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
          <pbr><metal>
            <albedo_map>{uri}</albedo_map>
            <metalness>0.0</metalness><roughness>1.0</roughness>
          </metal></pbr>
        </material>
      </visual>""")

    return f"""<?xml version="1.0"?>
<!-- GENERATO da officina_sim/workpiece_sdf.py: non modificare a mano -->
<sdf version="1.8">
  <model name="{cfg['model_name']}">
    <link name="{cfg['link_name']}">
      <inertial>
        <mass>{m}</mass>
        <inertia>
          <ixx>{ixx:.6e}</ixx><iyy>{iyy:.6e}</iyy><izz>{izz:.6e}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry><box><size>{lx} {ly} {lz}</size></box></geometry>
        <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>
      </collision>
      <visual name="visual">
        <geometry><box><size>{lx} {ly} {lz}</size></box></geometry>
        <material>
          <ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
        </material>
      </visual>{''.join(tags)}
    </link>
  </model>
</sdf>
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', required=True)
    args = ap.parse_args()
    print(make_sdf(load_config(args.config)))


if __name__ == '__main__':
    main()
