#!/usr/bin/env python3
"""Verifica statica del rilevamento del tag di docking (Step 4c.1).

Con il fra2mo FERMO e docking.launch.py attivo:
  1. raccoglie n_samples pose del tag da aruco_ros single (/aruco_single/pose, in base_footprint)
     e conta i frame della camera nello stesso tempo (camera_info): tasso di rilevamento =
     frame con il tag (timestamp distinti delle pose) / frame della camera;
  2. legge la posa vera del fra2mo con `ign model -m fra2mo -p` (ground truth);
  3. calcola dove DOVREBBE stare il tag nel frame del robot (posizione e normale note in world,
     da docking.yaml) e lo confronta con la misura media;
  4. stampa gli errori e aggiunge una riga al CSV.

Errori (frame base_footprint, sul piano):
  distanza = lungo la linea di vista robot -> tag; laterale = perpendicolare;
  yaw = angolo tra normale misurata e normale vera del tag (media e deviazione standard per frame);
  laterale al DOCK = dock_distance * sin(yaw medio): quanto sbaglierebbe il docking per lo yaw.
L'asse della posa di aruco_ros che fa da normale del tag viene riconosciuto e stampato.

  ros2 run officina_navigation dock_tag_check.py --ros-args --params-file \
    $(ros2 pkg prefix officina_navigation)/share/officina_navigation/config/docking.yaml -p label:=dock
"""
import csv
import math
import os
import subprocess
import time
from datetime import datetime

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def ground_truth(model):
    """(x, y, z), (roll, pitch, yaw) del modello in world da `ign model -m <model> -p`."""
    out = subprocess.run(['ign', 'model', '-m', model, '-p'], capture_output=True,
                         text=True, timeout=30).stdout
    lines = out.splitlines()
    for i, line in enumerate(lines):
        if 'XYZ' in line and i + 2 < len(lines):
            xyz = [float(v) for v in lines[i + 1].strip().strip('[]').split()]
            rpy = [float(v) for v in lines[i + 2].strip().strip('[]').split()]
            return xyz, rpy
    raise RuntimeError(f'ign model: posa di {model} non trovata. Output:\n{out}')


def angle2(a, b):
    """Angolo con segno da a a b (vettori 2D)."""
    return math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])


class TagCheck(Node):
    def __init__(self):
        super().__init__('dock_tag_check')
        self.declare_parameter('label', 'prova')
        self.declare_parameter('pose_topic', '/aruco_single/pose')
        self.declare_parameter('camera_info_topic', '/fra2mo/camera/camera_info')
        self.declare_parameter('n_samples', 30)
        self.declare_parameter('timeout', 120.0)
        self.declare_parameter('model', 'fra2mo')
        self.declare_parameter('tag_xyz', [4.7889, -0.60, 0.15])
        self.declare_parameter('tag_normal_yaw', math.pi)
        self.declare_parameter('dock_distance', 0.839)
        self.declare_parameter('csv_path', '~/ros2_ws/src/officina_project/logs/step4c_tag_check.csv')
        self.p = {n: self.get_parameter(n).value for n in (
            'label', 'pose_topic', 'camera_info_topic', 'n_samples', 'timeout', 'model', 'tag_xyz',
            'tag_normal_yaw', 'dock_distance', 'csv_path')}
        self.poses = []
        self.frames = set()
        self.collecting = False
        self.create_subscription(PoseStamped, self.p['pose_topic'], self.on_pose, 10)
        self.create_subscription(CameraInfo, self.p['camera_info_topic'], self.on_info,
                                 qos_profile_sensor_data)

    def on_pose(self, msg):
        if self.collecting:
            self.poses.append(msg)

    def on_info(self, msg):
        if self.collecting:
            self.frames.add((msg.header.stamp.sec, msg.header.stamp.nanosec))


def main():
    rclpy.init()
    node = TagCheck()
    p = node.p
    log = node.get_logger()

    # attesa del primo rilevamento, poi raccolta di n_samples pose
    log.info(f"attendo {p['n_samples']} pose su {p['pose_topic']} (robot fermo) ...")
    node.collecting = True
    t0 = time.monotonic()
    while rclpy.ok() and len(node.poses) < p['n_samples'] and time.monotonic() - t0 < p['timeout']:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.collecting = False
    poses = node.poses
    if not poses:
        log.error(f"nessuna posa del tag in {p['timeout']:.0f} s: tag non rilevato "
                  f"(frame della camera: {len(node.frames)})")
        node.destroy_node()
        rclpy.shutdown()
        return
    frame = poses[0].header.frame_id
    if frame != 'base_footprint':
        log.warn(f"frame della posa = '{frame}', atteso base_footprint (reference_frame)")

    # verità: posa del robot in world -> tag atteso nel frame del robot
    (rx, ry, rz), (_, _, ryaw) = ground_truth(p['model'])
    c, s = math.cos(ryaw), math.sin(ryaw)
    R_wb = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    tag_w = np.array(p['tag_xyz'], dtype=float)
    p_exp = R_wb.T @ (tag_w - np.array([rx, ry, rz]))
    n_exp = R_wb.T @ np.array([math.cos(p['tag_normal_yaw']), math.sin(p['tag_normal_yaw']), 0.0])

    # misure
    P = np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z] for m in poses])
    Rs = [quat_to_rot(m.pose.orientation) for m in poses]
    dots = [float(Rs[0][:, k] @ n_exp) for k in range(3)]
    k = int(np.argmax(np.abs(dots)))
    sign = 1.0 if dots[k] > 0 else -1.0
    axis_name = ('-' if sign < 0 else '+') + 'xyz'[k]
    N = np.array([sign * R[:, k] for R in Rs])

    los = p_exp[:2] / np.linalg.norm(p_exp[:2])                 # linea di vista (piano)
    D = P[:, :2] - p_exp[:2]
    e_dist = D @ los
    e_lat = D[:, 0] * (-los[1]) + D[:, 1] * los[0]              # + = a sinistra della linea di vista
    e_z = P[:, 2] - p_exp[2]
    e_yaw = np.array([angle2(n_exp[:2], n[:2]) for n in N])
    yaw_mean = float(np.mean(e_yaw))
    lat_dock = p['dock_distance'] * math.sin(yaw_mean)
    dist = float(np.linalg.norm(p_exp[:2]))
    seen = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in poses}
    n_frames = max(len(node.frames), 1)
    rate = len(seen) / n_frames

    print(f"\n=== {p['label']}: robot vero ({rx:.3f}, {ry:.3f}), yaw {math.degrees(ryaw):.2f} deg; "
          f"tag a {dist:.3f} m")
    print(f"pose {len(poses)} ({len(seen)} frame distinti) su {len(node.frames)} frame della camera "
          f"({100 * min(rate, 1.0):.0f} %), "
          f"normale del tag = asse {axis_name} della posa di aruco_ros")
    print(f"errore distanza  {1000 * e_dist.mean():7.1f} mm  (sigma {1000 * e_dist.std():.1f})")
    print(f"errore laterale  {1000 * e_lat.mean():7.1f} mm  (sigma {1000 * e_lat.std():.1f})")
    print(f"errore z         {1000 * e_z.mean():7.1f} mm")
    print(f"errore yaw       {math.degrees(yaw_mean):7.2f} deg (sigma per frame "
          f"{math.degrees(e_yaw.std()):.2f})  -> laterale al DOCK {1000 * lat_dock:.1f} mm")

    path = os.path.expanduser(p['csv_path'])
    os.makedirs(os.path.dirname(path), exist_ok=True)
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['run', 'label', 'x_vero', 'y_vero', 'yaw_vero_deg', 'dist_tag_m', 'pose',
                        'frame_tag', 'frame_camera', 'asse_normale', 'err_dist_mm', 'sigma_dist_mm', 'err_lat_mm',
                        'sigma_lat_mm', 'err_z_mm', 'err_yaw_deg', 'sigma_yaw_deg',
                        'lat_al_dock_mm'])
        w.writerow([datetime.now().strftime('%Y%m%d_%H%M%S'), p['label'], f'{rx:.4f}', f'{ry:.4f}',
                    f'{math.degrees(ryaw):.3f}', f'{dist:.3f}', len(poses), len(seen), len(node.frames), axis_name,
                    f'{1000 * e_dist.mean():.2f}', f'{1000 * e_dist.std():.2f}',
                    f'{1000 * e_lat.mean():.2f}', f'{1000 * e_lat.std():.2f}',
                    f'{1000 * e_z.mean():.2f}', f'{math.degrees(yaw_mean):.3f}',
                    f'{math.degrees(e_yaw.std()):.3f}', f'{1000 * lat_dock:.2f}'])
    print(f'riga aggiunta a {path}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
