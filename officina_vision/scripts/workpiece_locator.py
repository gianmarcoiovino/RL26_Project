#!/usr/bin/env python3
"""Posa della lamiera sul banco dalla camera fissa, senza marker (Step 5b): server di /locate_workpiece.

Camera RGB-D eye-to-hand sopra la zona A (overhead_camera, 1.84 m, verso il basso). Per ogni goal:
  1. raccoglie n_frames coppie RGB + profondita' con lo stesso stamp (arrivate dopo il goal);
  2. per ogni coppia, sagoma della lamiera dall'RGB: pixel "bianchi" (min(R, G, B) > white_threshold;
     lamiera ~254, banco ~200, tappetino verde ~100-165), apertura/chiusura morfologica, contorni
     esterni; tiene il contorno con area attesa (+- area_tol) e rapporto dei lati atteso (+- aspect_tol);
     minAreaRect -> centro e direzione del lato lungo;
  3. Z = mediana della profondita' dentro la sagoma (erosa); scartata se lontana dalla Z attesa
     (camera - superficie della lamiera) piu' di depth_tol;
  4. de-proiezione pinhole del centro e di un punto sul lato lungo: X = (u - cx) Z / fx, Y = (v - cy) Z / fy,
     poi tf2 world <- frame ottico -> x, y, z, yaw (modulo pi) in world;
  5. mediana di x, y, z sulle coppie, yaw come media circolare di 2*yaw.
Result: posa in world; riga in logs/step5b_vision.csv con l'errore rispetto a `ign model` (verita').
Immagine con sagoma e asse: ~/debug (rqt_image_view).

Lanciato da vision.launch.py, che passa workpiece_size e surface_z da workpiece.yaml.
Prova:  ros2 action send_goal /locate_workpiece officina_interfaces/action/LocateWorkpiece "{label: prova}"
"""
import csv
import math
import os
import subprocess
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from officina_interfaces.action import LocateWorkpiece
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener


def wrap_half(a):
    """Angolo modulo pi in [-pi/2, pi/2) (lamiera simmetrica)."""
    return (a + math.pi / 2) % math.pi - math.pi / 2


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def ground_truth(model):
    """(x, y, z, yaw) del modello in world da `ign model -m <model> -p`; None se non si legge."""
    try:
        out = subprocess.run(['ign', 'model', '-m', model, '-p'], capture_output=True,
                             text=True, timeout=30).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    lines = out.splitlines()
    for i, line in enumerate(lines):
        if 'XYZ' in line and i + 2 < len(lines):
            xyz = [float(v) for v in lines[i + 1].strip().strip('[]').split()]
            rpy = [float(v) for v in lines[i + 2].strip().strip('[]').split()]
            return xyz[0], xyz[1], xyz[2], rpy[2]
    return None


def detect(rgb, depth, K, R, t, size, surface_z, p):
    """Una coppia RGB (HxWx3 uint8) + profondita' (HxW float32, m) -> (x, y, z, yaw, info) o (None, motivo).

    K = (fx, fy, cx, cy); R, t = rotazione e traslazione world <- frame ottico.
    """
    fx, fy, cx, cy = K
    lx, ly = size[0], size[1]
    # Z attesa: distanza lungo l'asse ottico dal piano z = surface_z (asse ottico = R[:, 2])
    z_exp = (surface_z - t[2]) / R[2, 2]
    area_exp = lx * ly * fx * fy / z_exp ** 2

    mask = (rgb.min(axis=2) > p['white_threshold']).astype(np.uint8) * 255
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    best = None
    for c in contours:
        a = cv2.contourArea(c)
        if abs(a / area_exp - 1.0) > p['area_tol']:
            continue
        rect = cv2.minAreaRect(c)
        w, h = rect[1]
        if min(w, h) <= 0 or abs(max(w, h) / min(w, h) / (lx / ly) - 1.0) > p['aspect_tol']:
            continue
        if best is None or abs(a - area_exp) < abs(best[1] - area_exp):
            best = (c, a, rect)
    if best is None:
        return None, 'lamiera non trovata'
    c, area, rect = best

    # Z: mediana della profondita' dentro la sagoma erosa (lontano dai bordi)
    m = np.zeros(mask.shape, np.uint8)
    cv2.drawContours(m, [c], -1, 255, cv2.FILLED)
    m = cv2.erode(m, np.ones((9, 9), np.uint8))
    vals = depth[(m > 0) & np.isfinite(depth)]
    if vals.size < 50:
        return None, 'profondita\' non valida'
    z = float(np.median(vals))
    if abs(z - z_exp) > p['depth_tol']:
        return None, f'profondita\' non coerente ({z:.3f} m, attesa {z_exp:.3f})'

    # centro e direzione del lato lungo (dai 4 vertici: indipendente dalla convenzione dell'angolo)
    box = cv2.boxPoints(rect)
    e1, e2 = box[1] - box[0], box[2] - box[1]
    d = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
    d = d / np.linalg.norm(d)
    uv = np.array(rect[0], float)

    def to_world(u, v):
        pc = np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])
        return R @ pc + t

    p0 = to_world(*uv)
    p1 = to_world(*(uv + 50.0 * d))
    yaw = wrap_half(math.atan2(p1[1] - p0[1], p1[0] - p0[0]))
    return (p0[0], p0[1], p0[2], yaw, (c, box, uv, d, area, area_exp)), ''


def combine(meas):
    """Mediana di x, y, z; yaw come media circolare di 2*yaw (modulo pi)."""
    a = np.array([m[:3] for m in meas])
    x, y, z = np.median(a, axis=0)
    two = np.array([2 * m[3] for m in meas])
    yaw = wrap_half(0.5 * math.atan2(np.sin(two).mean(), np.cos(two).mean()))
    return float(x), float(y), float(z), float(yaw)


class WorkpieceLocator(Node):
    PARAMS = dict(
        image_topic='/overhead_camera/image', depth_topic='/overhead_camera/depth_image',
        info_topic='/overhead_camera/camera_info', world_frame='world',
        n_frames=5, timeout=5.0, white_threshold=230, area_tol=0.35, aspect_tol=0.25,
        depth_tol=0.015, model='workpiece',
        csv_path='~/ros2_ws/src/officina_project/logs/step5b_vision.csv')

    def __init__(self):
        super().__init__('workpiece_locator')
        for name, default in self.PARAMS.items():
            self.declare_parameter(name, default)
        self.p = {n: self.get_parameter(n).value for n in self.PARAMS}
        # Dal launch (workpiece.yaml, unica fonte di verita'): NON nello yaml del nodo.
        self.declare_parameter('workpiece_size', [0.30, 0.20, 0.03])
        self.declare_parameter('surface_z', 0.83)
        self.size = list(self.get_parameter('workpiece_size').value)
        self.surface_z = float(self.get_parameter('surface_z').value)
        p = self.p

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Subscriber in un gruppo esclusivo, action in un gruppo rientrante (come visual_dock):
        # l'execute aspetta i frame mentre i subscriber continuano a riceverli.
        cams = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Image, p['image_topic'], self.on_rgb, 5, callback_group=cams)
        self.create_subscription(Image, p['depth_topic'], self.on_depth, 5, callback_group=cams)
        self.create_subscription(CameraInfo, p['info_topic'], self.on_info, 1, callback_group=cams)
        self.debug_pub = self.create_publisher(Image, '~/debug', 1)
        self.K = None
        self.collect = False
        self.rgb, self.depth, self.pairs = {}, {}, []
        self.busy = False
        self.server = ActionServer(
            self, LocateWorkpiece, 'locate_workpiece', execute_callback=self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(
            f'lamiera {self.size} m, superficie z {self.surface_z:.3f}; soglia {p["white_threshold"]}, '
            f'{p["n_frames"]} frame per goal')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ camera
    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_rgb(self, msg):
        if self.collect:
            self.rgb[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = msg
            self.pair()

    def on_depth(self, msg):
        if self.collect:
            self.depth[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = msg
            self.pair()

    def pair(self):
        """Accoppia RGB e profondita' con lo stesso stamp (la rgbd_camera li pubblica insieme)."""
        for key in list(self.rgb):
            if key in self.depth:
                self.pairs.append((self.rgb.pop(key), self.depth.pop(key)))
        for buf in (self.rgb, self.depth):              # niente accumulo se uno dei due manca
            while len(buf) > 10:
                buf.pop(next(iter(buf)))

    @staticmethod
    def to_arrays(rgb_msg, depth_msg):
        h, w = rgb_msg.height, rgb_msg.width
        rgb = np.frombuffer(rgb_msg.data, np.uint8).reshape(h, rgb_msg.step)[:, :3 * w].reshape(h, w, 3)
        if rgb_msg.encoding == 'bgr8':
            rgb = rgb[:, :, ::-1]
        depth = np.frombuffer(depth_msg.data, np.float32).reshape(
            depth_msg.height, depth_msg.step // 4)[:, :depth_msg.width]
        return np.ascontiguousarray(rgb), depth

    # ------------------------------------------------------------------ action
    def on_goal(self, _goal):
        if self.busy:
            self.get_logger().warn('goal rifiutato: misura gia\' in corso')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def execute(self, goal_handle):
        p, log = self.p, self.get_logger()
        label = goal_handle.request.label or 'vis'
        res = LocateWorkpiece.Result()
        t0 = self.now_s()
        # 1. coppie nuove (arrivate dopo il goal)
        self.rgb, self.depth, self.pairs = {}, {}, []
        self.collect = True
        fb = LocateWorkpiece.Feedback()
        while (rclpy.ok() and len(self.pairs) < p['n_frames'] and self.now_s() - t0 < p['timeout']
               and not goal_handle.is_cancel_requested):
            fb.n_frames = len(self.pairs)
            goal_handle.publish_feedback(fb)
            time.sleep(0.05)
        self.collect = False
        pairs = list(self.pairs)

        reason, meas, last = '', [], None
        if goal_handle.is_cancel_requested:
            reason = 'annullato'
        elif not pairs or self.K is None:
            reason = 'nessuna immagine'
        else:
            try:
                tf = self.tf_buffer.lookup_transform(p['world_frame'], pairs[0][0].header.frame_id, Time())
            except Exception as e:                       # noqa: BLE001 (tf2: diverse eccezioni)
                tf, reason = None, f'TF non disponibile: {e}'
            if tf is not None:
                R = quat_to_R(tf.transform.rotation)
                tr = tf.transform.translation
                t = np.array([tr.x, tr.y, tr.z])
                for rgb_msg, depth_msg in pairs:
                    rgb, depth = self.to_arrays(rgb_msg, depth_msg)
                    out, why = detect(rgb, depth, self.K, R, t, self.size, self.surface_z, p)
                    if out is None:
                        reason = why
                    else:
                        meas.append(out[:4])
                        last = (rgb, out[4])
        duration = self.now_s() - t0
        gt = ground_truth(p['model'])
        if meas:
            x, y, z, yaw = combine(meas)
            res.success, res.message = True, ''
            res.x, res.y, res.z, res.yaw = x, y, z, yaw
            log.info(f'[{label}] lamiera in ({x:.4f}, {y:.4f}), z {z:.4f}, yaw {math.degrees(yaw):.2f} deg '
                     f'({len(meas)}/{len(pairs)} frame)')
            self.publish_debug(*last)
        else:
            res.success, res.message = False, reason
            log.error(f'[{label}] FALLITO: {reason} ({len(pairs)} coppie in {duration:.1f} s)')
        res.n_frames, res.duration = len(meas), float(duration)
        self.report(label, res, gt)

        self.busy = False
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif res.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return res

    # ------------------------------------------------------------------ uscite
    def publish_debug(self, rgb, info):
        c, box, uv, d, area, area_exp = info
        img = np.ascontiguousarray(rgb.copy())
        cv2.drawContours(img, [c], -1, (255, 0, 0), 1)
        cv2.polylines(img, [np.int32(box)], True, (0, 0, 255), 1)
        a = tuple(int(v) for v in uv)
        b = tuple(int(v) for v in uv + 60 * d)
        cv2.line(img, a, b, (255, 0, 255), 2)
        cv2.circle(img, a, 3, (255, 0, 255), -1)
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'overhead_camera_optical_frame'
        msg.height, msg.width = img.shape[:2]
        msg.encoding, msg.step = 'rgb8', 3 * img.shape[1]
        msg.data = img.tobytes()
        self.debug_pub.publish(msg)

    def report(self, label, res, gt):
        """Errore rispetto a ign model (verita') a terminale e riga nel CSV."""
        row_gt = [''] * 8
        if gt is not None:
            gx, gy, gz, gyaw = gt
            gs = gz + self.size[2] / 2                     # centro del modello -> faccia superiore
            row_gt[:4] = [f'{gx:.4f}', f'{gy:.4f}', f'{gs:.4f}', f'{math.degrees(wrap_half(gyaw)):.3f}']
            if res.success:
                ex, ey, ez = res.x - gx, res.y - gy, res.z - gs
                eyaw = wrap_half(res.yaw - gyaw)
                row_gt[4:] = [f'{1000 * ex:.2f}', f'{1000 * ey:.2f}', f'{1000 * ez:.2f}',
                              f'{math.degrees(eyaw):.3f}']
                print(f'vera ({gx:.4f}, {gy:.4f}), z {gs:.4f}, yaw {math.degrees(wrap_half(gyaw)):.2f} deg'
                      f'  -> ERRORE x {1000 * ex:.1f} mm  y {1000 * ey:.1f} mm  z {1000 * ez:.1f} mm  '
                      f'yaw {math.degrees(eyaw):.2f} deg', flush=True)
        row = [f'{res.x:.4f}', f'{res.y:.4f}', f'{res.z:.4f}', f'{math.degrees(res.yaw):.3f}'] \
            if res.success else [''] * 4
        path = os.path.expanduser(self.p['csv_path'])
        os.makedirs(os.path.dirname(path), exist_ok=True)
        new = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['run', 'label', 'esito', 'motivo', 'x', 'y', 'z', 'yaw_deg', 'n_frames',
                            'x_vero', 'y_vero', 'z_vero', 'yaw_vero_deg', 'err_x_mm', 'err_y_mm',
                            'err_z_mm', 'err_yaw_deg', 'tempo_sim_s'])
            w.writerow([datetime.now().strftime('%Y%m%d_%H%M%S'), label,
                        'SUCCEEDED' if res.success else 'FAILED', res.message, *row, res.n_frames,
                        *row_gt, f'{res.duration:.2f}'])


def main():
    rclpy.init()
    node = WorkpieceLocator()
    node.get_logger().info('server /locate_workpiece pronto')
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
