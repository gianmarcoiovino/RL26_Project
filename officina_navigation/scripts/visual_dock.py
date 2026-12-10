#!/usr/bin/env python3
"""Docking visivo del fra2mo sul tag 10 (Step 4c.2): PBVS (Position-Based Visual Servoing).

Nodo di prova (come nel CW3): esegue UN docking e termina. Richiede docking.launch.py
(aruco_ros single -> /aruco_single/pose in base_footprint) e Nav2 fermo (nessun goal attivo).
Pubblica direttamente su /cmd_vel: a Nav2 fermo il velocity_smoother non pubblica (velocity_timeout).

Misure (dalla posa del tag in base_footprint, normale = asse +z della posa, verificato nel 4c.1):
  r, beta = distanza e direzione del centro del tag (precise);
  alpha   = angolo polare del robot attorno al tag, dalla normale (rumoroso, ma invariante se il
            robot ruota sul posto) -> filtrato.
Errori nel frame del DOCK (asse x verso il tag):
  x_r = d - r cos(alpha)  (< 0 prima del DOCK),  y_r = -r sin(alpha),  theta_r = alpha - beta.
Stati:
  WAIT      attesa start_delay e prima posa;
  APPROACH  insegue l'asse del tag: theta_ref = -atan(k_y y_r) (sat. theta_max),
            w = k_theta (theta_ref - theta_r), v = sat(k_x |x_r|) cos(theta_ref - theta_r);
  SETTLE    fermo, media di n_avg misure di alpha;
  ALIGN     rotazione sul posto (alpha mediato fisso, beta a ogni frame), poi controllo:
            |x_r| > tol_x_final -> piccolo tratto (APPROACH o BACKUP_X); |y_r| > tol_y -> BACKUP
            (retromarcia lungo l'asse fino a x_r = -backup, stessa legge col segno invertito)
            e nuovo APPROACH, max max_retry; altrimenti DONE;
  FAIL      tag perso > lost_fail, timeout, ritentativi finiti.
A fine run: velocità zero, posa vera da `ign model`, riga in logs/step4c_docking.csv.

  ros2 run officina_navigation visual_dock.py --ros-args --params-file \
    $(ros2 pkg prefix officina_navigation)/share/officina_navigation/config/docking.yaml -p label:=tp
"""
import csv
import math
import os
import subprocess
import time
from datetime import datetime

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from officina_interfaces.action import Dock
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def quat_z_axis(q):
    """Terza colonna della matrice di rotazione (asse z della posa)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)])


def ground_truth(model):
    """(x, y, yaw) del modello in world da `ign model -m <model> -p`; None se non si legge."""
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
            return xyz[0], xyz[1], rpy[2]
    return None


class VisualDock(Node):
    PARAMS = dict(
        pose_topic='/aruco_single/pose', cmd_vel_topic='/cmd_vel',
        tag_xy=[4.7889, -0.60], tag_normal_yaw=math.pi, dock_pose=[3.95, -0.60, 0.0],
        distance_bias=0.0, v_max=0.10, v_min=0.01, k_x=0.5, w_max=0.4, k_y=4.0,
        theta_max_deg=30.0, k_theta=1.5, tau_alpha=1.0, n_avg=15, tol_x=0.003, tol_x_final=0.006,
        tol_theta_deg=0.3, tol_y=0.010, backup=0.40, max_retry=2, backup_x_speed=0.02,
        k_align=1.0, w_align_max=0.2, w_align_min=0.01, start_delay=1.5, lost_stop=0.3,
        lost_fail=2.0, timeout=120.0, model='fra2mo',
        csv_path='~/ros2_ws/src/officina_project/logs/step4c_docking.csv')

    def __init__(self):
        super().__init__('visual_dock')
        for name, default in self.PARAMS.items():
            self.declare_parameter(name, default)
        self.p = {n: self.get_parameter(n).value for n in self.PARAMS}
        p = self.p
        self.tag = np.array(p['tag_xy'], dtype=float)
        self.dock = np.array(p['dock_pose'][:2], dtype=float)
        self.d = float(np.linalg.norm(self.tag - self.dock))       # 0.839 m
        self.th_max = math.radians(p['theta_max_deg'])
        self.tol_th = math.radians(p['tol_theta_deg'])

        # Macchina a stati (subscriber + timer) in un callback group; l'action in un group
        # rientrante: con il MultiThreadedExecutor l'execute aspetta mentre il docking procede,
        # e le richieste di cancel arrivano anche durante l'execute.
        loop = MutuallyExclusiveCallbackGroup()
        self.cmd_pub = self.create_publisher(Twist, p['cmd_vel_topic'], 10)
        self.create_subscription(PoseStamped, p['pose_topic'], self.on_pose, 10, callback_group=loop)
        self.create_timer(0.05, self.watchdog, callback_group=loop)
        self.active = False                # True mentre il docking è in corso
        self.busy = False                  # True da quando un goal è accettato
        self.server = ActionServer(
            self, Dock, 'dock', execute_callback=self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.reset()

    def reset(self):
        self.state = 'WAIT'
        self.result = None                 # 'SUCCEEDED' / 'FAILED'
        self.reason = ''
        self.retry = 0
        self.alpha_f = None
        self.buf = []
        self.last_meas = None              # (r, beta, alpha_raw) ultima misura
        self.last_stamp = None             # tempo (clock del nodo) dell'ultima posa
        self.last_t = None                 # stamp dell'ultima posa usata (per il filtro)
        self.t_start = None
        self.final = None                  # (x_r, y_r, theta_r, r, beta, alpha) a fine run
        self.err = (0.0, 0.0, 0.0)         # ultimi (x_r, y_r, theta_r), per il feedback
        self.cancel = False                # richiesta di cancel (gestita dal watchdog)
        
    # ------------------------------------------------------------------ misure
    def measure(self, msg):
        p = np.array([msg.pose.position.x, msg.pose.position.y])
        n = quat_z_axis(msg.pose.orientation)[:2]
        n = n / np.linalg.norm(n)
        r_raw = float(np.linalg.norm(p))
        beta = math.atan2(p[1], p[0])
        b = -p                                                     # robot visto dal tag
        alpha = math.atan2(b @ np.array([-n[1], n[0]]), b @ n)
        r = r_raw - self.p['distance_bias']                       # taratura 4c.1
        return r, beta, alpha

    def errors(self, r, beta, alpha):
        return (self.d - r * math.cos(alpha), -r * math.sin(alpha), wrap(alpha - beta))

    # ------------------------------------------------------------------ comandi
    def send(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.cmd_pub.publish(t)

    def go(self, state):
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state}')
        self.state = state
        if state == 'SETTLE':
            self.buf = []

    def finish(self, result, reason=''):
        self.send(0.0, 0.0)
        self.result, self.reason = result, reason
        if self.last_meas is not None:
            r, beta, alpha = self.last_meas
            a = self.alpha_f if self.alpha_f is not None else alpha
            self.final = (*self.errors(r, beta, a), r, beta, a)
        self.go('DONE' if result == 'SUCCEEDED' else 'FAIL')
        self.get_logger().info(f'docking {result} {reason}')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ anello
    def watchdog(self):
        if not self.active or self.result is not None:
            return
        if self.cancel:
            self.finish('FAILED', 'annullato')
            return
        now = self.now_s()
        if self.t_start is None:
            if now > 0.0:
                self.t_start = now
            return
        if now - self.t_start > self.p['timeout']:
            self.finish('FAILED', 'timeout')
            return
        if self.last_stamp is None:
            if now - self.t_start > self.p['start_delay'] + self.p['lost_fail']:
                self.finish('FAILED', 'tag mai visto')
            return
        age = now - self.last_stamp
        if age > self.p['lost_fail']:
            self.finish('FAILED', 'tag perso')
        elif age > self.p['lost_stop'] and self.state != 'WAIT':
            self.send(0.0, 0.0)

    def on_pose(self, msg):
        if not self.active or self.result is not None or self.t_start is None:
            return
        p = self.p
        now = self.now_s()
        self.last_stamp = now
        r, beta, alpha = self.measure(msg)
        self.last_meas = (r, beta, alpha)
        if not self.active or self.result is not None or self.t_start is None:
            return
        ...
        self.last_meas = (r, beta, alpha)
        self.err = self.errors(r, beta, alpha if self.alpha_f is None else self.alpha_f)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t

        if self.state == 'WAIT':
            self.alpha_f = alpha
            if now - self.t_start >= p['start_delay']:
                self.go('APPROACH')
            return

        if self.state in ('APPROACH', 'BACKUP'):
            k = clamp(dt / p['tau_alpha'], 0.0, 1.0)
            self.alpha_f = wrap(self.alpha_f + k * wrap(alpha - self.alpha_f))
            x_r, y_r, th_r = self.errors(r, beta, self.alpha_f)
            sgn = 1.0 if self.state == 'APPROACH' else -1.0
            th_ref = -sgn * clamp(math.atan(p['k_y'] * y_r), -self.th_max, self.th_max)
            w = clamp(p['k_theta'] * wrap(th_ref - th_r), -p['w_max'], p['w_max'])
            dist = -x_r if self.state == 'APPROACH' else x_r + p['backup']
            v = sgn * clamp(p['k_x'] * dist, p['v_min'], p['v_max']) * max(0.0, math.cos(th_ref - th_r))
            if dist <= p['tol_x']:
                self.send(0.0, 0.0)
                self.go('SETTLE')
            else:
                self.send(v, w)
            return

        if self.state == 'SETTLE':
            self.send(0.0, 0.0)
            self.buf.append(alpha)
            if len(self.buf) >= p['n_avg']:
                self.alpha_f = math.atan2(np.mean(np.sin(self.buf)), np.mean(np.cos(self.buf)))
                self.go('ALIGN')
            return

        if self.state == 'ALIGN':
            x_r, y_r, th_r = self.errors(r, beta, self.alpha_f)
            if abs(th_r) >= self.tol_th:
                w = clamp(-p['k_align'] * th_r, -p['w_align_max'], p['w_align_max'])
                if abs(w) < p['w_align_min']:
                    w = math.copysign(p['w_align_min'], w)
                self.send(0.0, w)
                return
            self.send(0.0, 0.0)
            self.get_logger().info(f'allineato: x_r {1000 * x_r:.1f} mm, y_r {1000 * y_r:.1f} mm, '
                                   f'theta_r {math.degrees(th_r):.2f} deg')
            if abs(x_r) > p['tol_x_final']:
                self.go('APPROACH' if x_r < 0 else 'BACKUP_X')
            elif abs(y_r) > p['tol_y'] and self.retry < p['max_retry']:
                self.retry += 1
                self.get_logger().info(f'ritentativo {self.retry}')
                self.go('BACKUP')
            elif abs(y_r) > p['tol_y']:
                self.finish('FAILED', f'ritentativi finiti, y_r {1000 * y_r:.1f} mm')
            else:
                self.finish('SUCCEEDED')
            return

        if self.state == 'BACKUP_X':
            x_r, _, _ = self.errors(r, beta, self.alpha_f)
            if x_r <= 0.0:
                self.send(0.0, 0.0)
                self.go('SETTLE')
            else:
                self.send(-p['backup_x_speed'], 0.0)

    # ------------------------------------------------------------------ esito
    def estimate_world(self):
        """Posa del robot in world ricavata dal tag (r, beta, alpha finali)."""
        if self.final is None:
            return None
        _, _, _, r, beta, alpha = self.final
        phi = self.p['tag_normal_yaw']
        ex = np.array([math.cos(phi), math.sin(phi)])
        ey = np.array([-math.sin(phi), math.cos(phi)])
        pos = self.tag + r * (math.cos(alpha) * ex + math.sin(alpha) * ey)
        to_tag = self.tag - pos
        yaw = wrap(math.atan2(to_tag[1], to_tag[0]) - beta)
        return pos[0], pos[1], yaw


    # ------------------------------------------------------------------ action
    def on_goal(self, _goal):
        if self.busy:
            self.get_logger().warn('goal rifiutato: docking già in corso')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def execute(self, goal_handle):
        p = self.p
        log = self.get_logger()
        label = goal_handle.request.label or 'dock'
        start = ground_truth(p['model'])
        if start is not None:
            log.info(f"[{label}] partenza vera ({start[0]:.3f}, {start[1]:.3f}), "
                     f"yaw {math.degrees(start[2]):.2f} deg; DOCK a {self.d:.3f} m dal tag")
        self.reset()
        self.active = True                         # da qui lavorano watchdog e on_pose
        fb = Dock.Feedback()
        while self.result is None and rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.cancel = True                 # lo gestisce il watchdog (velocità zero)
            fb.state = self.state
            fb.err_x, fb.err_y, fb.err_yaw = (float(v) for v in self.err)
            goal_handle.publish_feedback(fb)
            time.sleep(0.2)
        self.active = False
        for _ in range(3):
            self.send(0.0, 0.0)                    # il DiffDrive esegue l'ultimo comando
        t_sim = self.now_s() - self.t_start if self.t_start is not None else 0.0
        est = self.estimate_world()
        self.report(label, start, est, t_sim)

        res = Dock.Result()
        res.success = self.result == 'SUCCEEDED'
        res.message = self.reason
        if est is not None:
            res.x, res.y, res.yaw = (float(v) for v in est)
        if self.final is not None:
            res.err_x, res.err_y, res.err_yaw = (float(v) for v in self.final[:3])
        res.retries = self.retry
        res.duration = float(t_sim)
        self.busy = False
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif res.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return res

    def report(self, label, start, est, t_sim):
        """Errore vero (ign model) a terminale e riga nel CSV, come nel 4c.2."""
        p = self.p
        gt = ground_truth(p['model'])
        print(f"\n=== {label}: {self.result} {self.reason}  ritentativi {self.retry}  "
              f"tempo {t_sim:.1f} s simulati", flush=True)
        row_gt = ['', '', '', '', '', '']
        if gt is not None:
            gx, gy, gyaw = gt
            dx, dy, dyaw = p['dock_pose']
            ex, ey, eyaw = gx - dx, gy - dy, wrap(gyaw - dyaw)
            print(f"posa vera finale ({gx:.4f}, {gy:.4f}), yaw {math.degrees(gyaw):.2f} deg")
            print(f"ERRORE vs DOCK   x {1000 * ex:6.1f} mm   y {1000 * ey:6.1f} mm   "
                  f"yaw {math.degrees(eyaw):5.2f} deg")
            row_gt = [f'{gx:.4f}', f'{gy:.4f}', f'{math.degrees(gyaw):.3f}',
                      f'{1000 * ex:.2f}', f'{1000 * ey:.2f}', f'{math.degrees(eyaw):.3f}']
        row_est = ['', '', '', '', '']
        if est is not None:
            row_est = [f'{est[0]:.4f}', f'{est[1]:.4f}', f'{math.degrees(est[2]):.3f}', '', '']
            if gt is not None:
                print(f"stima dal tag    ({est[0]:.4f}, {est[1]:.4f}), yaw {math.degrees(est[2]):.2f} deg"
                      f"  -> errore stima x {1000 * (est[0] - gt[0]):.1f} mm, "
                      f"y {1000 * (est[1] - gt[1]):.1f} mm", flush=True)
                row_est[3:] = [f'{1000 * (est[0] - gt[0]):.2f}', f'{1000 * (est[1] - gt[1]):.2f}']
        row_start = ['', '', ''] if start is None else \
            [f'{start[0]:.4f}', f'{start[1]:.4f}', f'{math.degrees(start[2]):.3f}']

        path = os.path.expanduser(p['csv_path'])
        os.makedirs(os.path.dirname(path), exist_ok=True)
        new = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['run', 'label', 'esito', 'motivo', 'x0', 'y0', 'yaw0_deg', 'x', 'y',
                            'yaw_deg', 'err_x_mm', 'err_y_mm', 'err_yaw_deg', 'stima_x', 'stima_y',
                            'stima_yaw_deg', 'err_stima_x_mm', 'err_stima_y_mm', 'ritentativi',
                            'tempo_sim_s'])
            w.writerow([datetime.now().strftime('%Y%m%d_%H%M%S'), label, self.result, self.reason,
                        *row_start, *row_gt, *row_est, self.retry, f'{t_sim:.1f}'])
        print(f'riga aggiunta a {path}', flush=True)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = VisualDock()
    node.get_logger().info('server /dock pronto')
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.send(0.0, 0.0)                    # anche a Ctrl+C: robot fermo
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
