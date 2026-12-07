#!/usr/bin/env python3
"""pd_step_test (Step 4a.6.2): risposta al gradino del PD con compensazione di gravita' g(q_d).

Scena in effort (command_interface:=effort), braccio fermo in home. Per ogni giunto di
test_joints (dal polso alla base), due mezzi gradini su /pd_gravity_controller/target:
  andata:  target = home_i + s*A   (s = verso lontano dal finecorsa piu' vicino)
  ritorno: target = home_i
ognuno lungo hold_time secondi SIMULATI (timestamp di /joint_states).

Registra /joint_states (q, qdot) e /iiwa_effort_controller/commands (tau, gia' saturata dal PD)
e calcola per ogni mezzo gradino:
  - sovraelongazione [%], tempo di assestamento nella banda +-settle_band [s],
    errore a regime [rad] (media di |e| nell'ultima finestra ss_window);
  - coppia: picco del giunto [Nm], max |tau_j| / tau_max_j su TUTTI i giunti, campioni saturati;
  - inversioni della coppia del giunto (oscillazione: con un margine di fase basso la posizione
    resta pulita ma la coppia oscilla);
  - accoppiamento: spostamento massimo degli altri giunti [rad] (solo registrato);
  - ritardo dell'anello [cicli]: dal comando che contiene il gradino al primo stato che ne mostra
    l'effetto (stima);
  - zeta stimata dalla sovraelongazione (se > 0.5 %).
Una riga per mezzo gradino in csv_path (append) e le serie in raw_csv_path (per il grafico).

Kp, Kd, giunti, home (initial_target) e scala delle coppie si leggono DAL NODO PD (servizio dei
parametri): sono quelli in uso. Limiti e coppie massime dall'URDF di /robot_description (lo
stesso di Gazebo). All'uscita (anche Ctrl+C) il target torna a home.

  ros2 run officina_control pd_step_test.py --ros-args --params-file \\
    $(ros2 pkg prefix officina_control)/share/officina_control/config/pd_step_test.yaml \\
    -p label:=provvisori
"""
import csv
import math
import os
import sys
import time
import xml.etree.ElementTree as ET
from datetime import datetime

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

SUMMARY_FIELDS = ['run', 'label', 'joint', 'phase', 'step_rad', 'kp', 'kd', 'overshoot_pct',
                  'settling_s', 'ss_err_rad', 'tau_peak_nm', 'tau_ratio_max', 'n_sat',
                  'tau_reversals', 'coupling_rad', 'delay_cycles', 'zeta_meas', 'ok']
RAW_FIELDS = ['run', 'label', 'joint', 'phase', 't_s', 'y', 'tau_nm']


# ----------------------------------------------------------------- funzioni pure (testabili)
def urdf_limits(urdf_xml, joints):
    """{giunto: (lower, upper, effort)} dall'URDF."""
    root = ET.fromstring(urdf_xml)
    out = {}
    for j in root.iter('joint'):
        name = j.get('name')
        lim = j.find('limit')
        if name in joints and lim is not None:
            out[name] = (float(lim.get('lower', 0.0)), float(lim.get('upper', 0.0)),
                         float(lim.get('effort', 0.0)))
    return out


def step_direction(home, lower, upper):
    """+1 / -1: verso lontano dal finecorsa piu' vicino."""
    return -1.0 if (upper - home) < (home - lower) else 1.0


def reversals(x, thr):
    """Inversioni di verso di x con escursione > thr (zig-zag con isteresi)."""
    if len(x) < 2 or thr <= 0.0:
        return 0
    n, trend, ref = 0, 0, x[0]
    for v in x[1:]:
        if trend == 0:
            if v - ref > thr:
                trend, ref = 1, v
            elif ref - v > thr:
                trend, ref = -1, v
        elif trend == 1:
            if v > ref:
                ref = v
            elif ref - v > thr:
                n, trend, ref = n + 1, -1, v
        else:
            if v < ref:
                ref = v
            elif v - ref > thr:
                n, trend, ref = n + 1, 1, v
    return n


def step_metrics(t, q, q_from, q_to, band, ss_window):
    """Sovraelongazione [%], tempo di assestamento [s] (inf se non assestato), errore a regime."""
    y = (q - q_from) / (q_to - q_from)
    overshoot = max(0.0, float(y.max()) - 1.0) * 100.0
    out = np.nonzero(np.abs(y - 1.0) > band)[0]
    if len(out) == 0:
        settling = 0.0
    elif out[-1] == len(y) - 1:
        settling = math.inf
    else:
        settling = float(t[out[-1] + 1])
    tail = t >= t[-1] - ss_window
    ss_err = float(np.mean(np.abs(q[tail] - q_to)))
    return overshoot, settling, ss_err, y


def zeta_from_overshoot(os_pct):
    """zeta di un secondo ordine con la stessa sovraelongazione (None se trascurabile)."""
    if os_pct < 0.5:
        return None
    lnm = math.log(os_pct / 100.0)
    return -lnm / math.sqrt(math.pi ** 2 + lnm ** 2)


def loop_delay_cycles(js_t, js_v, cmd_tag, cmd_tau, period, v_onset=1e-3):
    """Ritardo dell'anello [cicli], stima.

    cmd_tag[k] = stamp dell'ultimo /joint_states ricevuto quando e' arrivato il comando k (cioe'
    lo stato da cui il PD l'ha calcolato). Il primo comando con il salto del gradino ha tag s_k;
    il suo effetto compare nel primo stato con |qdot| > v_onset, a s_k + (d + 1) T.
    """
    if len(cmd_tau) < 2 or period <= 0.0:
        return None
    jump = np.abs(np.asarray(cmd_tau) - cmd_tau[0])
    if jump.max() <= 0.0:
        return None
    k = int(np.argmax(jump > 0.5 * jump.max()))
    s_k = cmd_tag[k]
    after = np.nonzero((js_t > s_k + 1e-9) & (np.abs(js_v) > v_onset))[0]
    if len(after) == 0:
        return None
    return int(round((js_t[after[0]] - s_k) / period)) - 1


# ----------------------------------------------------------------- nodo
class StepTest(Node):

    def __init__(self):
        super().__init__('pd_step_test')
        p = self.declare_parameter
        self.pd_node = p('pd_node', 'pd_gravity_controller').value
        self.target_topic = p('target_topic', '/pd_gravity_controller/target').value
        self.command_topic = p('command_topic', '/iiwa_effort_controller/commands').value
        self.test_joints = list(p('test_joints', ['joint_a7']).value)
        self.amp = p('amplitude', 0.1).value
        self.hold = p('hold_time', 3.0).value
        self.limit_margin = p('limit_margin', 0.35).value
        self.home_tol = p('home_tol', 1e-3).value
        self.band = p('settle_band', 0.02).value
        self.ss_window = p('ss_window', 0.5).value
        self.rev_rel = p('tau_reversal_rel', 0.1).value
        self.max_os = p('max_overshoot_pct', 10.0).value
        self.max_ts = p('max_settling_s', 1.0).value
        self.max_ss = p('max_ss_err', 1e-4).value
        self.max_tau_ratio = p('max_tau_ratio', 0.8).value
        self.max_rev = p('max_tau_reversals', 2).value
        self.wall_timeout = p('wall_timeout', 60.0).value      # [s reali] per mezzo gradino
        self.label = p('label', 'senza_nome').value             # SOLO da riga di comando
        self.csv_path = os.path.expanduser(p('csv_path', '').value)
        self.raw_path = os.path.expanduser(p('raw_csv_path', '').value)

        self.urdf = None
        self.joints = None              # dal nodo PD (read_pd_params)
        self.home = None
        self.last_stamp = None
        self.last_tau = None            # ultimo comando ricevuto (riferimento prima del gradino)
        self.q = self.v = None
        self.idx = None
        self.rec = False
        self.js_t, self.js_q, self.js_v = [], [], []
        self.cmd_tag, self.cmd_tau = [], []

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self._on_desc, latched)
        self.create_subscription(JointState, '/joint_states', self._on_js, 100)
        self.create_subscription(Float64MultiArray, self.command_topic, self._on_cmd, 100)
        self.pub = self.create_publisher(JointState, self.target_topic, 10)

    # ------------------------------------------------------------- callback
    def _on_desc(self, msg):
        self.urdf = msg.data

    def _on_js(self, msg):
        if self.joints is None:
            return
        if self.idx is None:
            try:
                self.idx = [list(msg.name).index(j) for j in self.joints]
            except ValueError:
                return
        self.last_stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self.q = np.array([msg.position[i] for i in self.idx])
        self.v = np.array([msg.velocity[i] if i < len(msg.velocity) else 0.0 for i in self.idx])
        if self.rec:
            self.js_t.append(self.last_stamp)
            self.js_q.append(self.q)
            self.js_v.append(self.v)

    def _on_cmd(self, msg):
        if self.joints is None or self.last_stamp is None or len(msg.data) != len(self.joints):
            return
        self.last_tau = np.array(msg.data)
        if self.rec:
            self.cmd_tag.append(self.last_stamp)
            self.cmd_tau.append(self.last_tau)

    # ------------------------------------------------------------- utilita'
    def spin_until(self, cond, timeout):
        t0 = time.monotonic()
        while not cond():
            if time.monotonic() - t0 > timeout:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def read_pd_params(self):
        cli = self.create_client(GetParameters, f'/{self.pd_node}/get_parameters')
        if not cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f'{self.pd_node} non attivo: scena con command_interface:=effort?')
        req = GetParameters.Request()
        req.names = ['joints', 'kp', 'kd', 'initial_target', 'effort_limit_scale']
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        if fut.result() is None:
            raise RuntimeError('parametri del PD non letti')
        v = fut.result().values
        if (v[0].type != ParameterType.PARAMETER_STRING_ARRAY or
                v[1].type != ParameterType.PARAMETER_DOUBLE_ARRAY or
                v[2].type != ParameterType.PARAMETER_DOUBLE_ARRAY or
                v[3].type != ParameterType.PARAMETER_DOUBLE_ARRAY):
            raise RuntimeError('parametri del PD di tipo inatteso')
        self.joints = list(v[0].string_array_value)
        self.kp = np.array(v[1].double_array_value)
        self.kd = np.array(v[2].double_array_value)
        self.home = np.array(v[3].double_array_value)
        scale = v[4].double_value if v[4].type == ParameterType.PARAMETER_DOUBLE else 1.0
        return scale

    def publish_target(self, names, positions):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(names)
        m.position = [float(x) for x in positions]
        self.pub.publish(m)

    # ------------------------------------------------------------- prova
    def setup(self):
        scale = self.read_pd_params()
        if not self.spin_until(lambda: self.urdf is not None, 10.0):
            raise RuntimeError('/robot_description non ricevuto')
        lim = urdf_limits(self.urdf, self.joints)
        missing = [j for j in self.joints if j not in lim]
        if missing:
            raise RuntimeError(f'limiti URDF mancanti per {missing}')
        self.lower = np.array([lim[j][0] for j in self.joints])
        self.upper = np.array([lim[j][1] for j in self.joints])
        self.tau_max = scale * np.array([lim[j][2] for j in self.joints])
        if not self.spin_until(lambda: self.q is not None, 10.0):
            raise RuntimeError('/joint_states non ricevuto')
        if not self.spin_until(lambda: self.pub.get_subscription_count() > 0, 10.0):
            raise RuntimeError(f'nessun subscriber su {self.target_topic}')
        # Il braccio deve essere fermo in home (scena appena avviata, sim_ready).
        self.spin_until(lambda: False, 0.5)
        err = np.abs(self.q - self.home).max()
        if err > self.home_tol or np.abs(self.v).max() > 0.01:
            raise RuntimeError(f'braccio non fermo in home: errore {err:.4f} rad, '
                               f'|qdot| {np.abs(self.v).max():.3f} rad/s (attendi sim_ready)')
        log = self.get_logger()
        log.info(f'label "{self.label}"; Kp {self.kp.tolist()}; Kd {self.kd.tolist()}')
        log.info('giunto     home     verso  target   margine dai finecorsa [rad]')
        self.plan = []
        for j in self.test_joints:
            if j not in self.joints:
                log.warning(f'{j} non e\' tra i giunti del PD: saltato')
                continue
            i = self.joints.index(j)
            s = step_direction(self.home[i], self.lower[i], self.upper[i])
            tgt = self.home[i] + s * self.amp
            margin = min(tgt - self.lower[i], self.upper[i] - tgt)
            ok = margin >= self.limit_margin
            log.info(f'{j:9s} {self.home[i]:7.3f}  {s:+.0f}   {tgt:7.3f}  {margin:6.3f}'
                     f'{"" if ok else "  < limit_margin: SALTATO"}')
            if ok:
                self.plan.append((i, s * self.amp))

    def half_step(self, i, q_from, q_to):
        """Un mezzo gradino del giunto i da q_from a q_to; restituisce le serie registrate."""
        self.js_t, self.js_q, self.js_v = [], [], []
        # primo comando = ultimo PRIMA del gradino (riferimento per il salto e per il ritardo)
        self.cmd_tag = [self.last_stamp] if self.last_tau is not None else []
        self.cmd_tau = [self.last_tau] if self.last_tau is not None else []
        self.rec = True
        self.publish_target([self.joints[i]], [q_to])
        ok = self.spin_until(lambda: len(self.js_t) > 1 and self.js_t[-1] - self.js_t[0] >=
                             self.hold, self.wall_timeout)
        self.rec = False
        if not ok:
            raise RuntimeError('tempo simulato fermo: Gazebo in pausa o /joint_states assente')
        return (np.array(self.js_t), np.array(self.js_q), np.array(self.js_v),
                np.array(self.cmd_tag), np.array(self.cmd_tau))

    def evaluate(self, i, phase, q_from, q_to, data, q_d_all):
        js_t, js_q, js_v, cmd_tag, cmd_tau = data
        # t = 0 all'istante del gradino (primo comando con il salto), non all'inizio della
        # registrazione: il PD puo' ricevere il target qualche ciclo dopo (primo messaggio).
        t_step = js_t[0]
        if len(cmd_tau) > 1:
            jump = np.abs(cmd_tau[:, i] - cmd_tau[0, i])
            if jump.max() > 0.0:
                t_step = max(js_t[0], cmd_tag[int(np.argmax(jump > 0.5 * jump.max()))])
        keep = js_t >= t_step
        js_t, js_q, js_v = js_t[keep], js_q[keep], js_v[keep]
        t = js_t - t_step
        os_pct, ts, ss, y = step_metrics(t, js_q[:, i], q_from, q_to, self.band, self.ss_window)
        others = [k for k in range(len(self.joints)) if k != i]
        coupling = float(np.abs(js_q[:, others] - q_d_all[others]).max())
        period = float(np.median(np.diff(js_t))) if len(js_t) > 2 else 0.0
        if len(cmd_tau):
            tau_i = cmd_tau[:, i]
            ratio = float((np.abs(cmd_tau) / self.tau_max).max())
            n_sat = int(np.sum(np.abs(cmd_tau) >= self.tau_max - 1e-6))
            tail = cmd_tag >= cmd_tag[-1] - self.ss_window
            tau_fin = float(np.mean(tau_i[tail]))
            rev = reversals(tau_i, self.rev_rel * float(np.abs(tau_i - tau_fin).max()))
            peak = float(np.abs(tau_i).max())
            delay = loop_delay_cycles(js_t, js_v[:, i], cmd_tag, tau_i, period)
        else:
            tau_i, ratio, n_sat, rev, peak, delay = np.array([]), math.nan, 0, 0, math.nan, None
        zeta = zeta_from_overshoot(os_pct)
        ok = (os_pct <= self.max_os and ts <= self.max_ts and ss <= self.max_ss and
              ratio <= self.max_tau_ratio and rev <= self.max_rev)
        row = {'joint': self.joints[i], 'phase': phase, 'step_rad': q_to - q_from,
               'kp': self.kp[i], 'kd': self.kd[i], 'overshoot_pct': round(os_pct, 3),
               'settling_s': round(ts, 4), 'ss_err_rad': f'{ss:.3e}',
               'tau_peak_nm': round(peak, 3), 'tau_ratio_max': round(ratio, 3),
               'n_sat': n_sat, 'tau_reversals': rev, 'coupling_rad': f'{coupling:.3e}',
               'delay_cycles': '' if delay is None else delay,
               'zeta_meas': '' if zeta is None else round(zeta, 3), 'ok': int(ok)}
        # serie per il grafico: tau associata allo stato da cui e' stata calcolata (tag)
        tau_by_tag = dict(zip(cmd_tag.tolist(), tau_i.tolist())) if len(cmd_tau) else {}
        raw = [{'joint': self.joints[i], 'phase': phase, 't_s': round(float(tk), 4),
                'y': round(float(yk), 6), 'tau_nm': (round(tau_by_tag[sk], 4)
                                                     if sk in tau_by_tag else '')}
               for tk, yk, sk in zip(t, y, js_t.tolist())]
        return row, raw

    def run(self):
        run_id = datetime.now().strftime('%Y%m%d_%H%M%S')
        q_d = self.home.copy()
        rows, raws = [], []
        for i, step in self.plan:
            for phase, q_from, q_to in (('andata', self.home[i], self.home[i] + step),
                                        ('ritorno', self.home[i] + step, self.home[i])):
                self.get_logger().info(f'{self.joints[i]} {phase}: {q_from:.3f} -> {q_to:.3f} rad')
                data = self.half_step(i, q_from, q_to)
                q_d[i] = q_to
                row, raw = self.evaluate(i, phase, q_from, q_to, data, q_d)
                rows.append(row)
                raws.extend(raw)
                unstable = math.isinf(row['settling_s']) and row['n_sat'] > 0
                self.get_logger().info(
                    f'   OS {row["overshoot_pct"]:.2f} %, ts {row["settling_s"]:.3f} s, '
                    f'e_ss {row["ss_err_rad"]} rad, tau {row["tau_peak_nm"]:.1f} Nm '
                    f'({row["tau_ratio_max"]:.2f} tau_max), inversioni {row["tau_reversals"]}, '
                    f'ritardo {row["delay_cycles"]} cicli -> {"OK" if row["ok"] else "FUORI SOGLIA"}')
                if unstable:
                    self.save(run_id, rows, raws)
                    raise RuntimeError(
                        f'{self.joints[i]} INSTABILE (non si assesta e satura): prova interrotta, '
                        'CSV salvato. Se il braccio oscilla anche in home, ferma la scena (Ctrl+C '
                        'su T1) e riduci Kp/Kd di quel giunto')
        self.save(run_id, rows, raws)
        return run_id, rows

    def save(self, run_id, rows, raws):
        for r in rows:
            r.update(run=run_id, label=self.label)
        for r in raws:
            r.update(run=run_id, label=self.label)
        write_csv(self.csv_path, SUMMARY_FIELDS, rows)
        write_csv(self.raw_path, RAW_FIELDS, raws)

    def restore_home(self):
        if self.joints is None or self.home is None:
            return
        self.publish_target(self.joints, self.home)
        self.spin_until(lambda: False, 0.3)


def write_csv(path, fields, rows):
    if not path or not rows:
        return
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        if new:
            w.writeheader()
        w.writerows(rows)


def print_table(run_id, label, rows, csv_path):
    print(f'\n=== pd_step_test run {run_id} "{label}" ===')
    print(f'{"giunto":9s} {"fase":8s} {"OS%":>6s} {"ts[s]":>7s} {"e_ss[rad]":>10s} '
          f'{"tau[Nm]":>8s} {"tau/max":>7s} {"inv":>4s} {"accopp.":>9s} {"rit.":>4s} esito')
    for r in rows:
        print(f'{r["joint"]:9s} {r["phase"]:8s} {r["overshoot_pct"]:6.2f} {r["settling_s"]:7.3f} '
              f'{r["ss_err_rad"]:>10s} {r["tau_peak_nm"]:8.1f} {r["tau_ratio_max"]:7.2f} '
              f'{r["tau_reversals"]:4d} {r["coupling_rad"]:>9s} {str(r["delay_cycles"]):>4s} '
              f'{"OK" if r["ok"] else "FUORI SOGLIA"}')
    n_ok = sum(r['ok'] for r in rows)
    print(f'\n{n_ok}/{len(rows)} mezzi gradini entro le soglie (CSV: {csv_path})')
    if rows and n_ok == len(rows):
        print('=== pd_step_test: TUTTI I GRADINI OK ===')


def main(args=None):
    # Senza il gestore di SIGINT di rclpy: con Ctrl+C il contesto resta valido e il finally
    # riporta il target in home.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = StepTest()
    code = 1
    try:
        node.setup()
        run_id, rows = node.run()
        print_table(run_id, node.label, rows, node.csv_path)
        code = 0 if rows and all(r['ok'] for r in rows) else 1
    except KeyboardInterrupt:
        node.get_logger().warning('interrotto: riporto il target in home')
    except RuntimeError as e:
        node.get_logger().error(str(e))
        code = 2
    finally:
        node.restore_home()
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
