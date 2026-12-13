#!/usr/bin/env python3
"""Orchestrator della missione (Step 5.2): client di /navigate_to_pose, /dock e /pick_place.

Versione più semplice possibile: una sequenza lineare, ogni goal parte SOLO dopo il Result del
precedente (a eventi, non a tempo). Nessun tentativo ripetuto: la prima fase che non finisce
SUCCEEDED ferma la missione (Nav2 ha già le sue recovery, il Dock i suoi ritentativi).

  1. Nav2 -> ingresso corsia            (NavigateToPose)
  2. Dock                               (Result R = posa del fra2mo in world dal tag)
  3. /initialpose <- R                  (rilocalizza AMCL, come verificato a mano nel 5.0)
  4. PickPlace fra2mo (R) -> bench      (lamiera al centro del pianale = posa del fra2mo)
  5. attesa wait_s (tempo simulato)     (segnaposto della visione, Step 5b)
  6. PickPlace bench -> fra2mo (R)      (il fra2mo non si è mosso)
  7. Nav2 -> HOME                       (diretto dal DOCK)

Una riga per fase in logs/step5_mission.csv (tempi simulati); gli errori di posa li scrivono già
i server (step4c_docking.csv, step5_pick_place.csv).

Dal 5.3 si lancia con full_mission.launch.py, che passa bench_pose (da workpiece.yaml). 
A mano:
  ros2 run officina_orchestrator orchestrator.py --ros-args --params-file \
    $(ros2 pkg prefix officina_orchestrator)/share/officina_orchestrator/config/mission.yaml \
    -p bench_pose:="[4.0, 0.7, 0.0]"
"""
import csv
import math
import os
import time
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State                     # 5.3
from lifecycle_msgs.srv import GetState                  # 5.3
from nav2_msgs.action import NavigateToPose
from officina_interfaces.action import Dock, LocateWorkpiece, PickPlace   # 5b: LocateWorkpiece
from rclpy.action import ActionClient
from rclpy.exceptions import ParameterUninitializedException   # 5.3
from rclpy.node import Node
from rclpy.parameter import Parameter                    # 5.3
from std_msgs.msg import Empty                           # 5b: /officina/operator_done


STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


class Orchestrator(Node):
    PARAMS = dict(
        entry_pose=[2.9, -0.6, 0.0], home_pose=[-5.0, -2.5, 0.0],   # 5.3: bench_pose dal launch
        # wait_s=5.0,                                            # 5b: sostituito dalla visione
        wait_operator=False,                                     # 5b: attesa dell'operatore
        regrasp_r=[0.66, 0.71], regrasp_x=[3.75, 4.01], regrasp_yaw=[-0.45, 0.25],   # 5b: zona di ripresa
        initialpose_cov_xy=0.0025, initialpose_cov_yaw=0.0007,
        csv_path='~/ros2_ws/src/officina_project/logs/step5_mission.csv')

    def __init__(self):
        super().__init__('orchestrator')
        for name, default in self.PARAMS.items():
            self.declare_parameter(name, default)
        self.p = {n: self.get_parameter(n).value for n in self.PARAMS}
        # 5.3: bench_pose senza default (niente valore duplicato di workpiece.yaml)
        self.declare_parameter('bench_pose', Parameter.Type.DOUBLE_ARRAY)
        try:
            self.p['bench_pose'] = self.get_parameter('bench_pose').value
        except ParameterUninitializedException:
            raise RuntimeError('parametro bench_pose mancante: lanciare full_mission.launch.py '
                               'oppure aggiungere -p bench_pose:="[4.0, 0.7, 0.0]"')
        # 5b: base dell'iiwa (iiwa_cell.yaml) per la zona di ripresa, dal launch come bench_pose
        self.declare_parameter('iiwa_base_xy', Parameter.Type.DOUBLE_ARRAY)
        try:
            self.p['iiwa_base_xy'] = self.get_parameter('iiwa_base_xy').value
        except ParameterUninitializedException:
            raise RuntimeError('parametro iiwa_base_xy mancante: lanciare full_mission.launch.py '
                               'oppure aggiungere -p iiwa_base_xy:="[4.0, 0.0]"')
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.dock = ActionClient(self, Dock, 'dock')
        self.pick = ActionClient(self, PickPlace, 'pick_place')
        self.vision = ActionClient(self, LocateWorkpiece, 'locate_workpiece')          # 5b
        self.operator_done = False                                                     # 5b
        self.create_subscription(Empty, '/officina/operator_done', self.on_operator, 10)
        # Creato subito: quando servirà, AMCL l'avrà già scoperto.
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.run_id = datetime.now().strftime('%Y%m%d_%H%M%S')

    # ---------------------------------------------------------------- utilità
    def now_s(self):
        """Tempo simulato [s] (use_sim_time: true nello yaml)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def log_row(self, fase, esito, t0, durata):
        path = os.path.expanduser(self.p['csv_path'])
        os.makedirs(os.path.dirname(path), exist_ok=True)
        new = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['run', 'fase', 'esito', 't_inizio_s', 'durata_s'])
            w.writerow([self.run_id, fase, esito, f'{t0:.1f}', f'{durata:.1f}'])

    def run(self, fase, client, goal):
        """Invia il goal, aspetta il Result. Ritorna il Result se SUCCEEDED (e success), altrimenti None."""
        t0 = self.now_s()
        self.get_logger().info(f'[{fase}] goal inviato')
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        handle = fut.result()
        if handle is None or not handle.accepted:
            esito, res = 'RIFIUTATO', None
        else:
            rfut = handle.get_result_async()
            rclpy.spin_until_future_complete(self, rfut)
            out = rfut.result()
            res = out.result
            esito = STATUS.get(out.status, f'STATO {out.status}')
            # NavigateToPose non ha 'success' (Result vuoto): basta lo stato.
            if esito == 'SUCCEEDED' and not getattr(res, 'success', True):
                esito = 'FALLITO'
        durata = self.now_s() - t0
        self.log_row(fase, esito, t0, durata)
        msg = f'[{fase}] {esito} in {durata:.1f} s simulati'
        if esito == 'SUCCEEDED':
            self.get_logger().info(msg)
            return res
        detail = getattr(res, 'message', '') if res is not None else ''
        self.get_logger().error(f'{msg} {detail}'.strip())
        return None

    def wait_sim(self, seconds):
        """da 5b non si usa piu-> Attesa in tempo simulato, facendo girare il nodo (aggiorna /clock)."""
        t_end = self.now_s() + seconds
        while rclpy.ok() and self.now_s() < t_end:
            rclpy.spin_once(self, timeout_sec=0.1)
            
    def wait_active(self, node_name):
        """5.3: aspetta che un nodo lifecycle di Nav2 sia active (come waitUntilNav2Active di
        nav2_simple_commander, senza /initialpose). Il server di /navigate_to_pose esiste dalla
        configurazione, ma rifiuta i goal finche' bt_navigator non e' active."""
        cli = self.create_client(GetState, f'{node_name}/get_state')
        cli.wait_for_service()
        while rclpy.ok():
            fut = cli.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self, fut)
            if fut.result() is not None and fut.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                self.get_logger().info(f'{node_name} active')
                return
            self.get_logger().info(f'attendo che {node_name} sia active...', once=True)
            time.sleep(1.0)                            # intervallo di controllo dello stato

    def on_operator(self, _msg):
        self.operator_done = True

    def wait_operator(self):
        """5b: aspetta che l'operatore abbia spostato la lamiera (evento, non tempo). Un messaggio
        arrivato prima di questo punto (lamiera ancora agganciata) viene ignorato."""
        t0 = self.now_s()
        self.operator_done = False
        self.get_logger().warn('[operatore] in attesa: sposta la lamiera sul banco con '
                               '"operatore x y yaw" (pubblica /officina/operator_done)')
        while rclpy.ok() and not self.operator_done:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.log_row('operatore', 'SUCCEEDED', t0, self.now_s() - t0)

    def in_zone(self, x, y, yaw):
        """5b: posa di ripresa ammessa? Distanza dalla base, x e yaw nei limiti verificati offline
        (ikNear con l'ik_reference del banco, rho <= 0.6, PTP con la lamiera sopra lo spigolo del banco)."""
        p = self.p
        r = math.hypot(x - p['iiwa_base_xy'][0], y - p['iiwa_base_xy'][1])
        return (p['regrasp_r'][0] <= r <= p['regrasp_r'][1] and p['regrasp_x'][0] <= x <= p['regrasp_x'][1]
                and p['regrasp_yaw'][0] <= yaw <= p['regrasp_yaw'][1])
    # ---------------------------------------------------------------- goal
    @staticmethod
    def nav_goal(x, y, yaw):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'                 # map = world (4b.2); stamp 0 come da terminale
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z = math.sin(yaw / 2.0)
        g.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return g

    @staticmethod
    def pick_goal(src, s, dst, d):
        g = PickPlace.Goal()
        g.from_station, g.from_x, g.from_y, g.from_yaw = src, float(s[0]), float(s[1]), float(s[2])
        g.to_station, g.to_x, g.to_y, g.to_yaw = dst, float(d[0]), float(d[1]), float(d[2])
        return g

    def publish_initialpose(self, x, y, yaw):
        """Rilocalizza AMCL con la posa del Dock (5.0); aspetta che AMCL sia iscritto."""
        while rclpy.ok() and self.init_pub.get_subscription_count() == 0:
            self.get_logger().info('attendo un subscriber di /initialpose (AMCL)...', once=True)
            rclpy.spin_once(self, timeout_sec=0.2)
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = self.p['initialpose_cov_xy']   # x, y [m^2]
        cov[35] = self.p['initialpose_cov_yaw']          # yaw [rad^2]
        m.pose.covariance = cov
        self.init_pub.publish(m)
        self.get_logger().info(f'/initialpose: ({x:.4f}, {y:.4f}), yaw {math.degrees(yaw):.2f} deg')

    # ---------------------------------------------------------------- missione
    def mission(self):
        p = self.p
        for name, c in (('/navigate_to_pose', self.nav), ('/dock', self.dock), ('/pick_place', self.pick),
                        ('/locate_workpiece', self.vision)):                          # 5b
            self.get_logger().info(f'attendo il server {name}...')
            c.wait_for_server()
        self.wait_active('bt_navigator')               # 5.3: tutto lanciato insieme
        while rclpy.ok() and self.now_s() == 0.0:      # primo /clock (tempo simulato)
            rclpy.spin_once(self, timeout_sec=0.1)
        t_start = self.now_s()
        self.get_logger().info(f'=== missione {self.run_id}: inizio a t = {t_start:.1f} s simulati')

        if self.run('nav_ingresso', self.nav, self.nav_goal(*p['entry_pose'])) is None:
            return self.stop(t_start)

        goal = Dock.Goal()
        goal.label = f'mission_{self.run_id}'
        r = self.run('dock', self.dock, goal)
        if r is None:
            return self.stop(t_start)
        R = (r.x, r.y, r.yaw)
        self.get_logger().info(
            f'Dock: posa dal tag ({r.x:.4f}, {r.y:.4f}), yaw {math.degrees(r.yaw):.2f} deg; '
            f'errori stimati x {1000 * r.err_x:.1f} mm, y {1000 * r.err_y:.1f} mm, '
            f'yaw {math.degrees(r.err_yaw):.2f} deg; ritentativi {r.retries}')

        self.publish_initialpose(*R)

        r = self.run('pick_fra2mo_bench', self.pick, self.pick_goal('fra2mo', R, 'bench', p['bench_pose']))
        if r is None:
            return self.stop(t_start)
        self.get_logger().info(f'PickPlace: LIN max {r.max_lin_err_mm:.3f} mm')

        # 5b: al posto dell'attesa wait_s, la visione (e, per la prova, lo spostamento dell'operatore)
        if p['wait_operator']:
            self.wait_operator()
        goal = LocateWorkpiece.Goal()
        goal.label = f'mission_{self.run_id}'
        r = self.run('visione', self.vision, goal)
        if r is None:
            return self.stop(t_start)
        W = (r.x, r.y, r.yaw)
        self.get_logger().info(f'visione: lamiera in ({r.x:.4f}, {r.y:.4f}), yaw {math.degrees(r.yaw):.2f} deg')
        if not self.in_zone(*W):
            self.log_row('zona_ripresa', 'FUORI', self.now_s(), 0.0)
            self.get_logger().error('[zona_ripresa] lamiera fuori dalla zona di ripresa '
                                    f'(x {p["regrasp_x"]}, distanza dalla base {p["regrasp_r"]} m, '
                                    f'yaw {p["regrasp_yaw"]} rad): ripresa non eseguita')
            return self.stop(t_start)

        r = self.run('pick_bench_fra2mo', self.pick, self.pick_goal('bench', W, 'fra2mo', R))

        # prima era->  r = self.run('pick_bench_fra2mo', self.pick, self.pick_goal('bench', p['bench_pose'], 'fra2mo', R))
        if r is None:
            return self.stop(t_start)
        self.get_logger().info(f'PickPlace: LIN max {r.max_lin_err_mm:.3f} mm')

        if self.run('nav_home', self.nav, self.nav_goal(*p['home_pose'])) is None:
            return self.stop(t_start)

        durata = self.now_s() - t_start
        self.log_row('totale', 'SUCCEEDED', t_start, durata)
        self.get_logger().info(f'=== missione COMPLETATA in {durata:.1f} s simulati')
        return True

    def stop(self, t_start):
        self.log_row('totale', 'STOP', t_start, self.now_s() - t_start)
        self.get_logger().error('=== missione FERMATA: fra2mo fermo, braccio dov\'è '
                                '(se la lamiera è agganciata, riavviare la scena)')
        return False


def main():
    rclpy.init()
    node = Orchestrator()
    try:
        node.mission()
    except KeyboardInterrupt:
        pass                                           # il goal in corso NON viene annullato
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
