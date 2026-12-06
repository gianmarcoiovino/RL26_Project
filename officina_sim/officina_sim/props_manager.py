#!/usr/bin/env python3
"""props_manager: spawn di tool e lamiera + stato iniziale dei DetachableJoint.

Sequenza (deterministica, niente timer "a occhio"):
  1. attende che il controller del braccio sia ACTIVE: da qui il polso è in
     tenuta, quindi il giunto fisso link_7 -> tool che nasce allo spawn non
     trascina il tool fuori dalla rastrelliera;
  2. legge il TF statico base_footprint -> deck_link (unica fonte per la quota
     e l'offset del pianale) e calcola la posa mondo della lamiera;
  3. spawna tool_suction, tool_drill e la lamiera (SDF generato da yaml);
  4. attende `settle_time` secondi di tempo SIMULATO (i giunti vengono creati
     al primo PreUpdate dopo lo spawn del child);
  5. sgancia TUTTI i giunti: in Fortress il child di un DetachableJoint deve essere
     un corpo libero, quindi allo spawn morsetto e ventosa si contendono la lamiera
     e solo uno dei due riesce. Si riparte da uno stato pulito;
  6. attende che la lamiera si appoggi e riaggancia il morsetto fra2mo -> lamiera
     (solo con workpiece_location:=fra2mo), alla posa di appoggio reale;
  7. pubblica /officina/sim_ready = True (latched) per l'orchestrator.
  
  
Props = "oggetti di scena", come nel teatro. Sono gli oggetti mobili che non sono robot e non fanno parte del mondo fisso (pareti, banco, camera): oggi la lamiera (workpiece), più i due tool, che per ora sono disattivati. Non stanno in officina.sdf perché vanno creati dopo i robot e in un punto che dipende dalla prova, cioè sul fra2mo o sul banco.

props_manager è il nodo Python (officina_sim/officina_sim/props_manager.py, parametri in config/props.yaml, avviato da props.launch.py dentro scene.launch.py). Prepara lo stato iniziale della scena in un ordine fisso:

Attende il braccio in tenuta: il controller active e, in effort (4a.6), anche ~/holding del PD. Serve perché il DetachableJoint link_7 → workpiece nasce agganciato: se il braccio si muove, trascina la lamiera.
Crea i tool, oggi nessuno (tool_names commentato).
Calcola la posa della lamiera: sul fra2mo la ricava dal TF base_footprint → deck_link, sul banco usa la zona A (workpiece_location:=fra2mo | bench).
Crea la lamiera in Gazebo, generando il suo SDF da workpiece.yaml.
Aspetta 0.5 s simulati e poi sgancia tutti i DetachableJoint (initial_detach), perché in Fortress nascono tutti agganciati.
Riaggancia il morsetto fra2mo → lamiera, se la lamiera è sul fra2mo.
Pubblica /officina/sim_ready = true (latched) e resta vivo: chi parte dopo, come il test o in futuro l'orchestrator, sa che la scena è pronta.

Perché serve: dà una scena di partenza sempre uguale e deterministica, con eventi in ordine invece di attese "a occhio", e tiene in un solo nodo tutta la logica di spawn e agganci iniziali.
"""
import math
import os
import subprocess
import tempfile
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from std_msgs.msg import Bool, Empty
from tf2_ros import Buffer, TransformListener

from officina_sim.workpiece_sdf import load_config, make_sdf


def _yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))


class PropsManager(Node):

    def __init__(self):
        super().__init__('props_manager')
        p = self.declare_parameter
        p('world', 'officina')
        # p('wait_controller', 'iiwa_arm_trajectory_controller')
        
        p('wait_controller', ['iiwa_arm_trajectory_controller', 'iiwa_effort_controller'])
        p('effort_controller', 'iiwa_effort_controller')          # 4a.6
        p('holding_topic', '/pd_gravity_controller/holding')     # 4a.6
        
        p('controller_manager', '/controller_manager')
        p('settle_time', 0.5)
        p('fra2mo_base_frame', 'base_footprint')
        p('fra2mo_deck_frame', 'deck_link')
        p('tool_names', [''])        # [''] = nessun tool (riga commentata in props.yaml)
        p('tool_suction_slot', [4.55, -0.08, 0.66, 0.0])
        p('tool_drill_slot', [4.55, 0.18, 0.66, 0.0])
        p('tool_collar_offset', 0.070)
        p('tool_clearance', 0.001)
        p('initial_detach', ['/tool_suction/workpiece/detach', '/fra2mo/clamp/detach',
                             '/iiwa/tool_suction/detach', '/iiwa/tool_drill/detach',
                             '/iiwa/workpiece/detach'])
        p('clamp_attach_topic', '/fra2mo/clamp/attach')
        p('workpiece_config', '')
        p('workpiece_location', 'fra2mo')     # fra2mo | bench
        p('fra2mo_x', -5.0)
        p('fra2mo_y', -2.5)
        p('fra2mo_yaw', 0.0)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.ready_pub = self.create_publisher(Bool, '/officina/sim_ready', latched)
        self.create_exe = os.path.join(get_package_prefix('ros_gz_sim'),
                                       'lib', 'ros_gz_sim', 'create')
        self.models_dir = os.path.join(get_package_share_directory('officina_gazebo'),
                                       'models')

    # ---------------------------------------------------------------- utility
    def gp(self, name):
        return self.get_parameter(name).value

    def spin_until(self, cond, timeout, what):
        """Spinna finché cond() è vera; timeout in secondi di tempo reale."""
        t0 = time.monotonic()
        while rclpy.ok() and not cond():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > timeout:
                raise TimeoutError(f'timeout ({timeout:.0f} s) in attesa di: {what}')

    # ------------------------------------------------------------------ passi
    def wait_controller_active(self, timeout=120.0):
        """Attende il primo controller del braccio active tra quelli di wait_controller.

        In effort (4a.6) attende anche /pd_gravity_controller/holding: allo spawn il braccio
        cade (coppia 0) finché il PD non lo riporta in home, e la lamiera nasce saldata a link_7.
        """
        names = list(self.gp('wait_controller'))
        cli = self.create_client(ListControllers,
                                 self.gp('controller_manager') + '/list_controllers')
        self.get_logger().info(f'attendo uno dei controller {names} active...')
        t0 = time.monotonic()
        active = None
        while rclpy.ok() and active is None:
            if cli.wait_for_service(timeout_sec=1.0):
                fut = cli.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
                res = fut.result()
                if res:
                    active = next((c.name for c in res.controller
                                   if c.name in names and c.state == 'active'), None)
            if active is None:
                if time.monotonic() - t0 > timeout:
                    raise TimeoutError(f'nessuno dei controller {names} active dopo {timeout:.0f} s')
                time.sleep(0.5)
        self.get_logger().info(f'"{active}" active')

        if active == self.gp('effort_controller'):
            topic = self.gp('holding_topic')
            holding = []
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            sub = self.create_subscription(Bool, topic, lambda m: holding.append(m.data), latched)
            self.get_logger().info(f'effort: attendo {topic} (braccio fermo in home)...')
            self.spin_until(lambda: any(holding), timeout, topic)
            self.destroy_subscription(sub)
            self.get_logger().info('braccio in tenuta')





    def workpiece_pose(self, cfg):
        lx, ly, lz = cfg['size']
        sp = cfg['spawn']
        clearance, yaw_off = sp['clearance'], sp['yaw_offset']
        if self.gp('workpiece_location') == 'bench':
            x, y, z_support = sp['bench_pose']
            return x, y, z_support + lz / 2 + clearance, yaw_off

        base, deck = self.gp('fra2mo_base_frame'), self.gp('fra2mo_deck_frame')
        self.spin_until(lambda: self.tf_buffer.can_transform(base, deck, Time()),
                        60.0, f'TF {base} -> {deck}')
        tr = self.tf_buffer.lookup_transform(base, deck, Time()).transform
        dx, dy, dz = tr.translation.x, tr.translation.y, tr.translation.z
        fx, fy, fyaw = self.gp('fra2mo_x'), self.gp('fra2mo_y'), self.gp('fra2mo_yaw')
        c, s = math.cos(fyaw), math.sin(fyaw)
        # base_footprint a terra (z = 0 nel mondo), pianale ruotato con il robot
        x = fx + c * dx - s * dy
        y = fy + s * dx + c * dy
        yaw = fyaw + _yaw_from_quat(tr.rotation) + yaw_off
        self.get_logger().info(
            f'{base}->{deck}: [{dx:.3f}, {dy:.3f}, {dz:.3f}] -> lamiera in '
            f'[{x:.3f}, {y:.3f}, {dz + lz / 2 + clearance:.3f}] yaw {yaw:.3f}')
        return x, y, dz + lz / 2 + clearance, yaw

    def spawn(self, name, sdf_file, x, y, z, yaw):
        cmd = [self.create_exe, '-world', self.gp('world'), '-file', sdf_file,
               '-name', name, '-x', f'{x}', '-y', f'{y}', '-z', f'{z}', '-Y', f'{yaw}']
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        if res.returncode != 0:
            raise RuntimeError(f'spawn di {name} fallito:\n{res.stdout}\n{res.stderr}')
        self.get_logger().info(f'spawn {name} @ [{x:.3f}, {y:.3f}, {z:.3f}] yaw {yaw:.2f}')

    def wait_sim_time(self, seconds):
        self.spin_until(lambda: self.get_clock().now().nanoseconds > 0, 60.0, '/clock')
        t_end = self.get_clock().now().nanoseconds + int(seconds * 1e9)
        self.spin_until(lambda: self.get_clock().now().nanoseconds >= t_end, 120.0,
                        f'{seconds} s di tempo simulato (simulazione in pausa?)')

    def send(self, topics, repeat):
        """Pubblica std_msgs/Empty su ciascun topic (bridge -> Gazebo)."""
        pubs = {t: self.create_publisher(Empty, t, 10) for t in topics}
        # il bridge deve essersi sottoscritto, altrimenti il messaggio si perde
        self.spin_until(lambda: all(p.get_subscription_count() > 0 for p in pubs.values()),
                        30.0, 'bridge attach/detach (officina_attach_bridge)')
        for t, pub in pubs.items():
            # detach ripetuto = no-op; attach NON va ripetuto (repeat=1)
            for _ in range(repeat):
                pub.publish(Empty())
                rclpy.spin_once(self, timeout_sec=0.05)
            self.get_logger().info(f'-> {t}')
            time.sleep(0.2)

    # ------------------------------------------------------------------- main
    def run(self):
        cfg_path = self.gp('workpiece_config')
        if not cfg_path:
            raise ValueError('parametro workpiece_config vuoto')
        cfg = load_config(cfg_path)
        if cfg['model_name'] != 'workpiece':
            self.get_logger().warn('model_name != "workpiece": aggiorna child_model '
                                   'nei DetachableJoint (ventosa, morsetto)')

        self.wait_controller_active()

        collar, clr = self.gp('tool_collar_offset'), self.gp('tool_clearance')
        for tool in self.gp('tool_names'):
            if not tool:
                continue
            sx, sy, sz, syaw = self.gp(f'{tool}_slot')
            self.spawn(tool, os.path.join(self.models_dir, tool, 'model.sdf'),
                       sx, sy, sz + collar + clr, syaw)

        x, y, z, yaw = self.workpiece_pose(cfg)
        with tempfile.NamedTemporaryFile('w', suffix='.sdf', prefix='workpiece_',
                                         delete=False) as f:
            f.write(make_sdf(cfg))
            wp_file = f.name
        self.spawn(cfg['model_name'], wp_file, x, y, z, yaw)

        self.wait_sim_time(self.gp('settle_time'))
        self.send(list(self.gp('initial_detach')), repeat=3)
        if self.gp('workpiece_location') == 'fra2mo':
            self.wait_sim_time(self.gp('settle_time'))     # lamiera appoggiata sul pianale
            self.send([self.gp('clamp_attach_topic')], repeat=1)

        self.ready_pub.publish(Bool(data=True))
        self.get_logger().info('scena pronta: /officina/sim_ready = True')


def main():
    rclpy.init()
    node = PropsManager()
    try:
        node.run()
        # resta vivo per mantenere il messaggio latched di /officina/sim_ready
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception as e:  # noqa: BLE001  errore leggibile nel log del launch
        node.get_logger().fatal(str(e))
        raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
