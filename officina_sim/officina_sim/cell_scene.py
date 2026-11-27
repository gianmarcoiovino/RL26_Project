#!/usr/bin/env python3
"""cell_scene: carica nella planning scene di MoveIt gli oggetti fissi della cella (Step 4a.3).

Unica fonte di verità = gli SDF del mondo, come per il TF della camera fissa:
  - officina.sdf: posa di ogni <include> (nome modello -> x y z roll pitch yaw);
  - models/<uri>/model.sdf: ogni <collision> (box | cylinder) con la sua <pose>.
Per ogni modello elencato in `models` crea UN CollisionObject (id = nome del modello)
con tutte le sue primitive, in frame `world`, e lo invia a move_group con il servizio
/apply_planning_scene (diff della scena). Nodo one-shot: invia e termina.
Se si sposta un modello in officina.sdf, la planning scene segue senza toccare codice.
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


# --------------------------- trasformazioni (SDF: pose = x y z roll pitch yaw) ---------------------------
def pose_to_matrix(text):
    v = [float(t) for t in (text or '0 0 0 0 0 0').split()]
    v += [0.0] * (6 - len(v))
    x, y, z, r, p, yw = v
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(yw), math.sin(yw)
    T = np.eye(4)
    # R = Rz(yaw) * Ry(pitch) * Rx(roll): convenzione SDF/URDF (assi fissi)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = [x, y, z]
    return T


def matrix_to_pose(T):
    R = T[:3, :3]
    # matrice di rotazione -> quaternione (metodo di Shepperd, numericamente stabile)
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(c) for c in T[:3, 3])
    p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = float(w), float(x), float(y), float(z)
    return p


# --------------------------- lettura SDF ---------------------------
def read_world_includes(world_file):
    """{nome_include: (uri_model, T_world_model)}"""
    root = ET.parse(world_file).getroot()
    out = {}
    for inc in root.iter('include'):
        uri = (inc.findtext('uri') or '').strip()
        name = (inc.findtext('name') or uri.replace('model://', '')).strip()
        out[name] = (uri.replace('model://', ''), pose_to_matrix(inc.findtext('pose')))
    return out


def read_collisions(model_sdf):
    """[(nome, SolidPrimitive, T_model_collision)] per box e cylinder; altre geometrie ignorate."""
    root = ET.parse(model_sdf).getroot()
    out, skipped = [], []
    for link in root.iter('link'):
        T_link = pose_to_matrix(link.findtext('pose'))
        for col in link.iter('collision'):
            geom = col.find('geometry')
            box, cyl = geom.find('box'), geom.find('cylinder')
            prim = SolidPrimitive()
            if box is not None:
                prim.type = SolidPrimitive.BOX
                prim.dimensions = [float(v) for v in box.findtext('size').split()]
            elif cyl is not None:
                prim.type = SolidPrimitive.CYLINDER
                prim.dimensions = [0.0, 0.0]
                prim.dimensions[SolidPrimitive.CYLINDER_HEIGHT] = float(cyl.findtext('length'))
                prim.dimensions[SolidPrimitive.CYLINDER_RADIUS] = float(cyl.findtext('radius'))
            else:
                skipped.append(col.get('name'))
                continue
            out.append((col.get('name'), prim, T_link @ pose_to_matrix(col.findtext('pose'))))
    return out, skipped


# --------------------------- nodo ---------------------------
class CellScene(Node):
    def __init__(self):
        super().__init__('cell_scene')
        gz_share = get_package_share_directory('officina_gazebo')
        self.declare_parameter('world_file', '')
        self.declare_parameter('frame_id', 'world')
        self.declare_parameter('models', ['workbench', 'tool_rack', 'overhead_camera', 'dock_tag', 'cell_fence'])
        self.declare_parameter('add_floor', True)
        self.declare_parameter('floor_center', [4.0, 0.0])
        self.declare_parameter('floor_size', [3.0, 3.0])
        self.declare_parameter('service_timeout', 30.0)

        self.world_file = self.get_parameter('world_file').value or os.path.join(gz_share, 'worlds', 'officina.sdf')
        self.models_dir = os.path.join(gz_share, 'models')
        self.frame = self.get_parameter('frame_id').value
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def build_objects(self):
        includes = read_world_includes(self.world_file)
        objects = []
        for name in self.get_parameter('models').value:
            if name not in includes:
                self.get_logger().error(f"modello '{name}' non trovato tra gli <include> di {self.world_file}")
                continue
            uri, T_wm = includes[name]
            prims, skipped = read_collisions(os.path.join(self.models_dir, uri, 'model.sdf'))
            obj = CollisionObject()
            obj.header.frame_id = self.frame
            obj.id = name
            obj.pose.orientation.w = 1.0     # primitive espresse direttamente in world
            for _, prim, T_mc in prims:
                obj.primitives.append(prim)
                obj.primitive_poses.append(matrix_to_pose(T_wm @ T_mc))
            obj.operation = CollisionObject.ADD
            objects.append(obj)
            p = T_wm[:3, 3]
            msg = f'{name}: {len(prims)} primitive, modello in ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})'
            if skipped:
                msg += f' | ignorate (né box né cylinder): {skipped}'
            self.get_logger().info(msg)

        if self.get_parameter('add_floor').value:
            cx, cy = self.get_parameter('floor_center').value
            sx, sy = self.get_parameter('floor_size').value
            floor = CollisionObject()
            floor.header.frame_id = self.frame
            floor.id = 'floor'
            floor.pose.orientation.w = 1.0
            prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(sx), float(sy), 0.02])
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = float(cx), float(cy), -0.011  # sotto z = 0
            pose.orientation.w = 1.0
            floor.primitives.append(prim)
            floor.primitive_poses.append(pose)
            floor.operation = CollisionObject.ADD
            objects.append(floor)
            self.get_logger().info(f'floor: {sx} x {sy} m centrato in ({cx}, {cy})')
        return objects

    def run(self):
        objects = self.build_objects()
        timeout = float(self.get_parameter('service_timeout').value)
        self.get_logger().info('attendo /apply_planning_scene (move_group) ...')
        if not self.client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error('/apply_planning_scene non disponibile: move_group è avviato?')
            return False
        req = ApplyPlanningScene.Request()
        req.scene = PlanningScene(is_diff=True)
        req.scene.world.collision_objects = objects
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        ok = future.done() and future.result() is not None and future.result().success
        if ok:
            self.get_logger().info(f'planning scene aggiornata: {len(objects)} oggetti '
                                   f'({", ".join(o.id for o in objects)})')
        else:
            self.get_logger().error('apply_planning_scene fallito')
        return ok


def main():
    rclpy.init()
    node = CellScene()
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
