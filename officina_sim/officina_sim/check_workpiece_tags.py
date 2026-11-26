#!/usr/bin/env python3
"""Verifica rapida: la camera fissa vede i tag della lamiera?

Prende UN frame da /overhead_camera/image, cerca i tag ArUco e stampa
id, centro e lato in pixel. Prova anche l'immagine specchiata: se i tag
si trovano solo lì, la texture è applicata specchiata sulla faccia del box
(-> rigenerare i PNG con --mirror). Salva l'immagine annotata in /tmp.

  ros2 run officina_sim check_workpiece_tags [--ros-args -p image_topic:=...]
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from officina_sim.aruco_compat import detect, get_dictionary


def to_gray(msg):
    buf = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        code = cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY
        return cv2.cvtColor(img, code), img
    if msg.encoding == 'mono8':
        g = buf[:, :msg.width].copy()
        return g, cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
    raise ValueError(f'encoding non gestito: {msg.encoding}')


class Checker(Node):
    def __init__(self):
        super().__init__('check_workpiece_tags')
        self.declare_parameter('image_topic', '/overhead_camera/image')
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('output', '/tmp/check_workpiece_tags.png')
        self.dict = get_dictionary(self.get_parameter('dictionary').value)
        self.msg = None
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        self.msg = msg


def report(tag, corners, ids):
    if ids is None:
        print(f'[{tag}] nessun tag trovato')
        return 0
    for c, i in sorted(zip(corners, ids.flatten()), key=lambda t: t[1]):
        pts = c.reshape(4, 2)
        side = np.mean([np.linalg.norm(pts[k] - pts[(k + 1) % 4]) for k in range(4)])
        cx, cy = pts.mean(axis=0)
        print(f'[{tag}] id {i:2d}  centro ({cx:6.1f}, {cy:6.1f}) px  lato {side:4.1f} px')
    return len(ids)


def main():
    rclpy.init()
    node = Checker()
    topic = node.get_parameter('image_topic').value
    print(f'attendo un frame su {topic} ...')
    while rclpy.ok() and node.msg is None:
        rclpy.spin_once(node, timeout_sec=0.2)
    gray, color = to_gray(node.msg)
    print(f'frame {node.msg.width}x{node.msg.height} {node.msg.encoding}')

    corners, ids = detect(gray, node.dict)
    n = report('diretta', corners, ids)
    m = report('specchiata', *detect(cv2.flip(gray, 1), node.dict))
    if n == 0 and m > 0:
        print('=> texture SPECCHIATA: rigenera i PNG con --mirror')
    elif n > 0:
        print('=> orientamento texture OK')

    vis = color.copy() if node.msg.encoding == 'bgr8' else cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(vis, corners, ids)
    out = node.get_parameter('output').value
    cv2.imwrite(out, vis)
    print(f'immagine annotata: {out}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
