#!/usr/bin/env python3
"""Genera le texture PNG dei tag ArUco della lamiera.

Ogni PNG contiene il marker (4+2 moduli neri) circondato da una
"quiet zone" bianca di `--quiet` moduli: senza zona bianca il detector
non separa il bordo nero del tag dal resto della lamiera.

Uso (una tantum, i PNG si committano):
  ros2 run officina_sim generate_aruco_textures \
      --ids 1 2 3 4 \
      --out ~/ros2_ws/src/officina_project/officina_gazebo/models/workpiece/materials/textures
Tag di docking (Step 4c, letto da aruco_ros come nel CW3):
  ros2 run officina_sim generate_aruco_textures --dict DICT_ARUCO_ORIGINAL --ids 10 \
      --px-per-module 100 \
      --out ~/ros2_ws/src/officina_project/officina_gazebo/models/dock_tag/materials/textures
Opzione --mirror: specchia l'immagine (solo se il check dice che la
texture appare specchiata in Gazebo).
"""
import argparse
import os

import cv2
import numpy as np

from officina_sim.aruco_compat import draw_marker, get_dictionary


def make_texture(dictionary, marker_id, px_per_module=50, quiet=1,
                 marker_modules=6, mirror=False):
    side = marker_modules * px_per_module
    marker = draw_marker(dictionary, marker_id, side)
    pad = quiet * px_per_module
    img = np.full((side + 2 * pad, side + 2 * pad), 255, np.uint8)
    img[pad:pad + side, pad:pad + side] = marker
    if mirror:
        img = cv2.flip(img, 1)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--dict', default='DICT_4X4_50')
    ap.add_argument('--ids', type=int, nargs='+', default=[1, 2, 3, 4])
    ap.add_argument('--out', required=True)
    ap.add_argument('--px-per-module', type=int, default=50)
    ap.add_argument('--quiet', type=int, default=1,
                    help='moduli di bordo bianco attorno al marker')
    ap.add_argument('--mirror', action='store_true')
    args = ap.parse_args()

    dictionary = get_dictionary(args.dict)
    # bit per lato letti dal dizionario (4X4_50 -> 4, ARUCO_ORIGINAL -> 5); + 2 moduli di bordo
    n_bits = dictionary.markerSize
    os.makedirs(os.path.expanduser(args.out), exist_ok=True)
    prefix = args.dict.lower().replace('dict_', 'aruco_').replace('aruco_aruco_', 'aruco_')
    for i in args.ids:
        img = make_texture(dictionary, i, args.px_per_module, args.quiet,
                           n_bits + 2, args.mirror)
        path = os.path.join(os.path.expanduser(args.out), f'{prefix}_id{i}.png')
        cv2.imwrite(path, img)
        print(f'scritto {path} ({img.shape[1]}x{img.shape[0]} px)')


if __name__ == '__main__':
    main()
