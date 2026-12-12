#!/usr/bin/env python3
"""Compara la piramide armada en la simulacion con los destinos de piramide_node.

Lee una vez sim/cubes (mujoco_piramide_bridge.py, base_link) y, para cada destino, busca
el cubo mas cercano: error de posicion (mm) y giro del cubo (deg, inclinacion y yaw).

    python3 src/nero_ctrl/scripts/eval_piramide.py            # z_mesa = -0.013 (simulacion)
    python3 src/nero_ctrl/scripts/eval_piramide.py --figura torre
    python3 src/nero_ctrl/scripts/eval_piramide.py --z-mesa 0
"""

import argparse
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray

from nero_ctrl.piramide_node import FIGURA_DEFAULT, FIGURAS


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--figura', default=FIGURA_DEFAULT, choices=list(FIGURAS))
    ap.add_argument('--z-mesa', type=float, default=-0.013)
    ap.add_argument('--timeout', type=float, default=5.0)
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('eval_piramide')
    got = {}
    node.create_subscription(PoseArray, 'sim/cubes', lambda m: got.setdefault('m', m), 10)
    t_end = node.get_clock().now().nanoseconds * 1e-9 + a.timeout
    while 'm' not in got and node.get_clock().now().nanoseconds * 1e-9 < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if 'm' not in got:
        print('No llego sim/cubes (corre la simulacion de la piramide?)')
        return
    cubes = []
    for p in got['m'].poses:
        w, x, y, z = p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z
        tilt = math.degrees(2 * math.asin(min(1.0, math.hypot(x, y))))
        yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        yaw = (yaw + 45.0) % 90.0 - 45.0     # un cubo es simetrico cada 90 deg
        cubes.append((np.array([p.position.x, p.position.y, p.position.z]), tilt, yaw))
    errs = []
    for i, d in enumerate(FIGURAS[a.figura]['destinos']):
        d = np.array(d) + [0.0, 0.0, a.z_mesa]
        c, tilt, yaw = min(cubes, key=lambda c: np.linalg.norm(c[0] - d))
        e = np.linalg.norm(c - d)
        errs.append(e)
        ok = 'OK ' if e < 0.01 else 'MAL'
        print(f'{ok} D{i + 1}: error {e * 1000:6.1f} mm  (dx {1000 * (c[0] - d[0]):+5.1f}, '
              f'dy {1000 * (c[1] - d[1]):+5.1f}, dz {1000 * (c[2] - d[2]):+5.1f})  '
              f'inclinacion {tilt:4.1f} deg, yaw {yaw:+5.1f} deg')
    print(f'Error medio {np.mean(errs) * 1000:.1f} mm, maximo {np.max(errs) * 1000:.1f} mm')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
