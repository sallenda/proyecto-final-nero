#!/usr/bin/env python3
"""Convierte la distancia del sensor ultrasonico en la posicion del cubo.

El sensor queda fijo en un extremo de la cinta y apunta a lo largo de ella, asi
que el cubo siempre esta sobre la recta  p = sensor_xyz + s * sensor_dir.
El sensor mide hasta la cara del cubo que lo mira; el centro esta media arista
mas lejos:

    s = distancia + cube_size / 2

Entrada : depth_sensor/distance_cm  (std_msgs/Float32, en cm)
Salida  : cube/pose                 (geometry_msgs/PoseStamped, en base_link)

Es la misma salida que publica el simulador (mujoco_cinta_bridge.py), de modo
que interceptor_node la usa sin cambios.

IMPORTANTE: sensor_xyz y sensor_dir son valores provisorios. Hay que medirlos
en el laboratorio respecto a base_link. sensor_xyz debe estar a la altura del
centro del cubo (superficie de la banda + cube_size / 2).
"""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Float32


class CubeFromDistanceNode(Node):
    def __init__(self):
        super().__init__('cube_from_distance_node')
        dp = self.declare_parameter
        input_topic = dp('input_topic', 'depth_sensor/distance_cm').value
        output_topic = dp('output_topic', 'cube/pose').value
        self.frame_id = dp('frame_id', 'base_link').value
        # Provisorio: extremo -y de la cinta del simulador (x=-0.45), apuntando hacia +y.
        self.sensor_xyz = np.array(dp('sensor_xyz', [-0.45, -0.40, 0.089]).value, dtype=float)
        sensor_dir = np.array(dp('sensor_dir', [0.0, 1.0, 0.0]).value, dtype=float)
        self.cube_size = float(dp('cube_size', 0.05).value)   # arista del cubo (m)
        # Fuera de este rango se considera que no hay cubo (o que la lectura es mala).
        self.min_cm = float(dp('min_cm', 2.0).value)
        self.max_cm = float(dp('max_cm', 75.0).value)

        norm = np.linalg.norm(sensor_dir)
        if norm < 1e-9:
            raise ValueError('sensor_dir no puede ser el vector cero')
        self.sensor_dir = sensor_dir / norm

        self.pose_pub = self.create_publisher(PoseStamped, output_topic, 10)
        self.create_subscription(Float32, input_topic, self._on_distance, 10)
        self.get_logger().info(
            f'{input_topic} -> {output_topic}: sensor en {self.sensor_xyz.tolist()}, '
            f'direccion {np.round(self.sensor_dir, 3).tolist()}, cubo de {self.cube_size * 100:.1f} cm, '
            f'rango valido [{self.min_cm}, {self.max_cm}] cm'
        )

    def _on_distance(self, msg: Float32):
        d_cm = float(msg.data)
        if not np.isfinite(d_cm) or not (self.min_cm <= d_cm <= self.max_cm):
            return
        s = d_cm / 100.0 + self.cube_size / 2.0
        p = self.sensor_xyz + s * self.sensor_dir

        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (float(v) for v in p)
        out.pose.orientation.w = 1.0
        self.pose_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CubeFromDistanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
