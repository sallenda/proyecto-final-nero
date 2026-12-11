import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped

# Coordenadas exactas de los centros de los cubos en la pirámide
DESTINOS = [
    np.array([-0.165, 0.420, 0.025]),  # 1: nivel 1
    np.array([-0.165, 0.480, 0.025]),  # 2: nivel 1
    np.array([-0.165, 0.540, 0.025]),  # 3: nivel 1
    np.array([-0.165, 0.510, 0.075]),  # 4: nivel 2
    np.array([-0.165, 0.450, 0.075]),  # 5: nivel 2
    np.array([-0.165, 0.480, 0.125]),  # 6: nivel 3
]

GRIPPER_ABIERTO = 0.08
GRIPPER_CERRADO = 0.00
ALTURA_SOBRE = 0.09
TOL_POS = 0.015
T_CERRAR = 0.65
T_SOLTAR = 0.65
TIMEOUT_FASE = 12.0


class PiramideFSMNode(Node):
    def __init__(self):
        super().__init__('piramide_fsm_node')

        self.declare_parameter('x_cinta', -0.235)
        self.declare_parameter('y_intercepcion', -0.350)

        self.x_cinta = float(self.get_parameter('x_cinta').value)
        self.y_inter = float(self.get_parameter('y_intercepcion').value)

        # Orientación inicial (se actualiza automáticamente desde init_q vía /tcp/pose)
        self.rpy_fijo = None
        self.tcp_pos = None

        self.pub_cartesian = self.create_publisher(Float64MultiArray, '/input_obj_position', 10)
        self.pub_joint = self.create_publisher(JointState, '/control/move_j', 10)

        self.sub_cube = self.create_subscription(PoseStamped, '/cube/pose', self.cube_callback, 10)
        self.sub_tcp = self.create_subscription(PoseStamped, '/tcp/pose', self.tcp_callback, 10)

        self.state = 'ESPERA_INICIAL'
        self.state_t0 = time.time()
        self.idx_piramide = 0

        self.cube_pos = None
        self.cube_name = ''
        self.cubos_ignorados = set()
        self.cube_vy = 0.20
        self.last_cube_y = None
        self.last_cube_t = None
        self.last_msg_t = 0.0

        self.z_agarre = 0.048
        self.y_seguimiento = self.y_inter
        self.punto_espera = np.array([self.x_cinta, self.y_inter, 0.15])

        self.timer = self.create_timer(0.02, self.step_fsm)  # 50 Hz
        self.get_logger().info('FSM Pirámide lista. Esperando orientación de init_q en /tcp/pose...')

    def tcp_callback(self, msg: PoseStamped):
        self.tcp_pos = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ], dtype=float)

        # Leer orientación fija de init_q una sola vez
        if self.rpy_fijo is None and ',' in msg.header.frame_id:
            partes = msg.header.frame_id.split(',')
            if len(partes) == 3:
                self.rpy_fijo = [float(partes[0]), float(partes[1]), float(partes[2])]
                self.get_logger().info(
                    f'Orientación fija de init_q cargada: RPY = {self.rpy_fijo}'
                )

    def cube_callback(self, msg: PoseStamped):
        nombre = msg.header.frame_id
        if nombre in self.cubos_ignorados:
            return

        now = time.time()
        pos = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ], dtype=float)

        if self.cube_name == nombre and self.last_cube_y is not None and (now - self.last_cube_t) > 0.01:
            vy_inst = (pos[1] - self.last_cube_y) / (now - self.last_cube_t)
            if 0.01 <= vy_inst <= 0.50:
                self.cube_vy = 0.7 * self.cube_vy + 0.3 * vy_inst

        self.cube_name = nombre
        self.last_cube_y = pos[1]
        self.last_cube_t = now
        self.last_msg_t = now
        self.cube_pos = pos

    def enviar_cartesiano(self, xyz, gripper):
        if self.rpy_fijo is None:
            return
        msg = Float64MultiArray()
        msg.data = [
            float(xyz[0]), float(xyz[1]), float(xyz[2]),
            self.rpy_fijo[0], self.rpy_fijo[1], self.rpy_fijo[2],
            float(gripper)
        ]
        self.pub_cartesian.publish(msg)

    def enviar_pinza_directa(self, apertura, effort=1.8):
        msg = JointState()
        msg.name = ['gripper']
        msg.position = [float(apertura)]
        msg.effort = [float(effort)]
        self.pub_joint.publish(msg)

    def cerca_de(self, objetivo_xyz, tol=TOL_POS):
        if self.tcp_pos is None:
            return False
        return float(np.linalg.norm(self.tcp_pos - np.asarray(objetivo_xyz))) <= tol

    def cambiar_estado(self, nuevo):
        self.get_logger().info(
            f'[Pirámide {self.idx_piramide + 1}/{len(DESTINOS)}] {self.state} -> {nuevo}'
        )
        self.state = nuevo
        self.state_t0 = time.time()

    def step_fsm(self):
        if self.rpy_fijo is None:
            return

        if self.idx_piramide >= len(DESTINOS):
            self.enviar_cartesiano(self.punto_espera, GRIPPER_ABIERTO)
            return

        now = time.time()
        elapsed = now - self.state_t0
        cubo_activo = (
            self.cube_pos is not None
            and self.cube_name not in self.cubos_ignorados
            and (now - self.last_msg_t) < 0.25
        )

        # Seguridad ante bloqueo
        if self.state not in ('ESPERA_INICIAL', 'ESPERA_CUBO') and elapsed > TIMEOUT_FASE:
            self.get_logger().warn(f'Timeout en {self.state}. Descartando cubo y reiniciando.')
            if self.cube_name:
                self.cubos_ignorados.add(self.cube_name)
            self.enviar_pinza_directa(GRIPPER_ABIERTO)
            self.cambiar_estado('ESPERA_CUBO')
            return

        if self.state == 'ESPERA_INICIAL':
            self.enviar_cartesiano(self.punto_espera, GRIPPER_ABIERTO)
            if self.cerca_de(self.punto_espera, tol=0.025) or elapsed > 1.5:
                self.cambiar_estado('ESPERA_CUBO')

        elif self.state == 'ESPERA_CUBO':
            self.enviar_cartesiano(self.punto_espera, GRIPPER_ABIERTO)
            # Cuando el cubo entra en la zona de aproximación (-0.75 <= y <= -0.40)
            if cubo_activo and -0.75 <= self.cube_pos[1] <= (self.y_inter - 0.04):
                self.z_agarre = float(self.cube_pos[2])
                self.cambiar_estado('BAJAR_A_CINTA')

        elif self.state == 'BAJAR_A_CINTA':
            # Posicionar la pinza abierta en el punto de intercepción ANTES de que llegue el cubo
            punto_acecho = [self.x_cinta, self.y_inter, self.z_agarre]
            self.enviar_cartesiano(punto_acecho, GRIPPER_ABIERTO)

            if not cubo_activo or self.cube_pos[1] > (self.y_inter + 0.05):
                self.get_logger().warn(f'Cubo {self.cube_name} pasó sin ser atrapado.')
                if self.cube_name:
                    self.cubos_ignorados.add(self.cube_name)
                self.cambiar_estado('ESPERA_CUBO')
                return

            # Disparar cierre 3 cm antes de llegar al centro de la pinza para compensar tiempo de cierre
            if self.cube_pos[1] >= (self.y_inter - 0.03):
                self.y_seguimiento = float(self.cube_pos[1])
                self.cambiar_estado('CERRAR_PINZA')

        elif self.state == 'CERRAR_PINZA':
            # Acompañar suavemente la cinta mientras las mordazas se cierran
            self.y_seguimiento += self.cube_vy * 0.02 * 0.6
            self.enviar_cartesiano([self.x_cinta, self.y_seguimiento, self.z_agarre], GRIPPER_CERRADO)
            self.enviar_pinza_directa(GRIPPER_CERRADO, effort=2.0)

            if elapsed >= T_CERRAR:
                self.cambiar_estado('LEVANTAR')

        elif self.state == 'LEVANTAR':
            punto_alto = [self.x_cinta, self.y_seguimiento, self.z_agarre + 0.14]
            self.enviar_cartesiano(punto_alto, GRIPPER_CERRADO)
            self.enviar_pinza_directa(GRIPPER_CERRADO, effort=2.0)

            if self.cerca_de(punto_alto, tol=0.02) or elapsed > 1.2:
                # Verificar si el cubo realmente subió con el brazo
                if self.cube_pos is not None and self.cube_pos[2] > 0.08:
                    self.cambiar_estado('SOBRE_DESTINO')
                else:
                    self.get_logger().warn(f'Agarre fallido en {self.cube_name}; esperando siguiente cubo.')
                    if self.cube_name:
                        self.cubos_ignorados.add(self.cube_name)
                    self.enviar_pinza_directa(GRIPPER_ABIERTO)
                    self.cambiar_estado('ESPERA_CUBO')

        elif self.state == 'SOBRE_DESTINO':
            dest = DESTINOS[self.idx_piramide]
            sobre = [dest[0], dest[1], dest[2] + ALTURA_SOBRE]
            self.enviar_cartesiano(sobre, GRIPPER_CERRADO)
            self.enviar_pinza_directa(GRIPPER_CERRADO, effort=2.0)

            if self.cerca_de(sobre, tol=0.02) or elapsed > 2.5:
                self.cambiar_estado('DEPOSITAR')

        elif self.state == 'DEPOSITAR':
            dest = DESTINOS[self.idx_piramide]
            deposito = [dest[0], dest[1], dest[2] + 0.004]
            self.enviar_cartesiano(deposito, GRIPPER_CERRADO)
            self.enviar_pinza_directa(GRIPPER_CERRADO, effort=2.0)

            if self.cerca_de(deposito, tol=0.012) or elapsed > 1.5:
                self.cambiar_estado('SOLTAR')

        elif self.state == 'SOLTAR':
            dest = DESTINOS[self.idx_piramide]
            deposito = [dest[0], dest[1], dest[2] + 0.004]
            self.enviar_cartesiano(deposito, GRIPPER_ABIERTO)
            self.enviar_pinza_directa(GRIPPER_ABIERTO, effort=1.5)

            if elapsed >= T_SOLTAR:
                if self.cube_name:
                    self.cubos_ignorados.add(self.cube_name)
                self.cambiar_estado('RETIRADA')

        elif self.state == 'RETIRADA':
            dest = DESTINOS[self.idx_piramide]
            sobre = [dest[0], dest[1], dest[2] + ALTURA_SOBRE]
            self.enviar_cartesiano(sobre, GRIPPER_ABIERTO)

            if self.cerca_de(sobre, tol=0.025) or elapsed > 1.0:
                self.idx_piramide += 1
                self.get_logger().info(f'Cubo colocado ({self.idx_piramide}/{len(DESTINOS)}).')
                self.cambiar_estado('ESPERA_CUBO')


def main():
    rclpy.init()
    node = PiramideFSMNode()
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