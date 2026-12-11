import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped


class PickAndPlaceFSM(Node):
    def __init__(self):
        super().__init__('pick_and_place_fsm')

        # Publicadores hacia la arquitectura de nero_ctrl
        self.pub_cartesian = self.create_publisher(
            Float64MultiArray, '/input_obj_position', 10
        )
        self.pub_joint = self.create_publisher(
            JointState, '/control/move_j', 10
        )

        # Suscriptores de percepción y estado del robot
        self.sub_cube = self.create_subscription(
            PoseStamped, '/cube/pose', self.cube_callback, 10
        )
        self.sub_joints = self.create_subscription(
            JointState, '/feedback/joint_states', self.joints_callback, 10
        )

        # Variables de estado
        self.state = 'HOME'
        self.state_enter_time = time.time()
        self.cube_pose = None
        self.prev_cube_x = None
        self.prev_cube_t = None
        self.belt_vx = 0.0
        self.gripper_pos = 0.08

        # Orientación fija de agarre (ajustar según tu herramienta)
        self.grasp_rpy = [-95.0, 74.0, -179.0]
        self.home_xyz = [-0.35, 0.0, 0.30]
        self.drop_xyz = [-0.25, -0.25, 0.25]

        # Bucle de control a 20 Hz
        self.timer = self.create_timer(0.05, self.control_loop)

    def joints_callback(self, msg: JointState):
        if 'gripper' in msg.name:
            idx = msg.name.index('gripper')
            self.gripper_pos = msg.position[idx]

    def cube_callback(self, msg: PoseStamped):
        now = time.time()
        x = msg.pose.position.x
        if self.prev_cube_x is not None and (now - self.prev_cube_t) > 0.01:
            self.belt_vx = (x - self.prev_cube_x) / (now - self.prev_cube_t)
        self.prev_cube_x = x
        self.prev_cube_t = now
        self.cube_pose = msg.pose.position

    def send_cartesian(self, x, y, z, gripper_width):
        msg = Float64MultiArray()
        msg.data = [
            float(x), float(y), float(z),
            self.grasp_rpy[0], self.grasp_rpy[1], self.grasp_rpy[2],
            float(gripper_width)
        ]
        self.pub_cartesian.publish(msg)

    def send_gripper_direct(self, width, effort=1.5):
        """Garantiza que el gripper físico reciba torque explícito."""
        msg = JointState()
        msg.name = ['gripper']
        msg.position = [float(width)]
        msg.effort = [float(effort)]
        self.pub_joint.publish(msg)

    def change_state(self, new_state):
        self.get_logger().info(f'Transición: {self.state} -> {new_state}')
        self.state = new_state
        self.state_enter_time = time.time()

    def control_loop(self):
        elapsed = time.time() - self.state_enter_time

        if self.state == 'HOME':
            self.send_cartesian(*self.home_xyz, 0.08)
            self.send_gripper_direct(0.08, effort=1.5)
            # Detectar cubo entrando en la ventana de trabajo
            if self.cube_pose is not None and -0.50 <= self.cube_pose.x <= -0.30:
                self.change_state('PRE_GRASP')

        elif self.state == 'PRE_GRASP':
            # Adelantar 0.6 s de desplazamiento de cinta
            x_pred = self.cube_pose.x + self.belt_vx * 0.6
            self.send_cartesian(x_pred, self.cube_pose.y, self.cube_pose.z + 0.10, 0.08)
            if elapsed > 0.8:
                self.change_state('DESCEND')

        elif self.state == 'DESCEND':
            x_pred = self.cube_pose.x + self.belt_vx * 0.3
            self.send_cartesian(x_pred, self.cube_pose.y, self.cube_pose.z, 0.08)
            if elapsed > 0.6:
                self.change_state('CLOSE_GRIPPER')

        elif self.state == 'CLOSE_GRIPPER':
            self.send_gripper_direct(0.02, effort=1.8)
            if elapsed > 0.5:
                # Verificar si atrapó el cubo (ancho mayor a 1 cm) o cerró en vacío
                if self.gripper_pos > 0.01:
                    self.change_state('LIFT')
                else:
                    self.get_logger().warn('Agarre fallido, volviendo a HOME')
                    self.change_state('HOME')

        elif self.state == 'LIFT':
            self.send_cartesian(self.cube_pose.x, self.cube_pose.y, self.cube_pose.z + 0.15, 0.02)
            if elapsed > 0.7:
                self.change_state('RELEASE')

        elif self.state == 'RELEASE':
            self.send_cartesian(*self.drop_xyz, 0.02)
            if elapsed > 1.2:
                self.send_gripper_direct(0.08, effort=1.5)
            if elapsed > 1.7:
                self.change_state('HOME')


def main():
    rclpy.init()
    node = PickAndPlaceFSM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()