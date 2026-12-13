#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped
from agx_arm_msgs.msg import AgxArmStatus
from rclpy.qos import QoSProfile, DurabilityPolicy

import numpy as np


class Mid(Node):
    def __init__(self):
        super().__init__("mid")
        self.get_logger().info("Starting Mid node...")
        self.sub_llegue = self.create_subscription(Bool, "llegue", self.cb_llegue, 1)
        #self.pub_obj_point = self.create_publisher(Float64MultiArray, "/obj_point", 1)
        self.pub_obj_point = self.create_publisher(JointState, 'ik/ik_result', 1)
        target_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_ik_target = self.create_publisher(
            Float64MultiArray,
            '/obj_point',
            target_qos,
        )
        self.pub_obj_point_mujoco = self.create_publisher(
            Float64MultiArray,
            '/inverse_kinematics_result',
            10,
        )
        self.sub_vision = self.create_subscription(
            PointStamped,
            "/closest_hand_point",
            self.cb_vision,
            10,
        )
        self.sub_joint_states = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            10,
        )
        self.sub_ik_result = self.create_subscription(
            Float64MultiArray,
            "/inverse_kinematics_result",
            self.ik_result_callback,
            10,
        )
        self.sub_feedback = self.create_subscription(
            AgxArmStatus,
            "/feedback/arm_status",
            self.cb_feedback,
            10,
        )
        self.estado = "home_init"
        self.feedback_pre = None
        self.entregando = False
        self.current_joint_positions = None
        self.active_joint_target = None
        self.active_motion = None
        self.ik_solver_done = False
        self.ik_settle_complete = False
        self.ik_settle_timer = None
        self.sequence = []
        self.sequence_index = 0

        self.msg_point_home = JointState()
        self.msg_point_home.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_home.position = self.transform_deg2rad_joints([-4.5, -7.2, 1.3, 117.4, -2.903, -2.9, 68.8, 0.0])
        self.msg_point_home.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_papa_up_open = JointState()
        self.msg_point_papa_up_open.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_papa_up_open.position = self.transform_deg2rad_joints([35.9, 14.6, 18.5, 88.9, -6.7, 31.8, 81.3, 0.0])
        self.msg_point_papa_up_open.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_papa_down_open = JointState()
        self.msg_point_papa_down_open.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_papa_down_open.position = self.transform_deg2rad_joints([39.3, 23.8, 19.6, 93.7, -15.5, -35.4, 72.9, 0.0])
        self.msg_point_papa_down_open.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_papa_down_closed = JointState()
        self.msg_point_papa_down_closed.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_papa_down_closed.position = self.transform_deg2rad_joints([39.3, 23.8, 19.6, 93.7, -15.5, -35.4, 72.9, 0.1])
        self.msg_point_papa_down_closed.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_papa_up_closed = JointState()
        self.msg_point_papa_up_closed.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_papa_up_closed.position = self.transform_deg2rad_joints([35.9, 14.6, 18.5, 88.9, -6.7, 31.8, 81.3, 0.1])
        self.msg_point_papa_up_closed.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_pre_mano = JointState()
        self.msg_point_pre_mano.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_pre_mano.position = self.transform_deg2rad_joints([-4.4, 20.0, 0.1, 76.6, -2.9, -2.9, 76.7, 0.1])
        self.msg_point_pre_mano.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.startup_timer = self.create_timer(4.0, self.send_initial_home)

    def send_initial_home(self):
        self.startup_timer.cancel()
        self.get_logger().info("Moving to home position...")
        self.send_joint_target("home_init", self.msg_point_home)

    def cb_vision(self, msg):
        point = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=float)
        if not np.all(np.isfinite(point)):
            self.get_logger().error("Ignoring non-finite closest hand point.")
            return

        if self.estado not in ("home_init", "home") or self.entregando:
            self.get_logger().info(
                f"Ignoring hand point while sequence is in state '{self.estado}'."
            )
            return

        if self.estado == "home_init":
            self.startup_timer.cancel()
        self.start_sequence(msg)

    def start_sequence(self, point_msg):
        x, y, z = point_msg.point.x, point_msg.point.y, point_msg.point.z
        roll, pitch, yaw = np.deg2rad([-90.0, 80.0, 179.0])
        self.sequence = [
            ("papa_up_open", "joint", self.msg_point_papa_up_open),
            ("papa_down_open", "joint", self.msg_point_papa_down_open),
            ("papa_down_closed", "joint", self.msg_point_papa_down_closed),
            ("papa_up_closed", "joint", self.msg_point_papa_up_closed),
            ("pre_mano", "joint", self.msg_point_pre_mano),
            ("mano_closed", "ik", [x, y, z, roll, pitch, yaw, 0.1]),
            ("mano_open", "ik", [x, y, z, roll, pitch, yaw, 0.0]),
            ("home", "joint", self.msg_point_home),
        ]
        self.sequence_index = 0
        self.entregando = True
        self.get_logger().info(
            f"Starting pick sequence for point ({x:.3f}, {y:.3f}, {z:.3f})."
        )
        self.publish_sequence_step()

    def publish_sequence_step(self):
        if self.sequence_index >= len(self.sequence):
            self.estado = "home"
            self.entregando = False
            self.sequence = []
            self.get_logger().info("Sequence complete; waiting for the next hand point.")
            return

        self.estado, command_type, target = self.sequence[self.sequence_index]
        self.get_logger().info(f"Executing sequence state: {self.estado}")
        if command_type == "joint":
            self.send_joint_target(self.estado, target)
            return

        self.active_motion = "ik"
        self.active_joint_target = None
        self.ik_solver_done = False
        self.ik_settle_complete = False
        command = Float64MultiArray()
        command.data = list(target)
        self.pub_ik_target.publish(command)

    def send_joint_target(self, state, target):
        positions = np.asarray(target.position, dtype=float)
        if positions.shape != (8,) or not np.all(np.isfinite(positions)):
            self.get_logger().error(
                f"Cannot send joint target for '{state}'; expected 8 finite positions."
            )
            return

        self.estado = state
        self.active_motion = "joint"
        self.active_joint_target = positions
        self.ik_solver_done = False
        self.pub_obj_point.publish(target)
        self.publish_mujoco_command(target)
        self.check_joint_target_reached()

    def cb_llegue(self, msg):
        if self.active_motion != "ik":
            return
        if not msg.data:
            self.get_logger().error(
                f"IK failed in state '{self.estado}'; aborting the sequence."
            )
            if self.ik_settle_timer is not None:
                self.ik_settle_timer.cancel()
                self.ik_settle_timer = None
            self.active_motion = None
            self.active_joint_target = None
            self.sequence = []
            self.sequence_index = 0
            self.entregando = False
            self.estado = "home"
            return

        self.get_logger().info("IK calculation completed.")
        self.ik_solver_done = True
        if self.current_joint_positions is None:
            self.complete_active_motion()
        elif self.ik_settle_timer is None:
            self.ik_settle_timer = self.create_timer(
                0.1,
                self.finish_ik_result_settle,
            )

    def joint_state_callback(self, msg):
        if len(msg.position) < 8:
            return
        positions = np.asarray(msg.position[:8], dtype=float)
        if not np.all(np.isfinite(positions)):
            self.get_logger().error("Ignoring non-finite simulated joint state.")
            return
        self.current_joint_positions = positions
        self.check_joint_target_reached()

    def ik_result_callback(self, msg):
        if self.active_motion != "ik":
            return
        positions = np.asarray(msg.data, dtype=float)
        if positions.shape != (8,) or not np.all(np.isfinite(positions)):
            self.get_logger().error("Ignoring invalid IK command while waiting for motion.")
            return
        self.active_joint_target = positions
        if self.ik_solver_done and self.ik_settle_complete:
            self.check_joint_target_reached()

    def finish_ik_result_settle(self):
        self.ik_settle_timer.cancel()
        self.ik_settle_timer = None
        self.ik_settle_complete = True
        self.check_joint_target_reached()

    def check_joint_target_reached(self):
        if self.active_motion not in ("joint", "ik"):
            return
        if (
            self.active_motion == "ik"
            and (not self.ik_solver_done or not self.ik_settle_complete)
        ):
            return
        if self.current_joint_positions is None or self.active_joint_target is None:
            return

        target = self.active_joint_target.copy()
        target[7] = np.clip(target[7], 0.0, 0.05)
        tolerances = np.array([0.09] * 7 + [0.005])
        if np.all(np.abs(self.current_joint_positions - target) <= tolerances):
            self.complete_active_motion()

    def complete_active_motion(self):
        if self.active_motion is None:
            return

        completed_state = self.estado
        self.active_motion = None
        self.active_joint_target = None
        self.get_logger().info(f"Reached sequence state: {completed_state}")

        if completed_state == "home_init":
            self.estado = "home"
            self.get_logger().info("Ready for a hand point.")
            return

        self.sequence_index += 1
        self.publish_sequence_step()

    def publish_mujoco_command(self, msg):
        if isinstance(msg, JointState):
            positions = msg.position
        elif isinstance(msg, Float64MultiArray):
            positions = msg.data
        elif isinstance(msg, (list, tuple)):
            positions = msg
        else:
            self.get_logger().error(
                f"Cannot send {type(msg).__name__} as a MuJoCo joint command."
            )
            return

        command = Float64MultiArray()
        command.data = list(positions)
        self.pub_obj_point_mujoco.publish(command)


    def cb_feedback(self, msg):
        motion_status = int(msg.motion_status)
        if motion_status != self.feedback_pre:
            self.get_logger().info(
                f"Arm motion_status changed to {motion_status}."
            )
        if (
            self.feedback_pre == 1
            and motion_status == 0
            and self.active_motion == "joint"
        ):
            self.complete_active_motion()
        self.feedback_pre = motion_status



    def transform_deg2rad(self, position):
        roll, pitch, yaw = np.deg2rad(position[3:6])
        return [position[0], position[1], position[2], roll, pitch, yaw, position[6]]
    
    def transform_deg2rad_joints(self, position):
        j1, j2, j3, j4, j5, j6, j7 = np.deg2rad(position[0:7])
        return [j1, j2, j3, j4, j5, j6, j7, position[7]]



def main():
    rclpy.init()
    nodo = Mid()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
        
            
