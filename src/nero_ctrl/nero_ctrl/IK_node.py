#!/usr/bin/env python3
import rclpy
import os
import sys
import time
import threading
import mujoco
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String, Bool, Float64MultiArray
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
"""This nodes handle the inverse kinematics calculation and send the reasult to
the controller node and then to the indermediary node"""

ARM_JOINT_NAMES = tuple(f'joint{index}' for index in range(1, 8))

class InverseKinematicsNodeBodyJacobian(Node):
    def __init__(self):
        super().__init__('inverse_kinematics_node')
        self.get_logger().info('Inverse Kinematics Node has been started.')

        #threads
        self.ik_condition = threading.Condition()
        self.pending_target = None
        self.target_generation = 0
        self.feedback_generation = 0
        self.processed_feedback_generation = 0
        self.cooldown_until = None
        self.stop_ik_thread = False

        self.mujoco_lock = threading.Lock()
        # QoS profile 
        latch_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        model_path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        
        # atributes 
        self.timer_pr = 0.01 # 100Hz
        self.init_q = None
        self.init_vel = None
        self.current_q = None
        self.feedback_joint_positions = {}
        self.model_path = None
        self.robot_data = None
        self.model = None
        self.current_q = None
        self.body_ids = None
        self.ee_site_ids = None
        self.jacp = None 
        self.jacr = None
        self.ready_sent = False
        self.obj_point = None
        self.delayed_result_timer = None
        self.init_pos_get = False

        #publishers
        self.publisher_state = self.create_publisher(Bool, 'inverse_kinematics_ready', latch_qos)
        self.publisher_result = self.create_publisher(JointState, 'ik/ik_result', latch_qos)
        self.target_converged_publisher = self.create_publisher(
            Bool,
            '/ik/target_converged',
            10,
        )

        self.declare_parameter('position_tolerance_m', 0.01)
        self.declare_parameter('orientation_tolerance_rad', 0.05)
        self.position_tolerance_m = float(
            self.get_parameter('position_tolerance_m').value
        )
        self.orientation_tolerance_rad = float(
            self.get_parameter('orientation_tolerance_rad').value
        )

        ik_qos = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE)

        self.subscription = self.create_subscription(
            Bool,
            'start_running_nodes',
            self.start_running_nodes_callback,
            latch_qos,
        )
        
        self.state_subscription = self.create_subscription(
            JointState,
            'ik/joint_states',
            self.state_callback,
            ik_qos,
        )

        self.init_vel_subscription = self.create_subscription(Float64MultiArray, 'init_vel_robot', self.init_vel_callback, 10)

        self.obj_point_subscription = self.create_subscription(Float64MultiArray, '/obj_point', self.obj_point_callback, latch_qos)


        self.get_model_path_subscription = self.create_subscription(
            String,
            '/model_path',
            self.get_model_callback,
            model_path_qos,
        )
        self.init_subscription = self.create_subscription(Bool, 'start_running_nodes', self.start_running_nodes_callback, latch_qos)

        self.ik_thread = threading.Thread(target=self.ik_worker, daemon=True)
        self.ik_thread.start()
    
    
    def ik_worker(self):
        while rclpy.ok():
            with self.ik_condition:
                while not self.stop_ik_thread:
                    now = time.monotonic()
                    if self.cooldown_until is not None:
                        if now < self.cooldown_until:
                            self.ik_condition.wait(
                                timeout=self.cooldown_until - now,
                            )
                            continue
                        self.cooldown_until = None

                    model_ready = (
                        self.model is not None
                        and self.robot_data is not None
                        and self.ee_site_ids is not None
                        and self.jacp is not None
                        and self.jacr is not None
                    )
                    feedback_ready = (
                        self.current_q is not None
                        and self.feedback_generation
                        > self.processed_feedback_generation
                    )
                    if self.pending_target is not None and model_ready and feedback_ready:
                        target = self.pending_target.copy()
                        target_generation = self.target_generation
                        self.processed_feedback_generation = (
                            self.feedback_generation
                        )
                        break
                    self.ik_condition.wait()

                if self.stop_ik_thread:
                    return

            with self.mujoco_lock:
                result, reached = self.calculate_inverse_kinematics(target)
            if result is None:
                continue

            with self.ik_condition:
                if target_generation != self.target_generation:
                    continue

                if reached:
                    self.pending_target = None
                    self.cooldown_until = time.monotonic() + 3.0

                result_msg = JointState()
                result_msg.name = [
                    'joint1', 'joint2', 'joint3', 'joint4',
                    'joint5', 'joint6', 'joint7', 'gripper',
                ]
                result_msg.position = result.tolist()
                result_msg.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
                self.publisher_result.publish(result_msg)

                if reached:
                    self.target_converged_publisher.publish(Bool(data=True))
                    self.get_logger().info(
                        'Measured arm pose reached the target; applying gripper '
                        'target and waiting 3 seconds for the next target.'
                    )


    def obj_point_callback(self, msg):
        target = np.asarray(msg.data, dtype=float)
        if target.shape != (7,) or not np.all(np.isfinite(target)):
            self.get_logger().warning(
                'Ignoring target; expected seven finite values '
                '[x, y, z, roll, pitch, yaw, gripper].'
            )
            return

        with self.ik_condition:
            if (
                self.cooldown_until is not None
                and time.monotonic() < self.cooldown_until
            ):
                return
            self.cooldown_until = None
            self.pending_target = target
            self.target_generation += 1
            self.ik_condition.notify()

    def start_running_nodes_callback(self, msg):
        if msg.data and not self.ready_sent:
            self.get_logger().info('Starting Inverse Kinematics Node.')
            # # command for test
            # command = Float64MultiArray()
            # command.data = [0.0, 0.5, 0.0, -1.0, 0.0, 0.9, 0.0, 0.0] # initial pose
            # self.publisher_result.publish(command)

            self.publisher_state.publish(Bool(data=True))
            self.ready_sent = True

    # get initial pose when robot is ready
    def state_callback(self, msg):
        if not msg.position:
            return

        feedback = dict(zip(msg.name, msg.position))
        if all(name in feedback for name in ARM_JOINT_NAMES):
            arm_positions = [feedback[name] for name in ARM_JOINT_NAMES]
        elif len(msg.position) >= 7:
            arm_positions = msg.position[:7]
        else:
            return

        gripper_width = feedback.get(
            'gripper',
            self.current_q[7] if self.current_q is not None and len(self.current_q) > 7 else 0.0,
        )
        measured_q = np.asarray([*arm_positions, gripper_width], dtype=float)
        if not np.all(np.isfinite(measured_q)):
            return

        feedback_velocities = dict(zip(msg.name, msg.velocity))
        with self.mujoco_lock:
            self.current_q = measured_q
            self.feedback_joint_positions = feedback
            if not self.init_pos_get:
                self.get_logger().info('Robot is in initial state. Ready to receive target positions.')
                self.init_q = self.current_q.copy()
                self.init_pos_get = True
                self._try_assign_model_data()

            if self.robot_data is not None:
                qpos = self._feedback_to_model_qpos()
                if qpos is not None:
                    self.robot_data.qpos[:] = qpos
                if feedback_velocities:
                    qvel = self._feedback_to_model_qvel(feedback_velocities)
                    self.robot_data.qvel[:] = qvel
                mujoco.mj_forward(self.model, self.robot_data)
        with self.ik_condition:
            self.feedback_generation += 1
            self.ik_condition.notify_all()

    def _feedback_to_model_qpos(self):
        qpos = self.robot_data.qpos.copy()
        for index, name in enumerate(ARM_JOINT_NAMES):
            joint_id = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_JOINT,
                name,
            )
            if joint_id < 0:
                return None
            qpos[self.model.jnt_qposadr[joint_id]] = self.current_q[index]

        finger_names = ('gripper_joint1', 'gripper_joint2')
        for index, name in enumerate(finger_names):
            joint_id = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_JOINT,
                name,
            )
            if joint_id < 0:
                continue
            qpos_address = self.model.jnt_qposadr[joint_id]
            if name in self.feedback_joint_positions:
                qpos[qpos_address] = self.feedback_joint_positions[name]
            elif index == 0:
                qpos[qpos_address] = self.current_q[7] / 2.0
            else:
                qpos[qpos_address] = -self.current_q[7] / 2.0
        return qpos

    def _feedback_to_model_qvel(self, feedback_velocities):
        qvel = np.zeros(self.model.nv)
        for name in ARM_JOINT_NAMES + ('gripper_joint1', 'gripper_joint2'):
            if name not in feedback_velocities:
                continue
            joint_id = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_JOINT,
                name,
            )
            if joint_id >= 0:
                qvel[self.model.jnt_dofadr[joint_id]] = feedback_velocities[name]
        return qvel

    # if needed and the rest of code is correct, you can use this to modify velocity, in the beginning of the system this can only be set by launch file
    def init_vel_callback(self, msg):
        if msg.data:
            self.get_logger().info('Robot initial velocity received.')
            # Here you can add logic to handle the robot's initial velocity if needed
            self.init_vel = np.array(msg.data)

    # Math functions
    def calculate_inverse_kinematics(self, target_position):
        if self.current_q is None:
            self.get_logger().error("Current joint positions are not available. Cannot perform inverse kinematics.")
            return None, False
        if self.ee_site_ids is None or 'pinch_site' not in self.ee_site_ids:
            self.get_logger().error("End-effector site ID for 'pinch_site' is not available. Cannot perform inverse kinematics.")
            return None, False
        if self.jacp is None or self.jacr is None:
            self.get_logger().error("Jacobian matrices are not initialized. Cannot perform inverse kinematics.")
            return None, False
        if target_position.shape != (7,) or not np.all(np.isfinite(target_position)):
            self.get_logger().error("Target position must be a 7-element array: [x, y, z, roll, pitch, yaw, gripper_position].")
            return None, False

        target_pos = target_position[:3]
        target_R = self.rpy_to_rotation_matrix(target_position[3:6])
        target_gripper_width = np.clip(target_position[6], 0.0, 0.1)
        measured_q = self.current_q.copy()
        arm_joint_ids = [
            mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_JOINT,
                name,
            )
            for name in ARM_JOINT_NAMES
        ]
        if any(joint_id < 0 for joint_id in arm_joint_ids):
            self.get_logger().error('MuJoCo model or feedback does not contain seven arm joints.')
            return None, False

        q_copy = self._feedback_to_model_qpos()
        if q_copy is None:
            return None, False
        self.robot_data.qpos[:] = q_copy
        mujoco.mj_forward(self.model, self.robot_data)
        ee_id = self.ee_site_ids['pinch_site']

        current_pos = self.robot_data.site_xpos[ee_id].copy()
        current_R = self.robot_data.site_xmat[ee_id].reshape(3, 3).copy()
        e_v = target_pos - current_pos
        R_err = target_R @ current_R.T
        angle = np.arccos(np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0))

        if angle > 1e-6:
            axis = np.array([
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1],
            ])
            norm_axis = np.linalg.norm(axis)
            axis = axis / norm_axis if norm_axis > 1e-6 else np.array([0.0, 0.0, 1.0])
            e_omega = axis * angle
        else:
            e_omega = np.zeros(3)

        if (
            np.linalg.norm(e_v) <= self.position_tolerance_m
            and np.linalg.norm(e_omega) <= self.orientation_tolerance_rad
        ):
            measured_arm_positions = [
                q_copy[self.model.jnt_qposadr[joint_id]]
                for joint_id in arm_joint_ids
            ]
            result = np.concatenate(
                (measured_arm_positions, [target_gripper_width]),
            )
            self.get_logger().info(
                'Measured end-effector pose is within target tolerances.'
            )
            return result, True

        space_error = np.concatenate((e_v, e_omega))
        max_step_cartesian = 0.05
        error_norm = np.linalg.norm(space_error)
        if error_norm > max_step_cartesian:
            space_error = space_error * (max_step_cartesian / error_norm)

        mujoco.mj_jacSite(self.model, self.robot_data, self.jacp, self.jacr, ee_id)
        arm_dof_indices = [
            self.model.jnt_dofadr[joint_id]
            for joint_id in arm_joint_ids
        ]
        jacobian = np.vstack((self.jacp, self.jacr))[:, arm_dof_indices]
        if not np.all(np.isfinite(jacobian)):
            self.get_logger().error('Jacobian contains NaN or Inf; command discarded.')
            return None, False

        adjoint = self.calculate_adj_matrix(current_R, current_pos)
        body_jacobian = np.linalg.solve(adjoint, jacobian)
        body_error = np.linalg.solve(adjoint, space_error)
        delta_q = np.linalg.pinv(body_jacobian) @ body_error
        max_step_joint = 0.1
        delta_norm = np.linalg.norm(delta_q)
        if delta_norm > max_step_joint:
            delta_q *= max_step_joint / delta_norm

        for delta, joint_id in zip(delta_q, arm_joint_ids):
            qpos_address = self.model.jnt_qposadr[joint_id]
            joint_range = self.model.jnt_range[joint_id]
            q_copy[qpos_address] = np.clip(
                q_copy[qpos_address] + delta * 0.2,
                joint_range[0],
                joint_range[1],
            )
        arm_command = [
            q_copy[self.model.jnt_qposadr[joint_id]]
            for joint_id in arm_joint_ids
        ]
        result = np.concatenate((arm_command, [measured_q[7]]))
        if not np.all(np.isfinite(result)):
            self.get_logger().error('IK produced a non-finite command; discarded.')
            return None, False

        return result, False




    def rpy_to_rotation_matrix(self, rpy):
        roll, pitch, yaw = rpy
        cr, sr = np.cos(roll), np.sin(roll)
        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)
        Rx = np.array([[1, 0, 0],
                       [0, cr, -sr],
                       [0, sr, cr]])
        Ry = np.array([[cp, 0, sp],
                       [0, 1, 0],
                       [-sp, 0, cp]])
        Rz = np.array([[cy, -sy, 0],
                       [sy, cy, 0],
                       [0, 0, 1]])
        R = Rz @ Ry @ Rx
        return R

    def vector_to_skew_symmetric(self, p):
        p = np.asarray(p, dtype=float).flatten()
        return np.array([[0, -p[2], p[1]],
                         [p[2], 0, -p[0]],
                         [-p[1], p[0], 0]])
    def calculate_adj_matrix(self, R, p):
        R = np.asarray(R, dtype=float)
        p_skew = self.vector_to_skew_symmetric(p)
        adj = np.zeros((6, 6))
        adj[0:3, 0:3] = R
        # adj[0:3, 3:6] is already zero
        adj[3:6, 0:3] = p_skew @ R
        adj[3:6, 3:6] = R
        return adj

    # Model Functions
    def _try_assign_model_data(self):
        if self.model is None or self.robot_data is None or self.init_q is None:
            return False

        self.assign_model_data(self.init_q, self.init_vel)
        return True

    def assign_model_data(self, init_q, init_vel):
        if self.model is not None and self.robot_data is not None:
            self.current_q = np.asarray(init_q, dtype=float)
            qpos = self._feedback_to_model_qpos()
            if qpos is None:
                return False
            qvel = np.zeros(self.model.nv)
            if init_vel is not None:
                qvel[:min(len(init_vel), self.model.nv)] = init_vel[:self.model.nv]

            self.robot_data.qpos[:] = qpos
            self.robot_data.qvel[:] = qvel
            self.body_ids = {
                self.model.body(i).name: self.model.body(i).id
                for i in range(self.model.nbody) if self.model.body(i).name
                            }
            self.ee_site_ids = {
                self.model.site(i).name: self.model.site(i).id
                for i in range(self.model.nsite) if self.model.site(i).name
                               }
            # assign jacobian matrixes
            self.jacp = np.zeros((3, self.model.nv))
            self.jacr = np.zeros((3, self.model.nv))
            self.get_logger().info('Model data assigned successfully.')
            return True

        else:
            self.get_logger().error('Model or robot data is not initialized. Cannot assign data.')
            return False

    def get_model_callback(self, msg):
        if msg.data:
            with self.mujoco_lock:
                self.model_path = msg.data
                self.model = mujoco.MjModel.from_xml_path(self.model_path)
                self.robot_data = mujoco.MjData(self.model)
                self.get_logger().info(f'Model path received: {self.model_path}')
                self._try_assign_model_data()
            with self.ik_condition:
                self.ik_condition.notify_all()

    # def joint_state_callback(self, msg):
    #     # self.get_logger().info(f"Received joint state: {msg.position}")

    #     # extract the joint positions from the message and store them in current_q

    
    
def main(args=None):
    rclpy.init(args=args)
    inverse_kinematics_node = InverseKinematicsNodeBodyJacobian()
    try:
        rclpy.spin(inverse_kinematics_node)
    except KeyboardInterrupt:
        pass
    with inverse_kinematics_node.ik_condition:
        inverse_kinematics_node.stop_ik_thread = True
        inverse_kinematics_node.ik_condition.notify()
    inverse_kinematics_node.ik_thread.join()
    inverse_kinematics_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
    
# Este nodo debe usar el reloj de la simulacion, con el siguiente parametro
#ros2 run ros2_to_mujoco_nero inverse_kinematics_node --ros-args -p use_sim_time:=true

# to test the comunication only with mujoco node use the following command
"""ros2 topic pub --once /inverse_kinematics_result \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]}"""
