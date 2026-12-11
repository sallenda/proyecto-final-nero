#!/usr/bin/env python3
"""Bridge vision targets to Nero control and run the initial pickup sequence."""

import math
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray


# Set to (x, y, z) in base_link meters once the pickup pose is measured.
PICKUP_POSITION = None

ARM_JOINT_NAMES = tuple(f'joint{index}' for index in range(1, 8))
GRIPPER_JOINT_NAME = 'gripper'
WORKSPACE_MIN = (0.20, -0.45, 0.15)
WORKSPACE_MAX = (0.5,  0.45, 0.5)


class MiddleAIControlNode(Node):
	"""Sequence pickup motion, then forward significant vision updates."""

	def __init__(self):
		super().__init__('middle_ai_control_node')

		self.declare_parameter('base_frame_id', 'base_link')
		self.declare_parameter('default_rpy_deg', [0.0, 0.0, 0.0])
		self.declare_parameter('open_gripper_width_m', 0.1)
		self.declare_parameter('closed_gripper_width_m', 0.0)
		self.declare_parameter('lift_offset_m', 0.1)
		self.declare_parameter('position_change_threshold', 0.1)
		self.declare_parameter('minimum_reference_distance_m', 0.01)
		self.declare_parameter('arm_joint_tolerance_rad', 0.03)
		self.declare_parameter('gripper_tolerance_m', 0.01)
		self.declare_parameter('motion_timeout_sec', 60.0)

		self.base_frame_id = self.get_parameter('base_frame_id').value
		self.default_rpy_deg = tuple(
			float(value)
			for value in self.get_parameter('default_rpy_deg').value
		)
		if len(self.default_rpy_deg) != 3 or not all(
			math.isfinite(value) for value in self.default_rpy_deg
		):
			raise ValueError('default_rpy_deg must contain three finite angles.')

		self.open_gripper_width_m = float(
			self.get_parameter('open_gripper_width_m').value
		)
		self.closed_gripper_width_m = float(
			self.get_parameter('closed_gripper_width_m').value
		)
		self.lift_offset_m = float(self.get_parameter('lift_offset_m').value)
		self.position_change_threshold = float(
			self.get_parameter('position_change_threshold').value
		)
		self.minimum_reference_distance_m = float(
			self.get_parameter('minimum_reference_distance_m').value
		)
		self.arm_joint_tolerance_rad = float(
			self.get_parameter('arm_joint_tolerance_rad').value
		)
		self.gripper_tolerance_m = float(
			self.get_parameter('gripper_tolerance_m').value
		)
		self.motion_timeout_sec = float(
			self.get_parameter('motion_timeout_sec').value
		)
		self.pickup_position = self._validate_pickup_position(PICKUP_POSITION)

		self.latest_vision_position = None
		self.last_forwarded_vision_position = None
		self.pending_vision_position = None
		self.phase = 'waiting_for_target'
		self.current_stage = None
		self.expected_joint_positions = None
		self.latest_joint_positions = {}
		self.motion_deadline = None
		self.ik_convergence_received = False
		self.cooldown_until = None
		self.pickup_warning_logged = False

		self.target_publisher = self.create_publisher(
			Float64MultiArray,
			'/input_obj_position',
			10,
		)
		self.create_subscription(
			PointStamped,
			'/object/position',
			self.vision_position_callback,
			10,
		)
		self.create_subscription(
			JointState,
			'/ik/ik_result',
			self.ik_result_callback,
			10,
		)
		self.create_subscription(
			JointState,
			'/feedback/joint_states',
			self.joint_feedback_callback,
			10,
		)
		self.create_subscription(
			Bool,
			'/ik/target_converged',
			self.ik_target_converged_callback,
			10,
		)
		self.create_timer(0.1, self.check_motion_progress)

		if self.pickup_position is None:
			self.get_logger().info(
				'Pickup position is unset; incoming targets will be held until '
				'PICKUP_POSITION is configured.'
			)
		self.get_logger().info(
			'AI control bridge started; vision targets are expected in '
			f"'{self.base_frame_id}' in meters."
		)

	@staticmethod
	def _validate_pickup_position(position):
		if position is None:
			return None
		values = tuple(float(value) for value in position)
		if len(values) != 3 or not all(math.isfinite(value) for value in values):
			raise ValueError('PICKUP_POSITION must be three finite XYZ values.')
		return values

	def _clamp_to_workspace(self, pos):
		return tuple(float(min(max(value, lower), upper)) for value, lower, upper in zip(pos, WORKSPACE_MIN, WORKSPACE_MAX))

	def vision_position_callback(self, msg):
		if self.cooldown_until is not None:
			if time.monotonic() < self.cooldown_until:
				return
			self.cooldown_until = None

		if msg.header.frame_id != self.base_frame_id:
			return

		raw_pos = (msg.point.x, msg.point.y, msg.point.z)
		if not all(math.isfinite(value) for value in raw_pos):
			return

		self.latest_vision_position = self._clamp_to_workspace(raw_pos)

		if self.phase == 'failed':
			return

		if self.phase == 'waiting_for_target':
			if self.pickup_position is None:
				if not self.pickup_warning_logged:
					self.get_logger().warning('Set PICKUP_POSITION first.')
					self.pickup_warning_logged = True
				return
			self.phase = 'pickup'
			self.send_waypoint(self.pickup_position, self.open_gripper_width_m, 'pickup_open')
			return

		# SEGUIMIENTO EN TIEMPO REAL: actualizar objetivo incluso mientras se mueve ('vision_track')
		if self.phase == 'active' and self.current_stage in (None, 'vision_track'):
			self.pending_vision_position = self.latest_vision_position
			self.forward_pending_vision_position()

	def send_waypoint(self, position, gripper_width_m, stage):
		rpy_rad = [math.radians(degree) for degree in self.default_rpy_deg]
		command = Float64MultiArray()
		command.data = [
			*position,
			*rpy_rad,
			float(gripper_width_m),
		]
		self.current_stage = stage
		self.expected_joint_positions = None
		self.ik_convergence_received = False
		self.cooldown_until = None
		self.motion_deadline = time.monotonic() + self.motion_timeout_sec
		self.target_publisher.publish(command)

	def ik_result_callback(self, msg):
		if self.current_stage is None:
			return

		joint_positions = dict(zip(msg.name, msg.position))
		required_names = ARM_JOINT_NAMES + (GRIPPER_JOINT_NAME,)
		if any(name not in joint_positions for name in required_names):
			self.get_logger().warning(
				'Ignoring IK result without all seven arm joints and gripper.'
			)
			return

		expected = {
			name: float(joint_positions[name]) for name in required_names
		}
		if not all(math.isfinite(value) for value in expected.values()):
			self.get_logger().warning('Ignoring non-finite IK joint result.')
			return

		self.expected_joint_positions = expected

	def joint_feedback_callback(self, msg):
		self.latest_joint_positions.update(
			{
				name: float(position)
				for name, position in zip(msg.name, msg.position)
				if math.isfinite(position)
			}
		)

	def ik_target_converged_callback(self, msg):
		if not msg.data or self.current_stage is None:
			return

		self.ik_convergence_received = True
		self.cooldown_until = time.monotonic() + 3.0
		self.get_logger().info(
			f'IK converged for {self.current_stage}; holding target updates '
			'for 3 seconds.'
		)

	def check_motion_progress(self):
		if self.current_stage is None:
			return

		if time.monotonic() >= self.motion_deadline:
			failed_stage = self.current_stage
			self.current_stage = None
			self.phase = 'failed'
			self.get_logger().error(
				f'Timed out waiting for {failed_stage} IK result or joint feedback; '
				'pausing target forwarding.'
			)
			return

		if not self.ik_convergence_received:
			return
		if self.cooldown_until is not None:
			if time.monotonic() < self.cooldown_until:
				return
			self.cooldown_until = None

		if self.expected_joint_positions is None:
			return

		target_gripper_width = self.expected_joint_positions.get(
			GRIPPER_JOINT_NAME,
		)
		current_gripper_width = self.latest_joint_positions.get(
			GRIPPER_JOINT_NAME,
		)
		if target_gripper_width is None or current_gripper_width is None:
			return
		if abs(current_gripper_width - target_gripper_width) > self.gripper_tolerance_m:
			return

		self.waypoint_reached()

	def forward_pending_vision_position(self):
		position = self.pending_vision_position
		if position is None:
			return
		if not self.position_change_is_significant(position):
			self.pending_vision_position = None
			return

		self.pending_vision_position = None
		self.last_forwarded_vision_position = position
		# Mantener la pinza CERRADA mientras persigue la mano en movimiento
		self.send_waypoint(position, self.closed_gripper_width_m, 'vision_track')

	def waypoint_reached(self):
		completed_stage = self.current_stage
		self.current_stage = None
		self.expected_joint_positions = None
		self.motion_deadline = None
		self.ik_convergence_received = False
		self.cooldown_until = None

		if completed_stage == 'pickup_open':
			self.send_waypoint(self.pickup_position, self.closed_gripper_width_m, 'pickup_close')
		elif completed_stage == 'pickup_close':
			lift_pos = (self.pickup_position[0], self.pickup_position[1], self.pickup_position[2] + self.lift_offset_m)
			self.send_waypoint(lift_pos, self.closed_gripper_width_m, 'pickup_lift')
		elif completed_stage == 'pickup_lift':
			self.phase = 'active'
			self.pending_vision_position = self.latest_vision_position
			self.forward_pending_vision_position()
		elif completed_stage == 'vision_track':
			# Si la mano se movió mientras llegábamos, seguir persiguiendo; si está quieta, abrir pinza
			if (
				self.latest_vision_position is not None
				and self.last_forwarded_vision_position is not None
				and self.position_change_is_significant(self.latest_vision_position)
			):
				self.pending_vision_position = self.latest_vision_position
				self.forward_pending_vision_position()
			elif self.last_forwarded_vision_position is not None:
				self.send_waypoint(
					self.last_forwarded_vision_position,
					self.open_gripper_width_m,
					'vision_release',
				)
		elif completed_stage == 'vision_release':
			self.get_logger().info('Entrega completada. Listo para siguiente ciclo.')
			self.phase = 'waiting_for_target'
			self.last_forwarded_vision_position = None
			self.cooldown_until = time.monotonic() + 3.0

	def position_change_is_significant(self, position):
		previous = self.last_forwarded_vision_position
		if previous is None:
			return True

		distance = math.sqrt(sum(
			(current - old) ** 2
			for current, old in zip(position, previous)
		))
		reference_distance = max(
			math.sqrt(sum(value ** 2 for value in previous)),
			self.minimum_reference_distance_m,
		)
		return distance > self.position_change_threshold * reference_distance


def main(args=None):
	rclpy.init(args=args)
	node = MiddleAIControlNode()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()
