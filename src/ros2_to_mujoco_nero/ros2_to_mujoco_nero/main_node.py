#!/usr/bin/env python3
import rclpy
import os
import numpy as np
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String, Bool, Int8, Float64MultiArray
from geometry_msgs.msg import Pose
"""This node has to be started after the ros2_to_mujoco_nero package has been 
launched. It will start the main loop of the simulation and will also ensure 
that all the nodes ar up and running"""

class MainNode(Node):
    def __init__(self):
        super().__init__('main_node')
        self.get_logger().info('Main node has been started.')
        
        # atributes
        self.timer_pr = 0.01 # 100Hz
        self.start_sent = False
        self.model_path = self.resolve_model_path()
        model_path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        input_obj_qos = QoSProfile(depth=10)
        
        # publishers
        self.publisher = self.create_publisher(
            Bool,
            'start_running_nodes',
            model_path_qos,
        )
        self.publisher_model_path = self.create_publisher(
            String,
            '/model_path',
            model_path_qos,
        )
        self.publisher_obj_position = self.create_publisher(Float64MultiArray, '/obj_point', model_path_qos)

        model_path_msg = String()
        model_path_msg.data = self.model_path
        self.publisher_model_path.publish(model_path_msg)
        
        # Publish the start command once, after the launched nodes have had
        # time to create their subscriptions.
        self.start_timer = self.create_timer(0.5, self.publish_start_once)

        #subscriptions
        self.subscription_mujoco = self.create_subscription(Bool, 'mujoco_ready', self.mujoco_ready_callback, model_path_qos)
        self.subscription_interface = self.create_subscription(Bool, 'interface_ready', self.interface_ready_callback, model_path_qos)
        self.subscription_generator = self.create_subscription(Bool, 'generator_ready', self.controller_ready_callback, model_path_qos)
        self.subscription_intermediary = self.create_subscription(Bool, 'intermediary_ready', self.intermediary_ready_callback, model_path_qos)
        
        self.subscription_obj_position = self.create_subscription(Float64MultiArray, 'input_obj_position', self.input_obj_position_callback, input_obj_qos)
        
    def resolve_model_path(self):
        """Modelo MuJoCo publicado en /model_path, en este orden:
        1. parametro ROS 'model_path'
        2. variable de entorno NERO_SCENE_XML
        3. models/agilex_nero/scene.xml instalado en el share de ros2_to_mujoco_nero
           (copia de src/models_for_simulation, ver setup.py)
        """
        param = str(self.declare_parameter('model_path', '').value)
        env = os.environ.get('NERO_SCENE_XML', '')
        if param:
            path, source = param, "parametro 'model_path'"
        elif env:
            path, source = env, 'NERO_SCENE_XML'
        else:
            path = os.path.join(get_package_share_directory('ros2_to_mujoco_nero'),
                                'models', 'agilex_nero', 'scene.xml')
            source = 'share de ros2_to_mujoco_nero'
        path = os.path.abspath(os.path.expanduser(path))
        if os.path.isfile(path):
            self.get_logger().info(f'Modelo MuJoCo ({source}): {path}')
        else:
            self.get_logger().error(
                f'No existe el modelo MuJoCo ({source}): {path}. '
                "Usa el parametro 'model_path' o la variable NERO_SCENE_XML.")
        return path

    # callbacks
    def publish_start_once(self):
        if self.start_sent:
            return

        self.publisher.publish(Bool(data=True))
        self.start_sent = True
        self.start_timer.cancel()
        self.get_logger().info('Published /start_running_nodes once.')

    def mujoco_ready_callback(self, msg):
        if msg.data:
            self.get_logger().info('Mujoco is ready.')

    def interface_ready_callback(self, msg):
        if msg.data:
            self.get_logger().info('Interface is ready.')

    def controller_ready_callback(self, msg):
        if msg.data:
            self.get_logger().info('Controller is ready.')

    def intermediary_ready_callback(self, msg):
        if msg.data:
            self.get_logger().info('Intermediary is ready.')

    def input_obj_position_callback(self, msg):
        self.get_logger().info(f"Received input object position: {msg.data}")
        self.publisher_obj_position.publish(msg)
        # [x, y, z, roll, pitch, yaw]

            
def main(args=None):
    rclpy.init(args=args)
    main_node = MainNode()
    main_node.get_logger().info('Main node is running.')
    try:
        rclpy.spin(main_node)
    except KeyboardInterrupt:
        pass
    main_node.destroy_node()
    rclpy.shutdown()
