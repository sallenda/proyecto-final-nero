#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped
from agx_arm_msgs.msg import AgxArmStatus

import numpy as np
import time


class Mid(Node):
    def __init__(self):
        super().__init__("mid")
        self.sub_llegue = self.create_subscription(Bool, "llegue", self.cb_llegue, 1)
        #self.pub_obj_point = self.create_publisher(Float64MultiArray, "/obj_point", 1)
        self.pub_obj_point = self.create_publisher(JointState, 'ik/ik_result', 1)
        self.sub_vision = self.create_subscription(PointStamped, "/closest_hand_point", self.cb_llegue, 10)
        self.sub_feedback = self.create_subscription(
            AgxArmStatus,
            "/feedback/arm_status",
            self.cb_feedback,
            10,
        )
        self.estado = "home_init"
        self.feedback_pre = None

        self.msg_point_home = JointState()
        self.msg_point_home.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_home.position = self.transform_deg2rad_joints([-4.557, -7.231, 1.387, 117.435, -2.903, -2.986, 68.817, 0.0])
        self.msg_point_home.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        time.sleep(4)
        self.pub_obj_point.publish(self.msg_point_home)
        time.sleep(2)
        self.entregando = False

        self.msg_point_papa_up_open = JointState()
        self.msg_point_papa_up_open.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_papa_up_open.position = self.transform_deg2rad_joints([35.995, 14.698, 18.592, 88.934, -6.709, 31.881, 81.377, 0.0])
        self.msg_point_papa_up_open.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_papa_down_open = JointState()
        self.msg_point_papa_down_open.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_papa_down_open.position = self.transform_deg2rad_joints([39.38, 23.883, 19.606, 93.759, -15.557, -35.433, 72.93, 0.0])
        self.msg_point_papa_down_open.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_papa_down_closed = JointState()
        self.msg_point_papa_down_closed.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_papa_down_closed.position = self.transform_deg2rad_joints([39.38, 23.883, 19.606, 93.759, -15.557, -35.433, 72.93, 0.1])
        self.msg_point_papa_down_closed.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_papa_up_closed = JointState()
        self.msg_point_papa_up_closed.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_papa_up_closed.position = self.transform_deg2rad_joints([35.995, 14.698, 18.592, 88.934, -6.709, 31.881, 81.377, 0.1])
        self.msg_point_papa_up_closed.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_pre_mano = JointState()
        self.msg_point_pre_mano.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "gripper"]
        self.msg_point_pre_mano.position = self.transform_deg2rad_joints([-4.498, 20.060, 0.102, 76.616, -2.91, -2.974, 76.733, 0.1])
        self.msg_point_pre_mano.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        self.msg_point_mano_closed = Float64MultiArray()
        self.msg_point_mano_open = Float64MultiArray()

        
    

    def cb_vision(self, msg):
        if self.estado == "home" and not entregando:
            self.msg_point_mano_closed = self.transform_deg2rad([msg.point.x, msg.point.y, msg.point.z, -90, 80, 179, 0.1])
            self.msg_point_mano_open = self.transform_deg2rad([msg.point.x, msg.point.y, msg.point.z, -90, 80, 179, 0.0])
            self.pub_obj_point.publish(self.msg_point_papa_up_open)
            self.entregando = True

    


    def cb_llegue(self, msg):
        # self.get_logger().info(f"Received /llegue message: {msg.data}")
        if self.estado == "home_init":
            self.estado = "home"
            self.get_logger().info("Transitioned to state: home")
        elif self.estado == "home":
            self.estado = "papa_up_open"
            self.pub_obj_point.publish(self.msg_point_papa_down_open)
            self.get_logger().info("Transitioned to state: papa_up_open")
        elif self.estado == "papa_up_open":
            self.estado = "papa_down_open"
            self.pub_obj_point.publish(self.msg_point_papa_down_closed)
            self.get_logger().info("Transitioned to state: papa_down_open")
        elif self.estado == "papa_down_open":
            self.estado = "papa_down_closed"
            self.pub_obj_point.publish(self.msg_point_papa_up_closed)
            self.get_logger().info("Transitioned to state: papa_down_closed")
        elif self.estado == "papa_down_closed":
            self.estado = "papa_up_closed"
            self.pub_obj_point.publish(self.msg_point_pre_mano)
            self.get_logger().info("Transitioned to state: papa_up_closed")
        elif self.estado == "papa_up_closed":
            self.estado = "pre_mano"
            self.pub_obj_point.publish(self.msg_point_mano_closed)
            self.get_logger().info("Transitioned to state: papa_up_closed")
        elif self.estado == "pre_mano":
            self.estado = "mano_closed"
            self.pub_obj_point.publish(self.msg_point_mano_open)
            self.get_logger().info("Transitioned to state: pre_mano")
        elif self.estado == "mano_closed":
            self.estado = "mano_open"
            self.  pub_obj_point.publish(self.msg_point_home)
            self.get_logger().info("Transitioned to state: mano_closed")
        elif self.estado == "mano_open":
            self.estado = "home"
            self.entregando = False
            self.get_logger().info("Transitioned to state: mano_open")
    

    def cb_feedback(self, msg):
        motion_status = int(msg.motion_status)
        if motion_status != self.feedback_pre:
            self.get_logger().info(
                f"Arm motion_status changed to {motion_status}."
            )
        if self.feedback_pre == 1 and motion_status == 0:
            self.cb_llegue(Bool(data=True))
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
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
        
            
