#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Header
import cv2
from cv_bridge import CvBridge
from threading import Thread
from time import sleep

class WebCamNode(Node):
    def __init__(self):
        super().__init__('web_cam_node')
        self.declare_parameter('camera_index', 0)
        self.camera_index = self.get_parameter('camera_index').value
        self.declare_parameter('frame_id', 'web_cam_optical_frame')
        self.frame_id = self.get_parameter('frame_id').value

        self.publisher_ = self.create_publisher(Image, 'camera/image', 10)
        self.bridge = CvBridge()

        self.capture_thread = Thread(target=self.capture_frames)
        self.capture_thread.start()
        
        #esperar a que la camara inicialice, puede ser objeto de error
        sleep(2) # segundos

    def capture_frames(self):
        cap = cv2.VideoCapture(self.camera_index)
        if not cap.isOpened():
            self.get_logger().error(f"Cannot open camera with index {self.camera_index}")
            return

        while rclpy.ok():
            ret, frame = cap.read()
            if not ret:
                self.get_logger().error("Failed to capture frame")
                break

            # Convert the frame to ROS Image message
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = self.frame_id
            ros_image = self.bridge.cv2_to_imgmsg(
                frame,
                encoding='bgr8',
                header=header,
            )
            self.publisher_.publish(ros_image)

        cap.release()

def main(args=None):
    rclpy.init(args=args)
    node = WebCamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
