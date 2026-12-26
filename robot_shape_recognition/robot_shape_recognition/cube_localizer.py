#!/usr/bin/env python3
"""Localize the top face of the simulated yellow foam cube."""
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


class CubeLocalizer(Node):
    def __init__(self):
        super().__init__('cube_localizer')
        self.declare_parameter('target_frame', 'arm_base_link')
        self.declare_parameter('cube_size', 0.05)
        self.target_frame = self.get_parameter('target_frame').value
        self.cube_size = self.get_parameter('cube_size').value
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.center_pub = self.create_publisher(PointStamped, '/grasp/object_center', 10)
        self.debug_pub = self.create_publisher(Image, '/grasp/debug_image', qos_profile_sensor_data)
        image_qos = QoSProfile(depth=15)
        self.color = Subscriber(self, Image, '/camera/color/image_raw', qos_profile=image_qos)
        self.depth = Subscriber(self, Image, '/camera/depth/image_raw', qos_profile=image_qos)
        self.info = Subscriber(self, CameraInfo, '/camera/color/camera_info', qos_profile=image_qos)
        self.sync = ApproximateTimeSynchronizer([self.color, self.depth, self.info], 30, 0.035)
        self.pending = deque(maxlen=10)
        self.sync.registerCallback(lambda *messages: self.pending.append(messages))
        self.create_timer(0.1, self.process_pending)

    def process_pending(self):
        # Image callbacks can arrive before their corresponding dynamic TF.
        while self.pending:
            rgb = self.pending[0][0]
            if not self.tf_buffer.can_transform(
                    self.target_frame, rgb.header.frame_id, Time.from_msg(rgb.header.stamp)):
                return
            self.localize(*self.pending.popleft())

    def localize(self, rgb, depth, info):
        if rgb.header.frame_id != depth.header.frame_id or rgb.header.frame_id != info.header.frame_id:
            return
        frame = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
        z = self.bridge.imgmsg_to_cv2(depth, 'passthrough').astype(np.float32)
        if depth.encoding == '16UC1':
            z *= 0.001
        elif depth.encoding != '32FC1':
            return
        if z.shape != frame.shape[:2] or z.shape != (info.height, info.width):
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (12, 80, 50), (42, 255, 255))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return
        contour = max(contours, key=cv2.contourArea)
        if cv2.contourArea(contour) < 40:
            return
        region = np.zeros_like(mask)
        cv2.drawContours(region, [contour], -1, 255, -1)
        region = cv2.erode(region, np.ones((3, 3), np.uint8))
        ys, xs = np.where((region > 0) & np.isfinite(z) & (z > 0.05) & (z < 5.0))
        if len(xs) < 20 or info.k[0] <= 0 or info.k[4] <= 0:
            return
        depth_values = z[ys, xs]
        points = np.column_stack(((xs-info.k[2])*depth_values/info.k[0],
                                  (ys-info.k[5])*depth_values/info.k[4],
                                  depth_values))
        try:
            tf = self.tf_buffer.lookup_transform(self.target_frame, rgb.header.frame_id,
                                                 Time.from_msg(rgb.header.stamp))
        except TransformException:
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        axis = np.array([q.x, q.y, q.z])
        crossed = 2*np.cross(axis, points)
        points = points + q.w*crossed + np.cross(axis, crossed) + [t.x, t.y, t.z]

        # The cube rests on a level surface; the uppermost visible face
        # determines its horizontal center and the known half-height.
        top_z = np.percentile(points[:, 2], 97)
        top = points[np.abs(points[:, 2]-top_z) < 0.004]
        if len(top) < 20:
            return
        low, high = np.percentile(top[:, :2], [2, 98], axis=0)
        if np.min(high-low) < self.cube_size*0.45:
            return
        center = (low+high)/2
        result = PointStamped()
        result.header.stamp = rgb.header.stamp
        result.header.frame_id = self.target_frame
        result.point.x, result.point.y = map(float, center)
        result.point.z = float(np.median(top[:, 2])-self.cube_size/2)
        self.center_pub.publish(result)

        cv2.drawContours(frame, [contour], -1, (0, 255, 0), 2)
        label = f'{result.point.x:.3f}, {result.point.y:.3f}, {result.point.z:.3f} m'
        cv2.putText(frame, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        debug = Image()
        debug.header = rgb.header
        debug.height, debug.width = frame.shape[:2]
        debug.encoding = 'bgr8'
        debug.step = debug.width*3
        debug.data = frame.tobytes()
        self.debug_pub.publish(debug)


def main():
    rclpy.init()
    node = CubeLocalizer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
