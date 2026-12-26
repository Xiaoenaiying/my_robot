#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
import tf_transformations
import math
from action_msgs.msg import GoalStatus

WAYPOINTS = [
    (0.880, -0.048,  90.0),   # 1  (像素 96,147)
    (1.280, -0.848,  0.0),   # 2  (像素 104,163)
    (1.330, -1.848,  -90.0),   # 3  (像素 105,183)
    (0.630, -2.448,  180.0),   # 4  (像素 91,195)
    (0.780, -4.198,  0.0),   # 5  (像素 94,230)
    (-0.270, -3.998, 0.0),   # 6  (像素 73,226)
    (0.630, -2.698,  180),   # 7  (像素 91,200)
    (1.130, -1.198,  90.0),   # 8  (像素 101,170)
    (0.980, -0.248,  0.0),    # 9  (像素 98,151) 最后一点朝东
]

class Navgation_pose(Node):
    def __init__(self):
        super().__init__('Navgation_pose')
        self.i=0
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def send_goal(self,i:int):
        self.get_logger().info(f'等待 navigate_to_pose 服务器...')
        self._client.wait_for_server()

        x,y,yaw=WAYPOINTS[i]

        # 构建目标位姿
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg()
        goal_pose.pose.position.x = x
        goal_pose.pose.position.y = y
        goal_pose.pose.position.z = 0.0

        # 偏航角转四元数
        yaw_rad = math.radians(yaw)
        q = tf_transformations.quaternion_from_euler(0, 0, yaw_rad)
        goal_pose.pose.orientation.x = q[0]
        goal_pose.pose.orientation.y = q[1]
        goal_pose.pose.orientation.z = q[2]
        goal_pose.pose.orientation.w = q[3]

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = goal_pose

        self.get_logger().info(
            f'发送目标：x={x}, y={y}, yaw={yaw}°'
        )

        # 发送目标，绑定反馈回调
        send_goal_future = self._client.send_goal_async(
            goal_msg,
            feedback_callback=self._feedback_callback
        )
        send_goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('目标被拒绝')
            return
        self.get_logger().info('目标已接受，等待结果...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _feedback_callback(self, feedback_msg):
        distance = feedback_msg.feedback.distance_remaining
        self.get_logger().info(
            f'距目标：{distance:.2f} m', throttle_duration_sec=2.0
        )

    def _result_callback(self, future):
        result = future.result()
        if result.status!=GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(f"当前路径点{self.i+1}导航失败")
        self.i+=1
        if self.i<len(WAYPOINTS):
            self.send_goal(self.i)
        else:
            rclpy.shutdown()

def main():
    rclpy.init()
    node = Navgation_pose()
    node.send_goal(0)
    rclpy.spin(node)

if __name__ == '__main__':
    main()


