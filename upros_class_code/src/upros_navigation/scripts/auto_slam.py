#!/usr/bin/env python3
"""航点发布器 - 硬编码四个航点，不读取XML文件"""

import sys
import rospy
import actionlib
import threading
from std_msgs.msg import String
from geometry_msgs.msg import Twist
try:
    from robot_vision.msg import AprilTagDetection
except Exception:
    AprilTagDetection = None
import math
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import tf.transformations as tf_trans


# 直接在代码中定义四个航点
WAYPOINTS = [
    [1.73, -0.05, 0.0, 0.0, 0.0, 0.0107883, 0.999942],    # Region 1
    [1.78, 1.82, 0.0, 0.0, 0.0, -0.0144888, 0.999895],   # Region 2
    [0.18, 1.74, 0.0, 0.0, 0.0, 0.99999, 0.024299],      # Region 3
    [0.11, -0.05, 0.0, 2.80298e-08, -2.93442e-08, -0.99992, 0.0126668]  # Region 4
]

REGION_NAMES = ["Region 1", "Region 2", "Region 3", "Region 4"]


class NavigationController:
    """导航控制逻辑，支持按键触发与 AprilTag 等待流程。"""
    def __init__(self, wait_between=1.0, goal_timeout=20.0):
        self.wait_between = wait_between
        self.goal_timeout = goal_timeout

        # action client
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo('等待 move_base 动作服务器...')
        self.client.wait_for_server(rospy.Duration(60))
        rospy.loginfo('已连接到 move_base')

        # AprilTag 相关
        self.waiting_for_tag = False
        self.tag_id = None
        self.last_tag_msg = None
        if AprilTagDetection is not None:
            rospy.Subscriber('/apriltag_detector/detections', AprilTagDetection, self.tag_callback)
        else:
            rospy.logwarn('AprilTagDetection 消息类型不可用，tag 等待功能可能失效')

        # 速度发布器
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)

        # 按键订阅
        rospy.Subscriber('key_input', String, self.key_callback)
        self.key = None

        # 控制状态
        self.is_navigating = False

    def tag_callback(self, msg):
        """保存最近的 AprilTag 消息并在等待状态中解除阻塞。"""
        try:
            self.last_tag_msg = msg
            self.tag_id = getattr(msg, 'tag_id', None)
        except Exception:
            self.last_tag_msg = None
            self.tag_id = None

        if self.waiting_for_tag:
            rospy.loginfo('检测到 AprilTag ID: %s', str(self.tag_id))
            self.waiting_for_tag = False

    def key_callback(self, msg):
        """接收按键信息"""
        self.key = msg.data

    def navigate_to_point(self, point, index=0, total=1):
        """发送单个目标并等待结果"""
        rospy.loginfo('导航至航点 %d/%d: x=%.3f y=%.3f', index + 1, total, point[0], point[1])
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = point[0]
        goal.target_pose.pose.position.y = point[1]
        goal.target_pose.pose.position.z = point[2]
        goal.target_pose.pose.orientation.x = point[3]
        goal.target_pose.pose.orientation.y = point[4]
        goal.target_pose.pose.orientation.z = point[5]
        goal.target_pose.pose.orientation.w = point[6]

        self.client.send_goal(goal)
        success = self.client.wait_for_result(rospy.Duration(self.goal_timeout))
        if not success:
            self.client.cancel_goal()
            rospy.logwarn('到达目标点超时: x=%.3f y=%.3f', point[0], point[1])
            return False
        state = self.client.get_state()
        if state == 3:
            rospy.loginfo('成功到达目标点')
            return True
        else:
            rospy.logwarn('导航失败，状态码: %d', state)
            return False

    def start_navigation(self):
        """主流程：依次导航 2 -> 1 -> 3 -> 4"""
        if self.is_navigating:
            rospy.logwarn('导航已在进行中，忽略新请求')
            return
        self.is_navigating = True

        rospy.loginfo('========================================')
        rospy.loginfo('开始导航流程')
        rospy.loginfo('顺序: Region 2 -> Region 1 -> Region 3 -> Region 4')
        rospy.loginfo('========================================')

        # 导航顺序: 2 -> 1 -> 3 -> 4 (索引: 1, 0, 2, 3)
        nav_order = [1, 0, 2, 3]

        for i, idx in enumerate(nav_order):
            pt = WAYPOINTS[idx]
            name = REGION_NAMES[idx]
            
            rospy.loginfo('----------------------------------------')
            rospy.loginfo('前往 %s (%d/4)', name, i + 1)
            rospy.loginfo('目标: x=%.3f, y=%.3f', pt[0], pt[1])
            
            success = self.navigate_to_point(pt, i, 4)
            
            if success:
                rospy.loginfo('✓ 成功到达 %s', name)
            else:
                rospy.logwarn('✗ 到达 %s 失败，继续下一个', name)
            
            if i < len(nav_order) - 1:
                rospy.loginfo('等待 %.1f 秒...', self.wait_between)
                rospy.sleep(self.wait_between)

        rospy.loginfo('========================================')
        rospy.loginfo('所有航点导航完成!')
        rospy.loginfo('========================================')
        
        self.is_navigating = False


def main():
    rospy.init_node('waypoint_publisher', anonymous=True)

    wait_between = float(rospy.get_param('~wait_between_seconds', 1.0))
    goal_timeout = float(rospy.get_param('~goal_timeout', 20.0))

    rospy.loginfo('========================================')
    rospy.loginfo('航点发布器启动 (硬编码版本)')
    rospy.loginfo('等待时间: %.1fs', wait_between)
    rospy.loginfo('超时时间: %.1fs', goal_timeout)
    rospy.loginfo('导航顺序: Region 2 -> Region 1 -> Region 3 -> Region 4')
    rospy.loginfo('========================================')

    controller = NavigationController(wait_between=wait_between, goal_timeout=goal_timeout)

    def trigger_cb(msg):
        rospy.loginfo('收到导航触发信号: %s', str(msg.data))
        if not controller.is_navigating:
            threading.Thread(target=controller.start_navigation).start()
        else:
            rospy.loginfo('导航正在进行中，忽略新请求')

    rospy.Subscriber('auto_slam', String, trigger_cb)
    rospy.loginfo('导航节点已启动，等待触发信号...')
    rospy.loginfo('发送消息到 /auto_slam 话题来触发导航')
    rospy.spin()


if __name__ == '__main__':
    sys.exit(main() or 0)
