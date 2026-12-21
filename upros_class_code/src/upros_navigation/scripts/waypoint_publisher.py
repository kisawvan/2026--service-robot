#!/usr/bin/env python3
"""航点发布器，适用于 Ubuntu20.04 + ROS Noetic。

本脚本读取与 `auto_slam.py` 相同格式的 XML 文件（字段: Pos_x/Pos_y/Pos_z
和 Ori_x/Ori_y/Ori_z/Ori_w），并将目标发送到 `move_base` 动作服务器。

主要功能：
- 解析 XML 航点
- 发送目标到 `move_base`，支持可配置的超时和每点等待时间
- 在指定航点触发并执行“弓字形”特殊路径（多种变体）

默认值已为 Noetic 调整：每点等待 1s，单目标超时 20s。
"""
import sys
import rospy
import actionlib
import threading
from std_msgs.msg import String
from geometry_msgs.msg import Twist
try:
    from robot_vision.msg import AprilTagDetection
except Exception:
    # 如果没有该自定义消息，仍允许脚本运行，但 AprilTag 功能会依赖于实际消息结构
    AprilTagDetection = None
import math
from xml.dom.minidom import parse
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import tf.transformations as tf_trans


def parse_xml(xml_file):
    """解析 XML 文件并返回航点列表。

    每个返回的航点格式同 `auto_slam.py`：
    [Pos_x, Pos_y, Pos_z, Ori_x, Ori_y, Ori_z, Ori_w]

    若解析失败返回空列表。
    """
    try:
        doc = parse(xml_file)
        root = doc.documentElement
        points = root.getElementsByTagName('Waypoint')
        parsed = []
        for p in points:
            try:
                # 从每个 Waypoint 节点读取位置和朝向字段
                parsed.append([
                    float(p.getElementsByTagName('Pos_x')[0].childNodes[0].data),
                    float(p.getElementsByTagName('Pos_y')[0].childNodes[0].data),
                    float(p.getElementsByTagName('Pos_z')[0].childNodes[0].data),
                    float(p.getElementsByTagName('Ori_x')[0].childNodes[0].data),
                    float(p.getElementsByTagName('Ori_y')[0].childNodes[0].data),
                    float(p.getElementsByTagName('Ori_z')[0].childNodes[0].data),
                    float(p.getElementsByTagName('Ori_w')[0].childNodes[0].data)
                ])
            except Exception as e:
                # 跳过格式错误的航点，继续解析其余航点
                rospy.logwarn('Skipping malformed waypoint: %s', str(e))
        return parsed
    except Exception as e:
        rospy.logerr('Failed to parse XML %s: %s', xml_file, str(e))
        return []


def generate_special_path(start_x, start_y, idex, forward_length=0.65):
    """生成 “弓字形” 子路径，返回与 parse_xml 一致的点列表。

    返回值：每个子点格式为 [Pos_x, Pos_y, Pos_z, Ori_x, Ori_y, Ori_z, Ori_w]
    """
    first_side_length = 0.15
    second_side_length = 0.12
    third_side_length = 0.12
    fourth_side_length = 0.15

    addition_side_length = 0.10
    front_quat = tf_trans.quaternion_from_euler(0, 0, 0)
    back_quat = tf_trans.quaternion_from_euler(0, 0, math.pi)
    right_quat = tf_trans.quaternion_from_euler(0, 0, -math.pi / 2)
    left_quat = tf_trans.quaternion_from_euler(0, 0, math.pi / 2)

    if idex == 1:
        return [
            [start_x + forward_length, start_y, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x + forward_length, start_y + first_side_length, 0.0, front_quat[0], front_quat[1], front_quat[2], front_quat[3]],
            [start_x, start_y + first_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x, start_y + first_side_length + second_side_length, 0.0, front_quat[0], front_quat[1], front_quat[2], front_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length + third_side_length, 0.0, front_quat[0], front_quat[1], front_quat[2], front_quat[3]],
            [start_x, start_y + first_side_length + second_side_length + third_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x, start_y + first_side_length + second_side_length + third_side_length + fourth_side_length, 0.0, front_quat[0], front_quat[1], front_quat[2], front_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length + third_side_length + fourth_side_length, 0.0, left_quat[0], left_quat[1], left_quat[2], left_quat[3]]
        ]
    elif idex == 2:
        return [
            [start_x + forward_length, start_y, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x + forward_length, start_y + first_side_length, 0.0, back_quat[0], back_quat[1], back_quat[2], back_quat[3]],
            [start_x, start_y + first_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x, start_y + first_side_length + second_side_length, 0.0, back_quat[0], back_quat[1], back_quat[2], back_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length + third_side_length, 0.0, back_quat[0], back_quat[1], back_quat[2], back_quat[3]],
            [start_x, start_y + first_side_length + second_side_length + third_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x, start_y + first_side_length + second_side_length + third_side_length + fourth_side_length, 0.0, back_quat[0], back_quat[1], back_quat[2], back_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length + third_side_length + fourth_side_length, 0.0, left_quat[0], left_quat[1], left_quat[2], left_quat[3]]
        ]
    elif idex == 3:
        return [
            [start_x + forward_length, start_y, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x + forward_length, start_y + first_side_length + addition_side_length, 0.0, back_quat[0], back_quat[1], back_quat[2], back_quat[3]],
            [start_x, start_y + first_side_length + addition_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x, start_y + first_side_length + second_side_length + addition_side_length, 0.0, back_quat[0], back_quat[1], back_quat[2], back_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length + addition_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length + third_side_length + addition_side_length, 0.0, back_quat[0], back_quat[1], back_quat[2], back_quat[3]],
            [start_x, start_y + first_side_length + second_side_length + third_side_length + addition_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x, start_y + first_side_length + second_side_length + third_side_length + fourth_side_length + addition_side_length, 0.0, back_quat[0], back_quat[1], back_quat[2], back_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length + third_side_length + fourth_side_length + addition_side_length, 0.0, left_quat[0], left_quat[1], left_quat[2], left_quat[3]]
        ]
    else:
        # idex == 4 or default
        return [
            [start_x + forward_length, start_y, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x + forward_length, start_y + first_side_length, 0.0, front_quat[0], front_quat[1], front_quat[2], front_quat[3]],
            [start_x, start_y + first_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x, start_y + first_side_length + second_side_length, 0.0, front_quat[0], front_quat[1], front_quat[2], front_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x + forward_length, start_y + first_side_length + second_side_length + third_side_length, 0.0, front_quat[0], front_quat[1], front_quat[2], front_quat[3]],
            [start_x, start_y + first_side_length + second_side_length + third_side_length, 0.0, right_quat[0], right_quat[1], right_quat[2], right_quat[3]],
            [start_x, start_y + first_side_length + second_side_length + third_side_length + fourth_side_length, 0.0, front_quat[0], front_quat[1], front_quat[2], front_quat[3]],
            [start_x + forward_length / 2.0, start_y + first_side_length + second_side_length + third_side_length + fourth_side_length, 0.0, left_quat[0], left_quat[1], left_quat[2], left_quat[3]]
        ]


def execute_special_path(client, start_x, start_y, idex, goal_timeout=20.0, wait_between=1.0):
    """执行生成的弓字形子路径：对每个子点发送 move_base 目标并等待结果。"""
    path_points = generate_special_path(start_x, start_y, idex)
    rospy.loginfo('Executing special path id=%d with %d subpoints', idex, len(path_points))
    for j, pt in enumerate(path_points):
        rospy.loginfo('  special %d/%d -> x=%.3f y=%.3f', j + 1, len(path_points), pt[0], pt[1])
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = pt[0]
        goal.target_pose.pose.position.y = pt[1]
        goal.target_pose.pose.position.z = pt[2]
        goal.target_pose.pose.orientation.x = pt[3]
        goal.target_pose.pose.orientation.y = pt[4]
        goal.target_pose.pose.orientation.z = pt[5]
        goal.target_pose.pose.orientation.w = pt[6]

        client.send_goal(goal)
        finished = client.wait_for_result(rospy.Duration(goal_timeout))
        if not finished:
            client.cancel_goal()
            rospy.logwarn('Special subpoint %d timed out', j + 1)
        else:
            state = client.get_state()
            if state == 3:
                rospy.loginfo('  special subpoint %d reached', j + 1)
            else:
                rospy.logwarn('  special subpoint %d finished with state %d', j + 1, state)

        rospy.sleep(wait_between)


def send_waypoints(xml_file, wait_between=0.4, goal_timeout=20.0, special_indices=None, special_id=4):
    # 从 XML 中加载航点
    points = parse_xml(xml_file)
    if not points:
        rospy.logerr('No valid waypoints found in %s', xml_file)
        return False

    client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
    rospy.loginfo('Waiting for move_base action server...')
    if not client.wait_for_server(rospy.Duration(60)):
        rospy.logerr('move_base action server not available')
        return False

    if special_indices is None:
        special_indices = []
    for i, pt in enumerate(points):
        # 构建并发送每个航点的 MoveBaseGoal
        rospy.loginfo('Sending waypoint %d/%d: x=%.3f y=%.3f', i + 1, len(points), pt[0], pt[1])
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'  # 默认使用全局 map 坐标系
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = pt[0]
        goal.target_pose.pose.position.y = pt[1]
        goal.target_pose.pose.position.z = pt[2]
        goal.target_pose.pose.orientation.x = pt[3]
        goal.target_pose.pose.orientation.y = pt[4]
        goal.target_pose.pose.orientation.z = pt[5]
        goal.target_pose.pose.orientation.w = pt[6]

        # 发送并等待（使用配置的超时时间）
        client.send_goal(goal)
        finished = client.wait_for_result(rospy.Duration(goal_timeout))
        if not finished:
            # 超时则取消并继续下一个航点
            client.cancel_goal()
            rospy.logwarn('Waypoint %d timed out after %.1fs', i + 1, goal_timeout)
        else:
            state = client.get_state()
            if state == 3:  # SUCCEEDED
                rospy.loginfo('Waypoint %d reached', i + 1)
            else:
                rospy.logwarn('Waypoint %d finished with state %d', i + 1, state)

        # 到达后短暂停留以稳定平台
        rospy.sleep(wait_between)

    # 所有航点处理完成后返回成功
    rospy.loginfo('All waypoints processed')
    return True


class NavigationController:
    """模仿 auto_slam.py 的导航控制逻辑，支持按键触发与 AprilTag 等待流程。"""
    def __init__(self, xml_file, wait_between=1.0, goal_timeout=20.0):
        self.xml_file = xml_file
        self.wait_between = wait_between
        self.goal_timeout = goal_timeout

        # action client
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo('等待 move_base 动作服务器...')
        self.client.wait_for_server(rospy.Duration(60))

        # AprilTag 相关
        self.waiting_for_tag = False
        self.tag_id = None
        self.last_tag_msg = None
        if AprilTagDetection is not None:
            rospy.Subscriber('/apriltag_detector/detections', AprilTagDetection, self.tag_callback)
        else:
            rospy.logwarn('AprilTagDetection 消息类型不可用，tag 等待功能可能失效')

        # 速度发布器，用于到达后小幅前进
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)

        # 可通过话题接收按键指令（与 auto_slam.py 保持一致）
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
        """接收按键信息（例如 'g'）。"""
        self.key = msg.data

    def navigate_to_point(self, point, index=0, total=1):
        """发送单个目标并等待结果（使用 controller 的超时设置）。

        point: [x,y,z,qx,qy,qz,qw]
        """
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
        """主流程：解析 XML，根据按键/Tag 执行与 auto_slam.py 类似的操作序列。"""
        if self.is_navigating:
            rospy.logwarn('导航已在进行中，忽略新请求')
            return
        self.is_navigating = True

        # 选择 XML 文件（这里只使用初始化时传入的 xml_file）
        xml_file = self.xml_file
        points = parse_xml(xml_file)
        if not points:
            rospy.logwarn('未解析到航点，结束导航')
            self.is_navigating = False
            return

        # 若按下 'g'，先前往初始化点
        if self.key == 'g':
            try:
                init_quat = tf_trans.quaternion_from_euler(0, 0, 0)
                init_point = [1.675, 1.889, 0, init_quat[0], init_quat[1], init_quat[2], init_quat[3]]
                rospy.loginfo("按下'g'，先前往初始化点 (1.675, 1.889)")
                self.navigate_to_point(init_point, 0, len(points))
                rospy.sleep(self.wait_between)
            except Exception as e:
                rospy.logwarn('前往初始化点失败: %s', str(e))

        # 前往区域2 并做前进动作（points[1]），然后执行弓字形清扫
        try:
            rospy.loginfo('前往区域2并执行前进动作')
            self.navigate_to_point(points[1], 1, len(points))
            rospy.sleep(self.wait_between)
        except Exception as e:
            rospy.logwarn('前往区域2失败: %s', str(e))

        rospy.loginfo('开始弓字形清扫（以区域2为起点）')
        execute_special_path(self.client, points[1][0], points[1][1], 4, goal_timeout=self.goal_timeout, wait_between=self.wait_between)
        rospy.sleep(self.wait_between)

        # 清扫完成后前往检测点并等待 AprilTag
        try:
            target_quat = tf_trans.quaternion_from_euler(0, 0, math.pi / 4)
            target_point = [2.086, 2.223, 0, target_quat[0], target_quat[1], target_quat[2], target_quat[3]]
            rospy.loginfo('清扫完成，前往检测点并设朝向 45°')
            self.navigate_to_point(target_point, 0, len(points))
            rospy.sleep(self.wait_between)
        except Exception as e:
            rospy.logwarn('前往检测点失败: %s', str(e))

        # 等待 AprilTag 检测
        rospy.loginfo('开启 AprilTag 识别并等待结果...')
        self.waiting_for_tag = True
        self.tag_id = None
        self.last_tag_msg = None
        while not rospy.is_shutdown() and self.waiting_for_tag:
            rospy.sleep(0.1)

        rospy.loginfo('AprilTag 识别完成，tag_id=%s', str(self.tag_id))

        # 识别到后向前移动一小段距离（模拟 auto_slam 的行为）
        rospy.loginfo('扫描成功，向前移动一小段距离...')
        self.client.cancel_all_goals()
        rospy.sleep(0.1)
        forward_twist = Twist()
        forward_twist.linear.x = 0.1
        start_t = rospy.Time.now()
        while (rospy.Time.now() - start_t).to_sec() < 2.5 and not rospy.is_shutdown():
            self.cmd_vel_pub.publish(forward_twist)
            rospy.sleep(0.1)
        self.cmd_vel_pub.publish(Twist())
        rospy.sleep(self.wait_between)

        # 根据识别结果决定执行顺序
        try:
            tag = self.tag_id if self.tag_id is not None else 1
            if len(points) < 3:
                rospy.logwarn('航点数量不足，无法执行点1/点3的弓字形')
            else:
                trans_quat = tf_trans.quaternion_from_euler(0, 0, 0)
                trans_point = [1.068, 1.083, 0.0, trans_quat[0], trans_quat[1], trans_quat[2], trans_quat[3]]

                if tag == 1:
                    rospy.loginfo('Tag==1: 先执行路径点1的弓字形，再执行路径点3的弓字形')
                    self.navigate_to_point(trans_point, 0, len(points))
                    rospy.sleep(self.wait_between)

                    self.navigate_to_point(points[0], 1, len(points))
                    rospy.sleep(self.wait_between)
                    execute_special_path(self.client, points[0][0], points[0][1], 1, goal_timeout=self.goal_timeout, wait_between=self.wait_between)
                    rospy.sleep(self.wait_between)

                    self.navigate_to_point(trans_point, 0, len(points))
                    rospy.sleep(self.wait_between)

                    self.navigate_to_point(points[2], 2, len(points))
                    rospy.sleep(self.wait_between)
                    execute_special_path(self.client, points[2][0], points[2][1], 2, goal_timeout=self.goal_timeout, wait_between=self.wait_between)
                    rospy.sleep(self.wait_between)

                elif tag == 3:
                    rospy.loginfo('Tag==3: 先执行路径点3的弓字形，再执行路径点1的弓字形')
                    self.navigate_to_point(trans_point, 0, len(points))
                    rospy.sleep(self.wait_between)

                    self.navigate_to_point(points[2], 1, len(points))
                    rospy.sleep(self.wait_between)
                    execute_special_path(self.client, points[2][0], points[2][1], 1, goal_timeout=self.goal_timeout, wait_between=self.wait_between)
                    rospy.sleep(self.wait_between)

                    self.navigate_to_point(trans_point, 0, len(points))
                    rospy.sleep(self.wait_between)

                    self.navigate_to_point(points[0], 2, len(points))
                    rospy.sleep(self.wait_between)
                    execute_special_path(self.client, points[0][0], points[0][1], 1, goal_timeout=self.goal_timeout, wait_between=self.wait_between)
                    rospy.sleep(self.wait_between)

                else:
                    rospy.loginfo('未识别到指定 Tag，使用默认导航逻辑')
                    # fallback: do nothing special

        except Exception as e:
            rospy.logwarn('根据 Tag 执行后续路径时出错: %s', str(e))

        # 任务结束后尝试返回点4或原点
        try:
            if len(points) > 3:
                rospy.loginfo('任务完成，返回路径点4 并在该点停止运行')
                return_point = points[3]
                success = self.navigate_to_point(return_point, 0, 1)
                if success:
                    self.cmd_vel_pub.publish(Twist())
                    self.is_navigating = False
                    rospy.loginfo('已到达路径点4并停止运行')
                    return
                else:
                    rospy.logwarn('到达路径点4失败，尝试停止并结束流程')
                    self.cmd_vel_pub.publish(Twist())
                    self.is_navigating = False
                    return
            else:
                origin_quat = tf_trans.quaternion_from_euler(0, 0, 0)
                origin_point = [0.0, 0.0, 0.0, origin_quat[0], origin_quat[1], origin_quat[2], origin_quat[3]]
                rospy.loginfo('任务完成，路径点4不存在，返回起点 (0,0)')
                success = self.navigate_to_point(origin_point, 0, 1)
                if success:
                    self.cmd_vel_pub.publish(Twist())
                self.is_navigating = False
                rospy.loginfo('导航流程结束')
                return
        except Exception as e:
            rospy.logwarn('返回终点失败: %s', str(e))
            self.is_navigating = False
            return


def main():
    rospy.init_node('waypoint_publisher', anonymous=True)

    # XML path can come from rosparam '~file' or argv
    xml_file = rospy.get_param('~file', '')
    if not xml_file and len(sys.argv) > 1:
        xml_file = sys.argv[1]

    if not xml_file:
        rospy.logerr('Usage: rosrun <pkg> waypoint_publisher.py /full/path/to/waypoints.xml')
        return 1

    wait_between = float(rospy.get_param('~wait_between_seconds', 1.0))
    goal_timeout = float(rospy.get_param('~goal_timeout', 20.0))

    # special_indices: comma-separated 1-based indices, e.g. "2" or "2,3"
    raw_special = rospy.get_param('~special_indices', '')
    special_indices = []
    if raw_special:
        try:
            special_indices = [int(x) for x in str(raw_special).split(',') if x.strip()]
        except Exception:
            rospy.logwarn('Invalid ~special_indices param, ignoring')

    special_id = int(rospy.get_param('~special_id', 4))

    rospy.loginfo('Using file=%s wait_between=%.2f goal_timeout=%.1f', xml_file, wait_between, goal_timeout)

    # 如果通过 ros topic 触发导航，使用 NavigationController 来模拟 auto_slam.py 的流程
    controller = NavigationController(xml_file, wait_between=wait_between, goal_timeout=goal_timeout)

    def trigger_cb(msg):
        rospy.loginfo('收到导航触发信号: %s', str(msg.data))
        if not controller.is_navigating:
            # 在独立线程中运行，避免阻塞回调线程
            threading.Thread(target=controller.start_navigation).start()
        else:
            rospy.loginfo('导航正在进行中，忽略新请求')

    rospy.Subscriber('auto_slam', String, trigger_cb)
    rospy.loginfo('导航节点已启动，等待触发信号...')
    rospy.spin()


if __name__ == '__main__':
    sys.exit(main() or 0)

