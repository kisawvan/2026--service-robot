#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
import apriltag
import json
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from std_msgs.msg import String

class SimpleAprilTagDetector:
    def __init__(self):
        rospy.init_node('simple_apriltag_detector', anonymous=False)

        # 参数
        self.image_topic = rospy.get_param('~image_topic', '/camera/image_raw')
        self.publish_marked_image = rospy.get_param('~publish_marked_image', True)
        self.families = rospy.get_param('~families', 'tag36h11')  # 可修改 tag16h5, tag25h9 等

        self.bridge = CvBridge()

        # 初始化 AprilTag 检测器
        self.detector = apriltag.Detector(families=self.families)
        rospy.loginfo(f"AprilTag 检测器已初始化，家族: {self.families}")

        # 发布检测结果（JSON 字符串）
        self.result_pub = rospy.Publisher('/apriltag/detections_json', String, queue_size=10)

        # 可选：发布带标记的图像
        if self.publish_marked_image:
            self.marked_image_pub = rospy.Publisher('/apriltag/marked_image', Image, queue_size=10)

        # 订阅原始图像
        self.image_sub = rospy.Subscriber(self.image_topic, Image, self.image_callback)

        rospy.loginfo(f"节点已启动，等待图像话题: {self.image_topic}")

    def image_callback(self, ros_image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
        except CvBridgeError as e:
            rospy.logerr(f"图像转换失败: {e}")
            return

        # 检测并绘制
        marked_image, detections = self.process_image(cv_image)

        # 发布检测结果（JSON 格式）
        if detections:
            # 将检测结果列表转为 JSON 字符串
            json_msg = json.dumps(detections, indent=None)
            self.result_pub.publish(String(data=json_msg))
            rospy.loginfo(f"检测到 {len(detections)} 个 AprilTag: {json_msg}")

        # 发布带标记的图像
        if self.publish_marked_image and marked_image is not None:
            try:
                result_msg = self.bridge.cv2_to_imgmsg(marked_image, "bgr8")
                result_msg.header = ros_image.header
                self.marked_image_pub.publish(result_msg)
            except CvBridgeError as e:
                rospy.logerr(f"发布标记图像失败: {e}")

    def process_image(self, cv_image):
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        tags = self.detector.detect(gray)

        detections = []
        h, w = gray.shape

        for tag in tags:
            # 提取角点和中心（像素坐标）
            corners = tag.corners.astype(int)
            center = tag.center.astype(int)

            # 绘制绿色边框
            cv2.polylines(cv_image, [corners], True, (0, 255, 0), 2)
            # 绘制红色中心点
            cv2.circle(cv_image, tuple(center), 4, (0, 0, 255), -1)
            # 标注 ID
            cv2.putText(cv_image, f"ID:{tag.tag_id}", (corners[0][0], corners[0][1]-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            # 保存检测信息（归一化坐标）
            detections.append({
                "id": tag.tag_id,
                "center_x": center[0] / w,   # 范围 0~1
                "center_y": center[1] / h
            })

        return cv_image, detections

if __name__ == '__main__':
    try:
        SimpleAprilTagDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
