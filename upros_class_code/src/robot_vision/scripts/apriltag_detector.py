#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
import apriltag
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from std_msgs.msg import Int32          # <<<<<< 修改点1：导入标准 Int32 消息

class AprilTagDetector:
    def __init__(self):
        rospy.init_node('apriltag_detector', anonymous=False)
        
        # 参数
        self.image_topic = rospy.get_param('~image_topic', '/camera/image_raw')
        self.publish_marked = rospy.get_param('~publish_marked_image', True)
        self.families = rospy.get_param('~families', 'tag36h11')
        
        self.bridge = CvBridge()
        
        # 创建 AprilTag 检测器
        options = apriltag.DetectorOptions(families=self.families)
        self.detector = apriltag.Detector(options)
        
        # 发布器（修改点2：改为发布 /apriltag_id 话题，类型 Int32）
        self.id_pub = rospy.Publisher('/apriltag_id', Int32, queue_size=10)
        # 保留标记图像发布（可选）
        if self.publish_marked:
            self.image_pub = rospy.Publisher('/robot_vision/marked_image', Image, queue_size=10)
        
        # 订阅图像
        self.image_sub = rospy.Subscriber(self.image_topic, Image, self.image_callback)
        
        rospy.loginfo("AprilTag 检测器已启动，发布话题 /apriltag_id，订阅图像话题: %s", self.image_topic)
    
    def image_callback(self, ros_image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
        except CvBridgeError as e:
            rospy.logerr("图像转换失败: %s", e)
            return
        
        # 检测并绘制
        marked_img, detections = self.process_image(cv_image)
        
        # 修改点3：如果有检测到标签，发布第一个标签的 ID（可策略调整）
        if detections:
            first_id = detections[0]['id']
            self.id_pub.publish(first_id)
            rospy.loginfo("发布 AprilTag id = %d", first_id)
        
        # 发布标记图像（可选）
        if self.publish_marked and marked_img is not None:
            try:
                img_msg = self.bridge.cv2_to_imgmsg(marked_img, "bgr8")
                img_msg.header = ros_image.header
                self.image_pub.publish(img_msg)
            except CvBridgeError as e:
                rospy.logerr("发布标记图像失败: %s", e)
    
    def process_image(self, cv_image):
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        tags = self.detector.detect(gray)
        
        detections = []
        h, w = gray.shape
        
        for tag in tags:
            corners = tag.corners.astype(int)
            center = tag.center.astype(int)
            
            # 绘制绿色边框
            cv2.polylines(cv_image, [corners], True, (0, 255, 0), 2)
            # 绘制红色中心点
            cv2.circle(cv_image, tuple(center), 4, (0, 0, 255), -1)
            # 显示 ID
            cv2.putText(cv_image, f"ID:{tag.tag_id}", (corners[0][0], corners[0][1]-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            
            # 计算标签的近似边长（使用两条边的平均长度）
            side1 = np.linalg.norm(corners[0] - corners[1])
            side2 = np.linalg.norm(corners[1] - corners[2])
            size = (side1 + side2) / 2.0
            
            detections.append({
                'id': tag.tag_id,
                'center_x': center[0] / w,
                'center_y': center[1] / h,
                'size': size
            })
        
        return cv_image, detections

if __name__ == '__main__':
    try:
        AprilTagDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
