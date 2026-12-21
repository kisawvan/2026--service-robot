#!/usr/bin/env python3
# -*- coding: UTF-8 -*-

import os
import sys
import threading
import tty
import termios
import select
import rospy
from std_msgs.msg import String

class VoiceController:
    def __init__(self, node_name):
        self.node_name = node_name
        rospy.init_node(node_name, anonymous=False)
        rospy.on_shutdown(self.shutdown)
        
        # 发布器
        self.ask_pub = rospy.Publisher('cmd_msg', String, queue_size=5)
        self.key_pub = rospy.Publisher('key_input', String, queue_size=10)
        self.auto_slam_pub = rospy.Publisher('auto_slam', String, queue_size=10)
        
        # 订阅器
        rospy.Subscriber("get_pos", String, self.callback, queue_size=10)

    def shutdown(self):
        rospy.loginfo("节点关闭")
        # 如果有其他资源，在这里释放

    def callback(self, msg):
        """播放音频的回调函数"""
        audio_path = "/home/bcsh/robot_ws/src/match_mini/voice/zhuabu.mp3"
        if os.path.exists(audio_path):
            os.system(f"mpg123 {audio_path} 2>/dev/null")
        else:
            rospy.logwarn(f"音频文件不存在: {audio_path}")

    def listen_keyboard(self):
        """键盘监听线程"""
        rospy.loginfo("按下 g、h 或 j 启动自动导航，按 q 退出...")
        
        # 检查是否为终端（如果通过 roslaunch 且无界面，则禁用）
        if not sys.stdin.isatty():
            rospy.logwarn("未检测到终端输入，键盘监听功能已禁用")
            return
        
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            while not rospy.is_shutdown():
                if select.select([sys.stdin], [], [], 0.1)[0]:
                    key = sys.stdin.read(1)
                    self.key_pub.publish(String(key))   # 使用类的成员发布器
                    
                    if key == 'q':
                        rospy.signal_shutdown("用户按 q 退出")
                        break
                    elif key in ['g', 'h', 'j']:
                        start_msg = String()
                        start_msg.data = "start"
                        self.auto_slam_pub.publish(start_msg)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    def run(self):
        """启动节点并开始键盘监听"""
        keyboard_thread = threading.Thread(target=self.listen_keyboard)
        keyboard_thread.daemon = True
        keyboard_thread.start()
        rospy.spin()   # 保持节点运行

if __name__ == '__main__':
    try:
        controller = VoiceController("voice_controller")
        controller.run()
    except rospy.ROSInterruptException:
        pass
