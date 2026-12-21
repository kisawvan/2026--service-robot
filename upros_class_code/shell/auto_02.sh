#!/bin/bash
# ============================================================
# auto_02.sh —— 一键启动最小导航（02：出发点 → 区域2 → 区域3 → 回出发点）
# ============================================================
# 用法：在实体机终端执行  ./auto_02.sh
# 启动后在"语音/键盘"那个终端按 g，机器人开始跑路线。
# 相比 auto_00.sh：去掉了 apriltag 识别相关 tab（02 不需要二维码）。
# ============================================================

source ~/upros_class_code/devel/setup.bash

gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch upros_bringup bringup_w2u.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch upros_navigation navigation.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch upros_navigation view_nav.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; rosrun upros_navigation 02; exec bash"' \
--tab -e 'bash -c "sleep 5; roslaunch W2A voice_controller.launch; exec bash"'
