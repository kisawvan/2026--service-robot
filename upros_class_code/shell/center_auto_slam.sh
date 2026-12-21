source ~/upros_class_code/devel/setup.bash
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch upros_bringup bringup_w2u.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch upros_navigation navigation.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch upros_navigation view_nav.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; rosrun upros_navigation ros_pub_goal_cleancenter_node; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch robot_vision apriltag_detector.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; roslaunch W2A voice_controller.launch; exec bash"' \
--tab -e 'bash -c "sleep 10; rosrun robot_vision apriltag_detector.py _image_topic:=/camera/color/image_raw _publish_marked_image:=true"' \

