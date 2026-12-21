source ~/upros_class_code/devel/setup.bash
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch upros_bringup bringup_w2a.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch upros_navigation navigation.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; roslaunch upros_navigation view_nav.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; rosrun upros_navigation auto_slam.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; rosrun upros_cv upros_apriltag_detect.py; exec bash"' \
#--tab -e 'bash -c "sleep 3; roslaunch upros_core_move core_move.launch; exec bash"' \
