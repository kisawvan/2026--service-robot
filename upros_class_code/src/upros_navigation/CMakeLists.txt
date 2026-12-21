cmake_minimum_required(VERSION 3.0.2)
project(upros_navigation)


find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  actionlib
  actionlib_msgs
  move_base_msgs
  tf
)

catkin_package(
  CATKIN_DEPENDS roscpp actionlib actionlib_msgs move_base_msgs tf
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(N1 src/N1.cpp)
target_link_libraries(N1 ${catkin_LIBRARIES})
add_executable(ros_pub_goal_node3 src/ros_pub_goal3.cpp)
target_link_libraries(ros_pub_goal_node3 ${catkin_LIBRARIES})
add_executable(center_ros_pub_goal_node src/center_ros_pub_goal_node.cpp)
target_link_libraries(center_ros_pub_goal_node ${catkin_LIBRARIES})
add_executable(edge_ros_pub_goal_node src/ros_pub_goal_edge.cpp)
target_link_libraries(edge_ros_pub_goal_node ${catkin_LIBRARIES})
add_executable(ros_pub_goal_cleancenter_node src/ros_pub_goal_cleancenter.cpp)
target_link_libraries(ros_pub_goal_cleancenter_node ${catkin_LIBRARIES})
add_executable(ros_pub_goal_n_node src/ros_pub_goal_n.cpp)
target_link_libraries(ros_pub_goal_n_node ${catkin_LIBRARIES})
add_executable(ros_pub_goal_+_node src/ros_pub_goal_+.cpp)
target_link_libraries(ros_pub_goal_+_node ${catkin_LIBRARIES})
add_executable(ros_pub_goal_s_node src/ros_pub_goal_s.cpp)
target_link_libraries(ros_pub_goal_s_node ${catkin_LIBRARIES})
add_executable(rospub_node src/rospub.cpp)
target_link_libraries(rospub_node ${catkin_LIBRARIES})
add_executable(01 src/01.cpp)
target_link_libraries(01 ${catkin_LIBRARIES})
add_executable(00 src/00.cpp)
target_link_libraries(00 ${catkin_LIBRARIES})




add_executable(02 src/02.cpp)
target_link_libraries(02 ${catkin_LIBRARIES})
