cmake_minimum_required(VERSION 3.0.2)
project(rh16_ctrl_py)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  rh16_msg_py
  rh16_cmd_py
)

catkin_package()

catkin_python_setup()

# 安装所有需要执行的脚本，便于通过 rosrun/roslaunch 调用
catkin_install_python(
  PROGRAMS
    scripts/rh16_can_node.py
    scripts/rh16_ctrl_node.py
    scripts/test_hand_node.py
    scripts/dual_hand_test_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)