cmake_minimum_required(VERSION 3.0.2)
project(rh16_msg_py)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  message_generation
)

add_message_files(
  FILES
  Rh16Msg.msg
)

add_service_files(
  FILES
  Rh16Fk.srv
  Rh16Ik.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS std_msgs message_runtime
)