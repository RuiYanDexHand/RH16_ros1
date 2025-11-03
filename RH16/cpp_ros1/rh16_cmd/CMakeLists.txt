cmake_minimum_required(VERSION 3.0.2)
project(rh16_cmd)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  std_msgs
)

add_message_files(FILES Rh16Cmd.msg)
add_service_files(FILES Rh16fk.srv Rh16ik.srv)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime std_msgs
)