cmake_minimum_required(VERSION 3.0.2)
project(rh16_ctrl)

# Use C++14 for pinocchio/boost compatibility
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wno-unused-variable -Wno-cpp)
# Boost MPL: pinocchio uses boost::variant with >20 types
add_definitions(-DBOOST_MPL_CFG_NO_PREPROCESSED_HEADERS -DBOOST_MPL_LIMIT_LIST_SIZE=30)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  rh16_msg
  rh16_cmd
)

find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)

catkin_package()

include_directories(
  include
  lib
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

# Vendor libs
find_library(RUIYAN_SRC_LIB
  NAMES Ryhand64
  PATHS ${CMAKE_CURRENT_SOURCE_DIR}/lib
  NO_DEFAULT_PATH
)
if (NOT RUIYAN_SRC_LIB)
  message(FATAL_ERROR "Ryhand64 library not found in rh16_ctrl/lib!")
endif()

add_executable(rh_ctrl
  src/ryhandlib_port.c
  src/can_socket.c
  src/rh16_ctrl.cpp
)
add_dependencies(rh_ctrl ${catkin_EXPORTED_TARGETS})

target_link_libraries(rh_ctrl
  ${RUIYAN_SRC_LIB}
  ${catkin_LIBRARIES}
  pinocchio::pinocchio
)

add_executable(rh_test src/rh16_test.cpp)
add_dependencies(rh_test ${catkin_EXPORTED_TARGETS})

target_link_libraries(rh_test ${catkin_LIBRARIES})

add_executable(rh16_kinematics src/rh16_kinematics.cpp)
add_dependencies(rh16_kinematics ${catkin_EXPORTED_TARGETS})

target_link_libraries(rh16_kinematics
  ${catkin_LIBRARIES}
  pinocchio::pinocchio
)

install(TARGETS rh_ctrl rh_test rh16_kinematics
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY urdf/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/urdf
)

install(DIRECTORY lib/
  DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  FILES_MATCHING PATTERN "*.so"
)