cmake_minimum_required(VERSION 3.0.2)
project(vehicle_can_bridge)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  can_msgs
  nav_msgs
  tf
  message_generation
)
# 增加serial库查找
find_package(serial REQUIRED)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)

## Generate messages in the 'msg' folder
add_message_files(
  FILES
  WheelSpeeds.msg
)

## Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  std_msgs
)

###################################
## catkin specific configuration ##
###################################
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS roscpp rospy std_msgs geometry_msgs can_msgs message_runtime
  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${serial_INCLUDE_DIRS} # 增加serial头文件
)

## Declare a C++ executable
add_executable(${PROJECT_NAME}_node 
  src/can_bridge_node.cpp
)

## Add cmd_vel to CAN converter node
add_executable(cmd_vel_to_can_node 
  src/cmd_vel_to_can_node.cpp
)

## Add CAN bridge node
add_executable(can_bridge_node 
  src/can_bridge_node.cpp
)

## Add speed query node
add_executable(speed_query_node 
  src/speed_query_node.cpp
)

## Rename C++ executable without prefix
set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME vehicle_can_bridge PREFIX "")
set_target_properties(cmd_vel_to_can_node PROPERTIES OUTPUT_NAME cmd_vel_to_can PREFIX "")
set_target_properties(can_bridge_node PROPERTIES OUTPUT_NAME can_bridge PREFIX "")
set_target_properties(speed_query_node PROPERTIES OUTPUT_NAME speed_query PREFIX "")


## Add cmake target dependencies of the executable
add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(cmd_vel_to_can_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(can_bridge_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(speed_query_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


## Specify libraries to link a library or executable target against
target_link_libraries(${PROJECT_NAME}_node
  ${catkin_LIBRARIES}
  ${serial_LIBRARIES} # 链接serial库
)
target_link_libraries(cmd_vel_to_can_node
  ${catkin_LIBRARIES}
  ${serial_LIBRARIES}
)
target_link_libraries(can_bridge_node
  ${catkin_LIBRARIES}
  ${serial_LIBRARIES}
)
target_link_libraries(speed_query_node
  ${catkin_LIBRARIES}
  ${serial_LIBRARIES}
)


#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
catkin_install_python(PROGRAMS
  scripts/can_monitor.py
  scripts/test_ros_control.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark executables for installation
install(TARGETS ${PROJECT_NAME}_node cmd_vel_to_can_node can_bridge_node speed_query_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark libraries for installation
# install(TARGETS ${PROJECT_NAME}
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
# )

## Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

## Mark other files for installation (e.g. launch and bag files, etc.)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  PATTERN ".svn" EXCLUDE
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
  PATTERN ".svn" EXCLUDE
)

#############
## Testing ##
#############

## Add gtest based cpp tests
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  # add_rostest_gtest(${PROJECT_NAME}-test launch/test.launch test/test_vehicle_can_bridge.cpp)
  # target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test) 