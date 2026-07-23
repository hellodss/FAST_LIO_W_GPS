cmake_minimum_required(VERSION 3.0.2)
project(sim_env)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  tf2
  tf2_ros
  xacro
)

catkin_package(
  CATKIN_DEPENDS gazebo_msgs geometry_msgs nav_msgs roscpp sensor_msgs tf2 tf2_ros xacro
)

include_directories(${catkin_INCLUDE_DIRS})

add_executable(sim_gps_node src/sim_gps_node.cpp)
target_link_libraries(sim_gps_node ${catkin_LIBRARIES})

add_executable(velodyne_adapter_node src/velodyne_adapter_node.cpp)
target_link_libraries(velodyne_adapter_node ${catkin_LIBRARIES})

add_executable(cmd_vel_watchdog_node src/cmd_vel_watchdog_node.cpp)
target_link_libraries(cmd_vel_watchdog_node ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  add_rostest(test/gps_fusion_regression.test)
endif()

install(TARGETS sim_gps_node velodyne_adapter_node cmd_vel_watchdog_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config launch urdf worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
