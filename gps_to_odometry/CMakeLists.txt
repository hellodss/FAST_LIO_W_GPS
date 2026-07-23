cmake_minimum_required(VERSION 3.0.2)
project(gps_to_odometry)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  nodelet
  pluginlib
  roscpp
  sensor_msgs
  tf2_ros
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES gps_to_odometry gps_to_odometry_nodelet
  CATKIN_DEPENDS geometry_msgs nav_msgs nodelet pluginlib roscpp sensor_msgs tf2_ros
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_library(gps_to_odometry
  src/navigation_math.cpp
  src/navsat_transform.cpp
)
target_link_libraries(gps_to_odometry ${catkin_LIBRARIES})

add_executable(gps_to_odometry_node src/navsat_transform_node.cpp)
target_link_libraries(gps_to_odometry_node gps_to_odometry ${catkin_LIBRARIES})

add_library(gps_to_odometry_nodelet src/navsat_transform_nodelet.cpp)
target_link_libraries(gps_to_odometry_nodelet gps_to_odometry ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(test_navigation_math test/test_navigation_math.cpp)
  if(TARGET test_navigation_math)
    target_link_libraries(test_navigation_math gps_to_odometry ${catkin_LIBRARIES})
  endif()
  add_rostest(test/navsat_transform.test)
endif()

install(TARGETS gps_to_odometry gps_to_odometry_node gps_to_odometry_nodelet
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES nodelet_plugins.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
