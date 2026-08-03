cmake_minimum_required(VERSION 3.0.2)
project(daib_ego_bridge)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
)
find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES planning_cloud_px4_bridge_core
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp sensor_msgs std_msgs
)

include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})

add_executable(daib_ego_bridge_node src/daib_ego_bridge_node.cpp)
target_link_libraries(daib_ego_bridge_node ${catkin_LIBRARIES})

add_library(planning_cloud_px4_bridge_core
  src/planning_cloud_px4_bridge_core.cpp)
target_link_libraries(planning_cloud_px4_bridge_core ${catkin_LIBRARIES})

add_executable(planning_cloud_px4_bridge
  src/planning_cloud_px4_bridge_node.cpp)
target_link_libraries(planning_cloud_px4_bridge
  planning_cloud_px4_bridge_core ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  add_rostest(test/runtime_contract.test)
  add_rostest(test/planning_cloud_px4_bridge.test)
  catkin_add_gtest(planning_cloud_px4_bridge_core_test
    test/planning_cloud_px4_bridge_core_test.cpp)
  if(TARGET planning_cloud_px4_bridge_core_test)
    target_link_libraries(planning_cloud_px4_bridge_core_test
      planning_cloud_px4_bridge_core ${catkin_LIBRARIES})
  endif()
endif()

install(TARGETS daib_ego_bridge_node planning_cloud_px4_bridge
                planning_cloud_px4_bridge_core
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
