cmake_minimum_required(VERSION 3.0.2)
project(daib_global_map)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES observation_voxel_map
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp sensor_msgs std_msgs
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_library(observation_voxel_map src/observation_voxel_map.cpp)
target_link_libraries(observation_voxel_map ${catkin_LIBRARIES})

add_executable(observation_map_node src/observation_map_node.cpp)
target_link_libraries(observation_map_node observation_voxel_map
  ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  add_rostest(test/observation_map_node.test)
  catkin_add_gtest(observation_voxel_map_test
    test/observation_voxel_map_test.cpp)
  if(TARGET observation_voxel_map_test)
    target_link_libraries(observation_voxel_map_test observation_voxel_map)
  endif()
endif()

install(TARGETS observation_voxel_map observation_map_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
