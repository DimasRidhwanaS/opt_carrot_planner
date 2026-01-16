cmake_minimum_required(VERSION 3.0.2)
project(opt_carrot_planner)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  pluginlib
  nav_core
  costmap_2d
  geometry_msgs
  tf2_ros
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES opt_carrot_planner
  CATKIN_DEPENDS
    roscpp
    pluginlib
    nav_core
    costmap_2d
    geometry_msgs
    tf2_ros
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(opt_carrot_planner
  src/opt_carrot_planner.cpp
)

target_link_libraries(opt_carrot_planner
  ${catkin_LIBRARIES}
)

install(TARGETS opt_carrot_planner
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(FILES plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY include/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
