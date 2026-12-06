cmake_minimum_required(VERSION 3.10)
project(scout_lio_field)

find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs topic_tools livox_ros_driver)
catkin_package()

add_executable(mid360_bridge src/mid360_bridge.cpp)
target_compile_features(mid360_bridge PRIVATE cxx_std_14)
target_include_directories(mid360_bridge PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(mid360_bridge ${catkin_LIBRARIES})
add_dependencies(mid360_bridge ${catkin_EXPORTED_TARGETS})
install(TARGETS mid360_bridge RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
