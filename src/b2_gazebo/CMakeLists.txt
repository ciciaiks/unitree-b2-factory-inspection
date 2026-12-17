cmake_minimum_required(VERSION 3.8)
project(b2_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 真实步态用的"平面约束"插件：锁 z/roll/pitch，放开 x/y/yaw，并发布 odom+TF
add_library(b2_planar_stabilizer SHARED src/planar_stabilizer.cpp)
target_include_directories(b2_planar_stabilizer PRIVATE ${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
target_link_libraries(b2_planar_stabilizer ${GAZEBO_LIBRARIES})
ament_target_dependencies(b2_planar_stabilizer
  rclcpp tf2_ros nav_msgs geometry_msgs)

add_library(b2_joint_pd SHARED src/joint_pd_controller.cpp)
target_include_directories(b2_joint_pd PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(b2_joint_pd ${GAZEBO_LIBRARIES})
ament_target_dependencies(b2_joint_pd rclcpp sensor_msgs std_msgs)

install(TARGETS b2_planar_stabilizer b2_joint_pd
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)

install(
  DIRECTORY launch urdf worlds config maps rviz scripts
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS tools/gen_map_from_world.py
           tools/make_map_viewer.py
           scripts/bumper_guard.py
           scripts/obstacle_driver.py
           scripts/trot_gait.py
           scripts/trot_ik.py
           scripts/trot_vmc.py
           scripts/trot_force.py
  scripts/b2_lio_adapter.py
  scripts/b2_lio_map.py
  scripts/b2_lio_cloud_accum.py
  scripts/map_tour.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
