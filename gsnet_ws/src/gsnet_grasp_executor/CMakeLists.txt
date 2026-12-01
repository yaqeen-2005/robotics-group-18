cmake_minimum_required(VERSION 3.8)
project(gsnet_grasp_executor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(gsnet_grasp_interfaces REQUIRED)

add_executable(grasp_executor src/grasp_executor.cpp)
target_compile_features(grasp_executor PUBLIC cxx_std_17)
ament_target_dependencies(grasp_executor
  rclcpp std_srvs tf2_eigen moveit_ros_planning_interface gsnet_grasp_interfaces)

install(TARGETS grasp_executor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
