cmake_minimum_required(VERSION 3.8)
project(demo_ar_navigate)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

find_package(aruco_opencv_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)


# Python nodes
install(PROGRAMS
  scripts/ar_navigate.py
  DESTINATION lib/${PROJECT_NAME}
)


# Directories
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)


ament_package()
