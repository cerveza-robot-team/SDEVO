cmake_minimum_required(VERSION 3.14)
project(image_representation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
  add_compile_options(-Wall -Wextra -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(dvs_msgs REQUIRED)
find_package(sdevo_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(image_representation
  src/ImageRepresentation.cpp
  src/ImageRepresentation_node.cpp
)
ament_target_dependencies(image_representation
  rclcpp
  std_msgs
  builtin_interfaces
  dvs_msgs
  sdevo_msgs
)
target_link_libraries(image_representation
  ${OpenCV_LIBS}
  yaml-cpp
)

add_executable(global_timer
  src/global_timer_node.cpp
)
ament_target_dependencies(global_timer
  rclcpp
  builtin_interfaces
)

install(TARGETS
  image_representation
  global_timer
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY cfg calib
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
