cmake_minimum_required(VERSION 3.8)
project(fastlio_scancontext)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-O3)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)

add_executable(fastlio_scancontext_backend
  src/fastlio_scancontext_backend.cpp
  include/scancontext/Scancontext.cpp
)

target_include_directories(fastlio_scancontext_backend PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
)

ament_target_dependencies(fastlio_scancontext_backend
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  tf2
  tf2_ros
  pcl_ros
  pcl_conversions
)

target_link_libraries(fastlio_scancontext_backend
  ${PCL_LIBRARIES}
  gtsam
)

install(TARGETS fastlio_scancontext_backend
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()