cmake_minimum_required(VERSION 3.8)
project(fastlio_pcd_localization)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common features filters io kdtree registration)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "msg/LocalizationStatus.msg"
  "srv/ConfirmBbs.srv"
  DEPENDENCIES builtin_interfaces)

add_library(localization_core src/localization_core.cpp)
target_compile_features(localization_core PUBLIC cxx_std_17)
target_include_directories(localization_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(localization_core Eigen3::Eigen)
ament_target_dependencies(localization_core sensor_msgs)

add_library(pcd_backends
  src/registration_backend.cpp
  src/map_manager.cpp
  src/initial_scan_assembler.cpp)
target_compile_features(pcd_backends PUBLIC cxx_std_17)
target_include_directories(pcd_backends PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(pcd_backends localization_core Eigen3::Eigen ${PCL_LIBRARIES})
ament_target_dependencies(pcd_backends pcl_conversions sensor_msgs)

add_executable(fastlio_pcd_localizer_node src/fastlio_pcd_localizer_node.cpp)
target_compile_features(fastlio_pcd_localizer_node PRIVATE cxx_std_17)
target_include_directories(fastlio_pcd_localizer_node PRIVATE include)
target_link_libraries(fastlio_pcd_localizer_node localization_core pcd_backends Eigen3::Eigen)
ament_target_dependencies(fastlio_pcd_localizer_node geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs
  std_srvs tf2 tf2_eigen tf2_geometry_msgs tf2_ros)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(fastlio_pcd_localizer_node "${cpp_typesupport_target}")

add_executable(pcd_backend_smoke src/pcd_backend_smoke.cpp)
target_compile_features(pcd_backend_smoke PRIVATE cxx_std_17)
target_include_directories(pcd_backend_smoke PRIVATE include ${PCL_INCLUDE_DIRS})
target_link_libraries(pcd_backend_smoke pcd_backends Eigen3::Eigen ${PCL_LIBRARIES})
ament_target_dependencies(pcd_backend_smoke pcl_conversions sensor_msgs)

install(TARGETS localization_core pcd_backends fastlio_pcd_localizer_node pcd_backend_smoke
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch docs DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_localization_core test/test_localization_core.cpp)
  target_link_libraries(test_localization_core localization_core Eigen3::Eigen)
  target_include_directories(test_localization_core PRIVATE include)
  ament_add_gtest(test_pcl_backends test/test_pcl_backends.cpp)
  target_link_libraries(test_pcl_backends pcd_backends Eigen3::Eigen ${PCL_LIBRARIES})
  target_include_directories(test_pcl_backends PRIVATE include ${PCL_INCLUDE_DIRS})
  ament_target_dependencies(test_pcl_backends pcl_conversions sensor_msgs)
  # Pure waist-scan protocol / handoff-gate regression (no ROS graph needed).
  ament_add_gtest(test_waist_scan_protocol test/test_waist_scan_protocol.cpp)
  target_include_directories(test_waist_scan_protocol PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_libraries(localization_core pcd_backends)
ament_package()
