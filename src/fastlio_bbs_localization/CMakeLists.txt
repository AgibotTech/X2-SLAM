cmake_minimum_required(VERSION 3.8)
project(fastlio_bbs_localization)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(CUDAToolkit REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Install upstream 3D-BBS GPU library separately (normally to /usr/local).
set(GPU_BBS3D_LOCAL_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/../3d_bbs/install")
find_path(GPU_BBS3D_INCLUDE_DIR NAMES gpu_bbs3d/bbs3d.cuh
  HINTS "${GPU_BBS3D_LOCAL_PREFIX}/include" /usr/local/include)
find_library(GPU_BBS3D_LIBRARY NAMES gpu_bbs3d
  HINTS "${GPU_BBS3D_LOCAL_PREFIX}/lib" /usr/local/lib /usr/local/lib64)

if(GPU_BBS3D_INCLUDE_DIR AND GPU_BBS3D_LIBRARY)
  add_executable(fastlio_bbs_relocalizer src/fastlio_bbs_relocalizer.cpp)
  target_compile_features(fastlio_bbs_relocalizer PRIVATE cxx_std_17)
  target_include_directories(fastlio_bbs_relocalizer PRIVATE ${GPU_BBS3D_INCLUDE_DIR} ${PCL_INCLUDE_DIRS})
  target_link_libraries(fastlio_bbs_relocalizer ${GPU_BBS3D_LIBRARY} ${PCL_LIBRARIES} Eigen3::Eigen CUDA::cudart)
  set_target_properties(fastlio_bbs_relocalizer PROPERTIES
    BUILD_RPATH "${GPU_BBS3D_LOCAL_PREFIX}/lib"
    INSTALL_RPATH "${GPU_BBS3D_LOCAL_PREFIX}/lib")
  ament_target_dependencies(fastlio_bbs_relocalizer geometry_msgs pcl_conversions rclcpp sensor_msgs std_msgs std_srvs)
  install(TARGETS fastlio_bbs_relocalizer DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "3D-BBS GPU library absent: the relocalizer target is skipped. Install upstream 3D-BBS with BUILD_CUDA=ON before enabling it.")
endif()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
