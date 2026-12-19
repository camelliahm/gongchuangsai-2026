cmake_minimum_required(VERSION 3.8)
project(lidar_pose_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

set(COMMON_SOURCES
  src/extrinsic.cpp
  src/scan_matcher.cpp
)

add_executable(lidar_pose_bridge
  src/lidar_pose_bridge.cpp
  ${COMMON_SOURCES}
)

add_executable(lidar_extrinsic_calib
  src/lidar_extrinsic_calib.cpp
  ${COMMON_SOURCES}
)

foreach(tgt lidar_pose_bridge lidar_extrinsic_calib)
  target_include_directories(${tgt} PRIVATE
    src
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
  )
  ament_target_dependencies(${tgt} rclcpp sensor_msgs)
  install(TARGETS ${tgt}
    DESTINATION lib/${PROJECT_NAME}
  )
endforeach()

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
