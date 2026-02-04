cmake_minimum_required(VERSION 3.8)
project(ap_uart_rx)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
# ===== ap_uart_rx 노드 =====
add_executable(ap_uart_rx
  src/ap_uart_rx.cpp
)

ament_target_dependencies(ap_uart_rx
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs     # ★ 추가
  tf2          # ★ 추가
  tf2_ros
)


# ===== imu_tf_broadcaster 노드 =====
add_executable(imu_tf_broadcaster
  src/imu_tf_broadcaster.cpp
)

ament_target_dependencies(imu_tf_broadcaster
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
)

install(TARGETS
  ap_uart_rx
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  imu_tf_broadcaster
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
