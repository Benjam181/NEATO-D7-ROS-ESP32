cmake_minimum_required(VERSION 3.10)
project(rplidar_tcp_driver_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

link_directories($ENV{CONDA_PREFIX}/lib)

add_executable(tcpLidarNode src/tcpLidarNode.cpp)
ament_target_dependencies(tcpLidarNode rclcpp sensor_msgs)

# Force le chargement de libpython pour résoudre les symboles Python
# requis au runtime par les bibliothèques de typesupport chargées
# dynamiquement par rclcpp (contournement d'un souci de résolution
# de symboles en "flat namespace" sur macOS)
target_link_libraries(tcpLidarNode "$ENV{CONDA_PREFIX}/lib/libpython3.12.dylib")

add_executable(movementNode src/movementNode.cpp)
ament_target_dependencies(movementNode rclcpp geometry_msgs std_msgs)
target_link_libraries(movementNode "$ENV{CONDA_PREFIX}/lib/libpython3.12.dylib")

add_executable(encoderTelemetryNode src/encoderTelemetryNode.cpp)
ament_target_dependencies(encoderTelemetryNode rclcpp sensor_msgs)
target_link_libraries(encoderTelemetryNode "$ENV{CONDA_PREFIX}/lib/libpython3.12.dylib")

add_executable(wheelOdomNode src/wheelOdomNode.cpp)
ament_target_dependencies(wheelOdomNode rclcpp sensor_msgs geometry_msgs nav_msgs tf2_ros)
target_link_libraries(wheelOdomNode "$ENV{CONDA_PREFIX}/lib/libpython3.12.dylib")

install(TARGETS
  tcpLidarNode
  movementNode
  encoderTelemetryNode
  wheelOdomNode
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()