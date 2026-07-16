cmake_minimum_required(VERSION 3.8)
project(ros2_qt_gui)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets Core)

set(SOURCES
  src/main.cpp
  src/mainwindow.cpp
  src/config_manager.cpp
  src/ros_manager.cpp
  src/map_renderer.cpp
  src/nav_controller.cpp
  src/launch_manager.cpp
)

set(HEADERS
  include/ros2_qt_gui/mainwindow.h
  include/ros2_qt_gui/config_manager.h
  include/ros2_qt_gui/ros_manager.h
  include/ros2_qt_gui/map_renderer.h
  include/ros2_qt_gui/nav_controller.h
  include/ros2_qt_gui/launch_manager.h
)

qt5_add_resources(QRC_FILES resources/resources.qrc)

add_executable(ros2_qt_gui ${SOURCES} ${HEADERS} ${QRC_FILES})

target_include_directories(ros2_qt_gui PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(ros2_qt_gui
  Qt5::Widgets
  Qt5::Core)

ament_target_dependencies(ros2_qt_gui
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  nav2_msgs
  tf2_geometry_msgs
  ament_index_cpp)

install(TARGETS ros2_qt_gui
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME})

ament_package()
