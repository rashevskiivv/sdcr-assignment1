cmake_minimum_required(VERSION 3.16)
project(sdcr_assignment1 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)      # the static ZeroMQ client goes into a .so

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# CoppeliaSim ZeroMQ remote API C++ client (built from the CoppeliaSim installation)
set(ZMQ_CLIENT_DIR $ENV{COPPELIASIM_ROOT_DIR}/programming/zmqRemoteApi/clients/cpp)
add_subdirectory(${ZMQ_CLIENT_DIR} ${CMAKE_BINARY_DIR}/zmq_client EXCLUDE_FROM_ALL)

# hardware plugin
add_library(coppeliasim_system SHARED src/coppeliasim_system.cpp)
target_include_directories(coppeliasim_system PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(coppeliasim_system
  PUBLIC hardware_interface::hardware_interface pluginlib::pluginlib
         rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle
  PRIVATE RemoteAPIClient ${CMAKE_DL_LIBS})   # dladdr/dlopen: keep the library loaded (see pin_library)
target_include_directories(coppeliasim_system PRIVATE ${ZMQ_CLIENT_DIR})
# warnings only for our own code, not for the CoppeliaSim client
target_compile_options(coppeliasim_system PRIVATE -Wall -Wextra -Wpedantic)
pluginlib_export_plugin_description_file(hardware_interface sdcr_assignment1_plugins.xml)

install(TARGETS coppeliasim_system LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

install(
  DIRECTORY launch rviz urdf config
  DESTINATION share/${PROJECT_NAME}
)

# test tooling: ros2 run sdcr_assignment1 run_test.py <test> / plot_test.py <folder>
install(PROGRAMS scripts/run_test.py scripts/plot_test.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
