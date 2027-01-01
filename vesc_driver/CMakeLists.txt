cmake_minimum_required(VERSION 3.10)
project(vesc_driver)

# Set minimum C++ standard to C++14
if(NOT "${CMAKE_CXX_STANDARD_COMPUTED_DEFAULT}")
  message(STATUS "Changing CXX_STANDARD from C++98 to C++14")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14")
elseif("${CMAKE_CXX_STANDARD_COMPUTED_DEFAULT}" STREQUAL "98")
  message(STATUS "Changing CXX_STANDARD from C++98 to C++14")
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(Threads)

###########
## Build ##
###########

# node library
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/vesc_driver.cpp
  src/vesc_interface.cpp
  src/vesc_packet.cpp
  src/vesc_packet_factory.cpp
)
target_link_libraries(${PROJECT_NAME}
  ${CMAKE_THREAD_LIBS_INIT}
)
rclcpp_components_register_nodes(${PROJECT_NAME} "vesc_driver::VescDriver")

# Its own main, so that the process ends with an error when the VESC is lost.
ament_auto_add_executable(${PROJECT_NAME}_node
  src/vesc_driver_main.cpp
)

ament_auto_add_executable(
  vesc_device_namer
  src/vesc_device_namer.cpp
  src/vesc_device_uuid_lookup.cpp
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Every test/test_*.py, against a simulated VESC.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_vesc_driver test
    TIMEOUT 180
    ENV VESC_DRIVER_NODE=$<TARGET_FILE:${PROJECT_NAME}_node>
    APPEND_LIBRARY_DIRS $<TARGET_FILE_DIR:${PROJECT_NAME}>
  )
endif()

ament_auto_package(
  INSTALL_TO_SHARE
    launch
    params
)
