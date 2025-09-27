cmake_minimum_required(VERSION 3.8)
project(my_motor_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(bimax_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/NormalCommand.srv"
  DEPENDENCIES builtin_interfaces
)
add_library(motor_driver SHARED
 src/motor_driver.cpp
)
add_executable(${PROJECT_NAME}_node src/motor_coordinator.cpp)

include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/my_motor_driver
)
ament_target_dependencies(motor_driver
  rclcpp
  std_msgs
  bimax_msgs
)
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  std_msgs
  bimax_msgs
  std_srvs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(${PROJECT_NAME}_node
   motor_driver
  ${cpp_typesupport_target}
  ${CMAKE_CURRENT_SOURCE_DIR}/lib/libeu_harmonic.so
)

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

install(TARGETS
   motor_driver
  ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

# ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/dix_lifter_driver.py
  scripts/left_hand_driver.py
  scripts/lifter_driver.py
  scripts/running.py
  scripts/gripper_driver.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY 
  lib/
  DESTINATION lib
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
