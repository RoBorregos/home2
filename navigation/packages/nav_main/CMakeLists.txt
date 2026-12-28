cmake_minimum_required(VERSION 3.8)
project(nav_main)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(frida_interfaces REQUIRED)
find_package(rtabmap_slam REQUIRED)
find_package(rtabmap_sync REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(ira_laser_tools REQUIRED)


install(DIRECTORY launch config bt
  DESTINATION share/${PROJECT_NAME})



  
  ament_python_install_package(${PROJECT_NAME})

  file(GLOB PYTHON_SCRIPTS scripts/*.py)
install(PROGRAMS ${PYTHON_SCRIPTS}
    DESTINATION lib/${PROJECT_NAME}) 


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

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_approach_planner test/test_approach_planner.py)
  ament_add_pytest_test(test_door_window test/test_door_window.py)
  ament_add_pytest_test(test_follow_planner test/test_follow_planner.py)
  ament_add_pytest_test(test_handover test/test_handover.py)
  ament_add_pytest_test(test_nav_timing test/test_nav_timing.py)
  ament_add_pytest_test(test_social_space test/test_social_space.py)
  ament_add_pytest_test(test_semantic_nav test/test_semantic_nav.py)

endif()


ament_package()
