cmake_minimum_required(VERSION 3.8)
project(frida_il)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  ${PROJECT_NAME}/demo_recorder.py
  ${PROJECT_NAME}/il_cli.py
  ${PROJECT_NAME}/il_ui.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch web DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(frida_il_tests test)
endif()

ament_package()
