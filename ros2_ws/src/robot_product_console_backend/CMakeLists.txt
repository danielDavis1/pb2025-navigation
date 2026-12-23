cmake_minimum_required(VERSION 3.20)
project(robot_product_console_backend)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

install(
  DIRECTORY
    launch
    public
    resource
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/__init__.py
    scripts/server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
