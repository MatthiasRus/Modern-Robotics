cmake_minimum_required(VERSION 3.15)
project(ModernRobotics VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 REQUIRED)


add_library(mr_lib STATIC
    src/math.cpp
    src/robot_arm.cpp
)

target_include_directories(mr_lib PUBLIC
    ${CMAKE_SOURCE_DIR}/includes
)

target_link_libraries(mr_lib PUBLIC Eigen3::Eigen)

add_executable(modern_robotics
    src/main.cpp
    coms/SerialPort.cpp
)

target_link_libraries(modern_robotics PRIVATE mr_lib)

target_compile_options(modern_robotics PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)