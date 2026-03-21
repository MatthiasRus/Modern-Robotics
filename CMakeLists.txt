cmake_minimum_required(VERSION 3.15)
project(ModernRobotics VERSION 1.0 LANGUAGES CXX)

# C++ Standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Build type default
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ─── Optional: Eigen (linear algebra) ───────────────────────────────────────
# Install with: sudo apt install libeigen3-dev  (or brew install eigen)
find_package(Eigen3 QUIET)
if(Eigen3_FOUND)
  message(STATUS "Eigen3 found – enabling Eigen support")
else()
  message(WARNING "Eigen3 not found – skipping Eigen-dependent code")
endif()

# ─── Source files ────────────────────────────────────────────────────────────
# Add every .cpp file you create under src/ here
set(SOURCES
    src/main.cpp
    src/se3.cpp
    src/so3.cpp
    src/kinematics.cpp
    coms/SerialPort.cpp
)

# ─── Main executable ─────────────────────────────────────────────────────────
add_executable(modern_robotics ${SOURCES})

target_include_directories(modern_robotics PRIVATE
    ${CMAKE_SOURCE_DIR}/includes
)

if(Eigen3_FOUND)
  target_link_libraries(modern_robotics PRIVATE Eigen3::Eigen)
  target_compile_definitions(modern_robotics PRIVATE USE_EIGEN)
endif()

# ─── Compiler warnings ───────────────────────────────────────────────────────
target_compile_options(modern_robotics PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
)

# ─── Tests (optional, toggle with -DBUILD_TESTS=ON) ─────────────────────────
option(BUILD_TESTS "Build unit tests" OFF)
if(BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()