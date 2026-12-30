cmake_minimum_required(VERSION 3.16)
project(ejectplan LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Checked build: address and undefined-behaviour sanitizers plus the standard
# library's own debug checks. Used by the "checked-build" CI job (GCC or Clang).
option(EJECTPLAN_CHECKED "Build with sanitizers and libstdc++ debug mode" OFF)
if(EJECTPLAN_CHECKED AND NOT MSVC)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -D_GLIBCXX_DEBUG)
  add_link_options(-fsanitize=address,undefined)
endif()

add_library(ejectplan_core src/detlog.cpp src/config.cpp src/planner.cpp)
target_include_directories(ejectplan_core PUBLIC include)
if(MSVC)
  target_compile_options(ejectplan_core PRIVATE /W4)
else()
  target_compile_options(ejectplan_core PRIVATE -Wall -Wextra)
endif()

add_executable(ejectplan src/cli.cpp)
target_link_libraries(ejectplan PRIVATE ejectplan_core)

add_executable(make_stress_log tools/make_stress_log.cpp)
target_link_libraries(make_stress_log PRIVATE ejectplan_core)

enable_testing()
foreach(name detlog planner golden runs mine)
  add_executable(test_${name} tests/test_${name}.cpp)
  target_link_libraries(test_${name} PRIVATE ejectplan_core)
  target_include_directories(test_${name} PRIVATE tests)
  target_compile_definitions(test_${name} PRIVATE EJECTPLAN_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
  add_test(NAME ${name} COMMAND test_${name})
endforeach()
