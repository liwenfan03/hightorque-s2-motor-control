cmake_minimum_required(VERSION 3.16)
project(hightorque_s2 CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(hts2
  src/protocol.cpp
  src/adapter.cpp
  src/config.cpp
  src/motor.cpp
  src/runner.cpp
  src/zero.cpp src/pairing.cpp src/control.cpp src/plot.cpp src/live.cpp src/sweep.cpp
)
find_package(Threads REQUIRED)
target_include_directories(hts2 PUBLIC include)
target_link_libraries(hts2 PUBLIC Threads::Threads)  # live plot server thread
target_compile_options(hts2 PRIVATE -Wall -Wextra)

foreach(tool s2_tool bus_test)
  add_executable(${tool} tools/${tool}.cpp)
  target_link_libraries(${tool} PRIVATE hts2)
  target_compile_options(${tool} PRIVATE -Wall -Wextra)
  target_compile_definitions(${tool} PRIVATE HTS2_SOURCE_DIR="${CMAKE_SOURCE_DIR}")  # finds config/motors.conf
endforeach()
target_sources(s2_tool PRIVATE tools/test_suite.cpp)

enable_testing()
add_executable(protocol_test tests/protocol_test.cpp)
target_link_libraries(protocol_test PRIVATE hts2 Threads::Threads)
target_compile_options(protocol_test PRIVATE -Wall -Wextra)
target_compile_definitions(protocol_test PRIVATE HTS2_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME protocol_test COMMAND protocol_test)
add_executable(sweep_test tests/sweep_test.cpp)
target_link_libraries(sweep_test PRIVATE hts2 Threads::Threads)
target_compile_options(sweep_test PRIVATE -Wall -Wextra)
add_test(NAME sweep_test COMMAND sweep_test)
