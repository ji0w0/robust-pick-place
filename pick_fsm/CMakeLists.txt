cmake_minimum_required(VERSION 3.16)
project(pick_fsm CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

# 핵심 로직. ROS 2, MoveIt 2, Isaac Sim에 의존하지 않는다.
add_library(pick_fsm src/pick_state_machine.cpp)
target_include_directories(pick_fsm PUBLIC include)

# 시뮬레이터 없이 돌려 보기 위한 가짜 구현. 헤더만 있다.
add_library(pick_fake INTERFACE)
target_include_directories(pick_fake INTERFACE fake)
target_link_libraries(pick_fake INTERFACE pick_fsm)

add_executable(pick_demo demo/demo.cpp)
target_link_libraries(pick_demo PRIVATE pick_fake)

enable_testing()
add_executable(pick_tests test/test_pick_state_machine.cpp)
target_link_libraries(pick_tests PRIVATE pick_fake)
add_test(NAME pick_tests COMMAND pick_tests)
