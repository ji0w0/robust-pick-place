cmake_minimum_required(VERSION 3.22)
project(pick_moveit CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)

# pick_fsm은 ROS 없이 빌드되는 상태를 지키려고 ament 패키지로 바꾸지 않았다.
# 여기서는 인터페이스 헤더만 쓴다.
set(PICK_FSM_INCLUDE ${CMAKE_CURRENT_SOURCE_DIR}/../pick_fsm/include)

add_library(pick_moveit STATIC src/moveit_arm.cpp src/panda_gripper.cpp)
target_include_directories(pick_moveit PUBLIC include ${PICK_FSM_INCLUDE})
ament_target_dependencies(pick_moveit PUBLIC
  control_msgs geometry_msgs moveit_msgs moveit_ros_planning_interface
  rclcpp rclcpp_action sensor_msgs)

add_executable(motion_check src/motion_check.cpp)
target_link_libraries(motion_check PRIVATE pick_moveit)

# 상태 머신 소스는 pick_fsm에 있는 것을 그대로 컴파일한다. 복사본을 두면 테스트한 코드와 달라질 수 있다.
add_executable(pick_cube src/pick_cube.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../pick_fsm/src/pick_state_machine.cpp)
target_link_libraries(pick_cube PRIVATE pick_moveit)

install(TARGETS motion_check pick_cube DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pure_logic test/test_pure_logic.cpp)
  target_include_directories(test_pure_logic PRIVATE include ${PICK_FSM_INCLUDE})
  ament_target_dependencies(test_pure_logic moveit_ros_planning_interface)
endif()

ament_package()
