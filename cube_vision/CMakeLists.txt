cmake_minimum_required(VERSION 3.22)
project(cube_vision CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra)

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# 위치 계산은 ROS를 모른다. 그래서 CI에서 ROS 없이 빌드하고 테스트할 수 있다.
add_library(cube_detector_core STATIC src/cube_detector.cpp)
target_include_directories(cube_detector_core PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(cube_detector_core PUBLIC Eigen3::Eigen ${OpenCV_LIBS})

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_cube_detector test/test_cube_detector.cpp)
  target_link_libraries(test_cube_detector PRIVATE cube_detector_core GTest::gtest_main)
  add_test(NAME test_cube_detector COMMAND test_cube_detector)
endif()

find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
  find_package(geometry_msgs REQUIRED)
  find_package(message_filters REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(tf2_eigen REQUIRED)
  find_package(tf2_ros REQUIRED)

  add_executable(cube_detector src/cube_detector_node.cpp)
  target_link_libraries(cube_detector PRIVATE cube_detector_core)
  ament_target_dependencies(cube_detector PUBLIC
    geometry_msgs message_filters rclcpp sensor_msgs tf2_eigen tf2_ros)
  install(TARGETS cube_detector DESTINATION lib/${PROJECT_NAME})
  ament_package()
else()
  message(STATUS "ROS 2가 없어 위치 계산과 테스트만 빌드합니다.")
endif()
