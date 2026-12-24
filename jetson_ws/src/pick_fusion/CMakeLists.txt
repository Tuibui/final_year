cmake_minimum_required(VERSION 3.16)
project(pick_fusion LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(light_curtain REQUIRED)
find_package(hand_detect REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Threads REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MethodDecision.msg"
  "msg/PickDecision.msg"
  "msg/PickTiming.msg"
  DEPENDENCIES std_msgs builtin_interfaces
)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(fusion_logic STATIC src/fusion_core.cpp)
target_include_directories(fusion_logic PUBLIC include)

foreach(node fusion_node trial_logger mock_sensors)
  add_executable(${node} src/${node}.cpp)
  ament_target_dependencies(${node} rclcpp std_msgs light_curtain hand_detect)
  target_link_libraries(${node} "${typesupport}" fusion_logic Threads::Threads)
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_fusion_core test/test_fusion_core.cpp)
  target_link_libraries(test_fusion_core fusion_logic)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
