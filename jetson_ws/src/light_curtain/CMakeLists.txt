cmake_minimum_required(VERSION 3.16)
project(light_curtain LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(MODBUS REQUIRED IMPORTED_TARGET libmodbus)

# Message names match the earlier package, so the existing monitor works unchanged.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BeamStatus.msg"
  "msg/CurtainStatus.msg"
  "msg/HandCell.msg"
  "msg/ShelfHands.msg"
  "msg/AxisTiming.msg"
  "msg/LatencyStats.msg"
  "msg/PickVisit.msg"
  "msg/PickProgress.msg"
  "msg/PickStatus.msg"
  "msg/CameraCheck.msg"
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Logic without ROS, so it can be tested alone.
add_library(shelf_logic STATIC src/shelf_core.cpp src/pick_core.cpp src/glv_parser.cpp)
target_include_directories(shelf_logic PUBLIC include)

foreach(node gc_modbus_driver glv_serial_driver shelf_mapper latency_probe)
  add_executable(${node} src/${node}.cpp)
  target_include_directories(${node} PRIVATE include)
  ament_target_dependencies(${node} rclcpp std_msgs)
  target_link_libraries(${node} "${typesupport}" shelf_logic Threads::Threads)
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()
target_link_libraries(gc_modbus_driver PkgConfig::MODBUS)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name test_shelf_core test_pick_core test_glv_parser test_latency_core)
    ament_add_gtest(${name} test/${name}.cpp)
    target_include_directories(${name} PRIVATE include)
    target_link_libraries(${name} shelf_logic)
  endforeach()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
