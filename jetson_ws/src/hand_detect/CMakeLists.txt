cmake_minimum_required(VERSION 3.18)
project(hand_detect LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HandBox.msg"
  "msg/Inspection.msg"
  DEPENDENCIES std_msgs
)

# Off lets the messages and the rest of the system build without DeepStream.
option(BUILD_DEEPSTREAM_NODE "Build the camera node" ON)
if(BUILD_DEEPSTREAM_NODE)
  find_package(Threads REQUIRED)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GST REQUIRED IMPORTED_TARGET gstreamer-1.0)
  set(DEEPSTREAM_ROOT "/opt/nvidia/deepstream/deepstream" CACHE PATH "DeepStream SDK root")
  find_path(DS_INCLUDE nvdsmeta.h PATHS "${DEEPSTREAM_ROOT}/sources/includes" REQUIRED)
  find_library(DS_META nvds_meta PATHS "${DEEPSTREAM_ROOT}/lib" REQUIRED)
  find_library(DS_GST_META nvdsgst_meta PATHS "${DEEPSTREAM_ROOT}/lib" REQUIRED)
  rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")

  add_executable(deepstream_node src/deepstream_node.cpp)
  target_include_directories(deepstream_node PRIVATE include "${DS_INCLUDE}")
  target_compile_options(deepstream_node PRIVATE -Wall -Wextra)
  ament_target_dependencies(deepstream_node rclcpp std_msgs)
  target_link_libraries(deepstream_node "${typesupport}" PkgConfig::GST
    "${DS_META}" "${DS_GST_META}" Threads::Threads)
  set_target_properties(deepstream_node PROPERTIES INSTALL_RPATH "${DEEPSTREAM_ROOT}/lib")
  install(TARGETS deepstream_node DESTINATION lib/${PROJECT_NAME})
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_result test/test_result.cpp)
  target_include_directories(test_result PRIVATE include)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
