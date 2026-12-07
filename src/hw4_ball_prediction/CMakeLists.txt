cmake_minimum_required(VERSION 3.16)
project(hw4_ball_prediction LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "msg/LandingPrediction.msg"
  DEPENDENCIES std_msgs builtin_interfaces geometry_msgs)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(ball_prediction src/ball_prediction.cpp)
add_library(hw4_ballistics INTERFACE)
target_include_directories(hw4_ballistics INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(ball_prediction hw4_ballistics)
add_executable(prediction_monitor src/prediction_monitor.cpp)
foreach(target ball_prediction prediction_monitor)
  target_compile_features(${target} PRIVATE cxx_std_17)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  ament_target_dependencies(${target} rclcpp geometry_msgs visualization_msgs)
  target_link_libraries(${target} "${typesupport}")
endforeach()

install(TARGETS ball_prediction prediction_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(TARGETS hw4_ballistics EXPORT export_hw4_ballistics)
ament_export_targets(export_hw4_ballistics)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
