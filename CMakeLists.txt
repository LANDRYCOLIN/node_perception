cmake_minimum_required(VERSION 3.8)
project(rm_vehicle_perception)


if(NOT CMAKE_CXX_STANDARD)
set(CMAKE_CXX_STANDARD 17)
endif()


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(OpenCV REQUIRED)


# Messages
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
"msg/Vehicle.msg"
"msg/VehicleArray.msg"
DEPENDENCIES builtin_interfaces
)


include_directories(
include
${OpenCV_INCLUDE_DIRS}
)


add_executable(detector_tracker_node src/detector_tracker_node.cpp)
ament_target_dependencies(detector_tracker_node
rclcpp sensor_msgs std_msgs builtin_interfaces cv_bridge image_transport geometry_msgs vision_msgs)

rosidl_target_interfaces(detector_tracker_node
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_link_libraries(detector_tracker_node ${OpenCV_LIBS})


install(TARGETS detector_tracker_node
DESTINATION lib/${PROJECT_NAME})


install(DIRECTORY launch
DESTINATION share/${PROJECT_NAME}/)


install(DIRECTORY include/
DESTINATION include)


ament_export_dependencies(rosidl_default_runtime)
ament_package()