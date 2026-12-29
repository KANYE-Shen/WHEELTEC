cmake_minimum_required(VERSION 3.16)
project(wheeltec_fusion)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(nlohmann_json REQUIRED)
set(dependencies rclcpp rclcpp_components geometry_msgs sensor_msgs std_msgs std_srvs nav_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs)
foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()

add_library(fusion SHARED src/dynamic_mask.cpp src/astra_filter.cpp src/map_fuser.cpp
                          src/stationary_imu.cpp)
target_compile_options(fusion PRIVATE -O3 -Wall -Wextra)
ament_target_dependencies(fusion ${dependencies})
target_link_libraries(fusion ${OpenCV_LIBS} nlohmann_json::nlohmann_json)
rclcpp_components_register_nodes(fusion
  "wheeltec_fusion::StationaryImuNode"
  "wheeltec_fusion::DynamicMaskNode"
  "wheeltec_fusion::AstraObstacleFilterNode"
  "wheeltec_fusion::PoseGraphMapFuserNode")
install(TARGETS fusion LIBRARY DESTINATION lib)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_fusion test/test_fusion.cpp)
  ament_target_dependencies(test_fusion geometry_msgs sensor_msgs tf2 tf2_geometry_msgs)
  target_include_directories(test_fusion PRIVATE src)
  target_link_libraries(test_fusion ${OpenCV_LIBS})
endif()
ament_package()
