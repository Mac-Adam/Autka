cmake_minimum_required(VERSION 3.8)
project(roboracer_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(path_planner nodes/path_planner.cpp nodes/path_smoother.cpp)
target_link_libraries(path_planner Eigen3::Eigen)
target_compile_features(path_planner PRIVATE cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(path_planner PRIVATE -Wall -Wextra -Wpedantic)
endif()
ament_target_dependencies(path_planner geometry_msgs nav_msgs rclcpp tf2 tf2_geometry_msgs tf2_ros)

ament_python_install_package(${PROJECT_NAME})

install(TARGETS path_planner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch maps urdf worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)
install(FILES nodes/lidar_controller.py nodes/pure_pursuit.py
  DESTINATION share/${PROJECT_NAME}/nodes
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(python_tests test WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
endif()

ament_package()
