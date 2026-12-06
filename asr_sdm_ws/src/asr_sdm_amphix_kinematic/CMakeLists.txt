cmake_minimum_required(VERSION 3.14)
project(asr_sdm_amphix_kinematic CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Scene emit: URDF -> AmphiX .scn. Shared by the generator tool and the bridge.
add_library(${PROJECT_NAME}_scene STATIC src/scene.cpp)
target_include_directories(${PROJECT_NAME}_scene PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}_scene ament_index_cpp)
target_link_libraries(${PROJECT_NAME}_scene tinyxml2::tinyxml2)

# Standalone tool so the Python launch can keep owning xacro expansion.
add_executable(scene_generator src/scene_generator.cpp)
target_link_libraries(scene_generator ${PROJECT_NAME}_scene)

add_executable(kinematic_bridge src/bridge.cpp)
target_include_directories(kinematic_bridge PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(kinematic_bridge
  rclcpp ament_index_cpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2 tf2_ros)
target_link_libraries(kinematic_bridge ${PROJECT_NAME}_scene)

install(
  TARGETS kinematic_bridge scene_generator
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY include/
  DESTINATION include)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

install(
  DIRECTORY data
  DESTINATION share/${PROJECT_NAME})

install(
  FILES package.xml README.md
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
