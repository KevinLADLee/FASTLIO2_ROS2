cmake_minimum_required(VERSION 3.8)
project(fastlio2)

# Set C++ standard
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Set build type
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release")
endif()


# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)
find_package(yaml-cpp REQUIRED)

# Optional dependencies
find_package(livox_ros_driver2 QUIET)
find_package(OpenMP QUIET)
find_package(GTSAM QUIET)
find_package(visualization_msgs QUIET)

# Set source files
set(SRC_LIST
  src/map_builder/commons.cpp
  src/map_builder/ieskf.cpp
  src/map_builder/imu_processor.cpp
  src/map_builder/ikd_Tree.cpp
  src/map_builder/lidar_processor.cpp
  src/map_builder/map_builder.cpp
  src/utils.cpp
)

# PGO sources (conditional)
set(PGO_SRC_LIST
  src/pgo/commons.cpp
  src/pgo/simple_pgo.cpp
)

# Create executable
add_executable(lio_node
  src/lio_node.cpp
  ${SRC_LIST}
)

# Set dependencies
set(FASTLIO2_DEPENDENCIES
  rclcpp
  std_msgs
  tf2
  tf2_ros
  nav_msgs
  sensor_msgs
  pcl_conversions
  geometry_msgs
)

if(livox_ros_driver2_FOUND)
  message(STATUS "livox_ros_driver2 found")
  list(APPEND FASTLIO2_DEPENDENCIES livox_ros_driver2)
  target_compile_definitions(lio_node PRIVATE LIVOX_LIDAR_EN)
endif()

# Add PGO support if GTSAM is found
if(GTSAM_FOUND AND visualization_msgs_FOUND)
  message(STATUS "GTSAM and visualization_msgs found - enabling PGO support")
  target_sources(lio_node PRIVATE ${PGO_SRC_LIST})
  list(APPEND FASTLIO2_DEPENDENCIES visualization_msgs)
  target_compile_definitions(lio_node PRIVATE PGO_EN)
  target_link_libraries(lio_node gtsam)
endif()

ament_target_dependencies(lio_node ${FASTLIO2_DEPENDENCIES})

# Set linking
target_link_libraries(lio_node
  yaml-cpp
  ${PCL_LIBRARIES}
)

# Set compile options
target_compile_options(lio_node PRIVATE
  $<$<COMPILE_LANGUAGE:CXX>:-pthread -fexceptions -Wno-dev>
  $<$<COMPILE_LANGUAGE:C>:-fexceptions>
)

# Add OpenMP support
if(OpenMP_FOUND)
  message(STATUS "OpenMP found")
  target_compile_definitions(lio_node PRIVATE MP_EN)
  target_link_libraries(lio_node ${OpenMP_CXX_LIBRARIES})
  target_compile_options(lio_node PRIVATE ${OpenMP_CXX_FLAGS})
endif()

# Add compile definitions
target_compile_definitions(lio_node PRIVATE SOPHUS_USE_BASIC_LOGGING)

# Set optimization flags
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  target_compile_options(lio_node PRIVATE
    -O3
    -Wall
    -Wextra
    -Wpedantic
  )
endif()

# Add include directories for header files
target_include_directories(lio_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)


install(TARGETS lio_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})




if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
