cmake_minimum_required(VERSION 3.8)
project(elevation_mapping)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
add_compile_definitions(ROS2_BUILD)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)

set(AMENT_DEPENDENCIES
  filters
  geometry_msgs
  grid_map_core
  grid_map_cv
  grid_map_msgs
  grid_map_ros
  kindr
  kindr_ros
  message_filters
  message_logger
  pcl_conversions
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  tf2_ros
)

foreach(dep IN LISTS AMENT_DEPENDENCIES)
  find_package(${dep} REQUIRED)
endforeach()

###########
# Library #
###########

# Our custom pcl type with precompiled template instantiations.
add_library(${PROJECT_NAME}_pcl_types SHARED
  src/PointXYZRGBConfidenceRatio.cpp
)
target_include_directories(${PROJECT_NAME}_pcl_types
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(${PROJECT_NAME}_pcl_types
  SYSTEM PUBLIC
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(${PROJECT_NAME}_pcl_types
  ${PCL_LIBRARIES}
)
ament_target_dependencies(${PROJECT_NAME}_pcl_types
  grid_map_core
)

add_library(${PROJECT_NAME}_library SHARED
  src/ElevationMapping.cpp
  src/ElevationMap.cpp
  src/input_sources/Input.cpp
  src/input_sources/InputSourceManager.cpp
  src/postprocessing/PostprocessorPool.cpp
  src/postprocessing/PostprocessingWorker.cpp
  src/postprocessing/PostprocessingPipelineFunctor.cpp
  src/RobotMotionMapUpdater.cpp
  src/sensor_processors/SensorProcessorBase.cpp
  src/sensor_processors/StructuredLightSensorProcessor.cpp
  src/sensor_processors/StereoSensorProcessor.cpp
  src/sensor_processors/LaserSensorProcessor.cpp
  src/sensor_processors/PerfectSensorProcessor.cpp
)
target_compile_definitions(${PROJECT_NAME}_library PUBLIC ROS2_BUILD=1)
target_include_directories(${PROJECT_NAME}_library
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(${PROJECT_NAME}_library
  SYSTEM PUBLIC
    ${Boost_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${PCL_INCLUDE_DIRS}
)
ament_target_dependencies(${PROJECT_NAME}_library
  ${AMENT_DEPENDENCIES}
)
target_link_libraries(${PROJECT_NAME}_library
  ${PROJECT_NAME}_pcl_types
  ${PCL_LIBRARIES}
  Boost::system
  Boost::thread
  Eigen3::Eigen
  pthread
)

##############
# Executable #
##############

add_executable(${PROJECT_NAME}
  src/elevation_mapping_node.cpp
)
target_link_libraries(${PROJECT_NAME}
  ${PROJECT_NAME}_library
)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  message_logger
)

#############
## Install ##
#############

install(
  TARGETS
    ${PROJECT_NAME}_pcl_types
    ${PROJECT_NAME}_library
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS
    ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_library ${PROJECT_NAME}_pcl_types)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  ${AMENT_DEPENDENCIES}
  Boost
  Eigen3
  PCL
)

##########
## Test ##
##########

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(grid_map_filters REQUIRED)

  # Cumulative distribution & ElevationMap
  ament_add_gtest(test_${PROJECT_NAME}_cumulative_distribution
    test/ElevationMapTest.cpp
    test/test_elevation_mapping.cpp
    test/WeightedEmpiricalCumulativeDistributionFunctionTest.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}_cumulative_distribution
    ${PROJECT_NAME}_library
  )

  # Input sources
  ament_add_gtest(test_${PROJECT_NAME}_input_sources
    test/input_sources/test_input_sources.cpp
    test/input_sources/InputSourcesTest.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}_input_sources
    ${PROJECT_NAME}_library
  )

  # Postprocessor
  ament_add_gtest(test_${PROJECT_NAME}_postprocessor
    test/postprocessing/main.cpp
    test/postprocessing/PostprocessorTest.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}_postprocessor
    ${PROJECT_NAME}_library
  )

  # Thread safe parameter wrapper test
  ament_add_gtest(test_${PROJECT_NAME}_thread_safe_parameter_wrapper
    test/ThreadSafeParameterWrapperTest.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}_thread_safe_parameter_wrapper
    ${PROJECT_NAME}_library
  )
endif()

ament_package()
