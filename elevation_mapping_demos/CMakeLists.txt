cmake_minimum_required(VERSION 3.8)
project(elevation_mapping_demos)

find_package(ament_cmake REQUIRED)

#############
## Install ##
#############

install(DIRECTORY config doc launch rviz sample_data
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/tf_to_pose_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

##############
##   Test   ##
##############
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}
    test/empty_test.cpp
  )
endif()

ament_package()
