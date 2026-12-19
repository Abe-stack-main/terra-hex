cmake_minimum_required(VERSION 3.16)
project(terra_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  urdf
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/envelope_marker_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_envelope_and_urdf
    test/test_envelope_and_urdf.py
  )
endif()

ament_package()
