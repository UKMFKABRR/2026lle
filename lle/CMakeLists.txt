cmake_minimum_required(VERSION 3.16)
project(lle)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Python package (gait generator, analysis, plotting, GUI)
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/gait_generator
  scripts/lle_gui
  scripts/plot_gait
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch meshes rviz urdf worlds gait_data
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_gait test/test_gait.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120)
endif()

ament_package()
