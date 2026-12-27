cmake_minimum_required(VERSION 3.16)
project(five_bars_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

# Test de la description URDF, comparée à geometry.yaml et à la simulation MuJoCo
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_urdf test/test_urdf.py TIMEOUT 60)
endif()

ament_package()
