cmake_minimum_required(VERSION 3.8)
project(ranger_xarm_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/cmd_vel_deadman.py
  scripts/imu_yaw_bias_corrector.py
  scripts/lidar_odometry_relay.py
  scripts/arm_pose.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # The base driver's parameters from ranger_driver.launch.py and base_bringup.launch.py,
  # evaluated by walking the launch descriptions; starts nothing.
  ament_add_pytest_test(test_driver_launch test/test_driver_launch.py
    TIMEOUT 60)
endif()

ament_package()
