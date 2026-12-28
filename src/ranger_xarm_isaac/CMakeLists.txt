cmake_minimum_required(VERSION 3.8)
project(ranger_xarm_isaac)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Scripts must be listed here individually or they are not installed to
# lib/${PROJECT_NAME} and the launch files cannot find them.
install(PROGRAMS
  scripts/urdf_to_usd.py
  scripts/isaac_bringup.py
  scripts/joint_state_effort_filter.py
  scripts/joint_command_merger.py
  scripts/isaac_sensors.py
  scripts/isaac_contacts.py
  scripts/isaac_scenes.py
  scripts/isaac_contact_relay.py
  DESTINATION lib/${PROJECT_NAME}
)
# Imported by isaac_bringup.py, urdf_to_usd.py, isaac_contacts.py,
# isaac_contact_relay.py (from their own directory) and control.launch.py; run
# as `python3 -I isaac_settings.py converter-gpu-args ...` by the tools that
# call the converter before the bring-up.
install(FILES
  scripts/isaac_settings.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # The bring-up's settings for a shared machine (GPU, ports, pacing) and
  # that, without them, it does what it did before. Needs no simulator.
  ament_add_pytest_test(test_isaac_settings test/test_isaac_settings.py
    TIMEOUT 60)
endif()

ament_package()
