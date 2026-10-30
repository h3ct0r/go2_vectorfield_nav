cmake_minimum_required(VERSION 3.8)
project(go2_vf_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# go2_vf_bringup (Python): helpers the launch files share
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config rviz worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/send_goal.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # The overlay merged onto fw_bringup's Nav2 file passes the controller's validator
  ament_add_pytest_test(test_params test/test_params.py TIMEOUT 60)
  # The committed worlds are what worlds/make_worlds.py generates, and well-formed
  ament_add_pytest_test(test_worlds test/test_worlds.py TIMEOUT 60)
  # The whole stack, headless, walking to a goal: needs the image (unitree_mujoco, the policies)
  option(GO2_VF_SIM_TESTS "run the simulation launch test (slow, needs unitree_mujoco)" OFF)
  if(GO2_VF_SIM_TESTS)
    find_package(launch_testing_ament_cmake REQUIRED)
    add_launch_test(test/test_sim_nav.py TIMEOUT 600)
  endif()
endif()

ament_package()
