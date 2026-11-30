cmake_minimum_required(VERSION 3.0.2)
project(uav_mission)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/goal_relay.py scripts/bspline_to_path.py scripts/waypoints_to_ego.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
