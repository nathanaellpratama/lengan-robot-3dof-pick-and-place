cmake_minimum_required(VERSION 3.8)
project(lengan_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config worlds launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/mulai_sim.py DESTINATION lib/${PROJECT_NAME})

ament_package()
