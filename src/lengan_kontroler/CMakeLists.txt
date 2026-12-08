cmake_minimum_required(VERSION 3.8)
project(lengan_kontroler)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
set(DEPS ament_index_cpp controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle
         realtime_tools std_msgs trajectory_msgs)
foreach(d ${DEPS})
  find_package(${d} REQUIRED)
endforeach()

# Plugin kontroler (dimuat controller_manager di dalam Gazebo)
add_library(lengan_kontroler SHARED src/kontroler_sendi.cpp src/penjadwal_fuzzy.cpp src/sensor_derau.cpp)
target_compile_features(lengan_kontroler PUBLIC cxx_std_17)
target_include_directories(lengan_kontroler PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(lengan_kontroler ${DEPS})
pluginlib_export_plugin_description_file(controller_interface lengan_kontroler.xml)

install(TARGETS lengan_kontroler EXPORT export_lengan_kontroler
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # uji modul tanpa ROS: tabel fuzzy (vs skfuzzy dan Python) dan sensor berderau
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_inti test/test_inti.cpp src/penjadwal_fuzzy.cpp src/sensor_derau.cpp)
  target_include_directories(test_inti PRIVATE include)
  target_compile_definitions(test_inti PRIVATE
    TABEL_FUZZY="${CMAKE_CURRENT_SOURCE_DIR}/config/fuzzy_tabel.txt"
    TITIK_UJI="${CMAKE_CURRENT_SOURCE_DIR}/test/fuzzy_titik_uji.txt")
endif()

ament_export_targets(export_lengan_kontroler HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
