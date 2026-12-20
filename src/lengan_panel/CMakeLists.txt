cmake_minimum_required(VERSION 3.16)
project(lengan_panel)

find_package(ament_cmake REQUIRED)
find_package(gz_gui_vendor REQUIRED)
find_package(gz-gui8 REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)


set(CMAKE_CXX_STANDARD 17)
find_package(Qt5 COMPONENTS Core Quick Qml REQUIRED)
qt5_add_resources(sumber_qrc src/PanelKontrol.qrc)
qt5_wrap_cpp(sumber_moc src/PanelKontrol.hh)

# Plugin GUI: hanya menerbitkan perintah ke /panel/perintah dan menampilkan /panel/status (semua logika di runner)
add_library(PanelKontrol SHARED src/PanelKontrol.cc ${sumber_moc} ${sumber_qrc})
target_link_libraries(PanelKontrol
  gz-gui8::gz-gui8 gz-transport13::core gz-msgs10::gz-msgs10 gz-plugin2::register
  Qt5::Core Qt5::Quick Qt5::Qml)
install(TARGETS PanelKontrol LIBRARY DESTINATION lib/${PROJECT_NAME})
install(FILES config/panel_saja.config DESTINATION share/${PROJECT_NAME}/config)
ament_package()
