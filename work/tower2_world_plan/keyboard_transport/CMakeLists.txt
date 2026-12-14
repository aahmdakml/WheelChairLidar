cmake_minimum_required(VERSION 3.22)
project(tower2_keyboard_transport LANGUAGES CXX)

find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)

add_executable(keyboard_transport keyboard_transport.cc)
target_compile_features(keyboard_transport PRIVATE cxx_std_17)
target_link_libraries(keyboard_transport PRIVATE gz-transport::core gz-msgs::core)
