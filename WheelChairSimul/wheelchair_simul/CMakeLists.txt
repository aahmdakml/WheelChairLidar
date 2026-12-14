cmake_minimum_required(VERSION 3.10)
project(wheelchair_simul)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds models launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
