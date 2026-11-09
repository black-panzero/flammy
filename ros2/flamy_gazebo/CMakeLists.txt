cmake_minimum_required(VERSION 3.8)
project(flamy_gazebo)
find_package(ament_cmake REQUIRED)
# worlds/ is a symlink to robots/flamy/gazebo
install(DIRECTORY worlds/ DESTINATION share/${PROJECT_NAME}/worlds)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
