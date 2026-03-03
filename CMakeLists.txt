cmake_minimum_required(VERSION 2.8.3)
project(project)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  move_base_msgs
  actionlib
)
find_package(move_base REQUIRED)
catkin_package(
  CATKIN_DEPENDS
)

include_directories(${catkin_INCLUDE_DIRS})

link_directories(${catkin_INCLUDE_DIRS})

add_library(${PROJECT_NAME}_map_lib src/map_lib.cpp)

add_executable(${PROJECT_NAME}_navigator src/navigator.cpp)
add_executable(${PROJECT_NAME}_desinfector src/desinfector.cpp)
add_executable(${PROJECT_NAME}_aligation src/aligation.cpp)

target_link_libraries(${PROJECT_NAME}_map_lib
  ${catkin_LIBRARIES}
)
target_link_libraries(${PROJECT_NAME}_navigator
  ${catkin_LIBRARIES}
)
target_link_libraries(${PROJECT_NAME}_desinfector
  ${catkin_LIBRARIES}
  ${PROJECT_NAME}_map_lib
)
target_link_libraries(${PROJECT_NAME}_aligation
  ${catkin_LIBRARIES}
)
