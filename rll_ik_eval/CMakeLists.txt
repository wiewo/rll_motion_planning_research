cmake_minimum_required(VERSION 2.8.3)
project(rll_ik_eval)

find_package(catkin REQUIRED COMPONENTS
  rll_kinematics
  rll_move
  rll_move_client
)

catkin_package()

include_directories(SYSTEM ${catkin_INCLUDE_DIRS})

add_executable(rll_ik_performance_eval src/performance.cpp)
target_link_libraries(rll_ik_performance_eval ${catkin_LIBRARIES})

install(TARGETS rll_ik_performance_eval
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
