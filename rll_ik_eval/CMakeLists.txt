cmake_minimum_required(VERSION 2.8.3)
project(rll_ik_eval)

find_package(catkin REQUIRED COMPONENTS
  eigen_conversions
  rll_kinematics
  rll_move
  rll_move_client
)

find_package(benchmark REQUIRED)

catkin_package(CATKIN_DEPENDS rll_move)

include_directories(SYSTEM ${BENCHMARK_INCLUDE_DIR} ${catkin_INCLUDE_DIRS})
include_directories(include)

add_executable(rll_ik_performance_eval src/performance.cpp)
target_link_libraries(rll_ik_performance_eval ${catkin_LIBRARIES})
add_executable(rll_ik_performance_eval_google src/performance_google.cpp)
target_link_libraries(rll_ik_performance_eval_google ${catkin_LIBRARIES} benchmark::benchmark)

add_executable(rll_ik_plot_datagen src/plot_data_generation.cpp)
target_link_libraries(rll_ik_plot_datagen ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS scripts/plot_ns.py scripts/plot_eef_vel.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(TARGETS rll_ik_performance_eval rll_ik_performance_eval_google rll_ik_plot_datagen
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
