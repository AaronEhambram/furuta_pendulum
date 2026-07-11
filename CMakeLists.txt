cmake_minimum_required(VERSION 3.10)
project(furuta_pendulum)

find_package (Threads REQUIRED)
find_package(raylib 3.0 REQUIRED)
find_package(Eigen3 REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD 11)

include_directories(src ${EIGEN3_INCLUDE_DIRS}) 
add_executable(furuta_pendulum src/simulation_main.cpp src/FurutaPendulum.cpp src/Visualizer.cpp src/Controller.cpp) 
target_link_libraries(furuta_pendulum ${CMAKE_THREAD_LIBS_INIT} raylib)