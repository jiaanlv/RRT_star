cmake_minimum_required(VERSION 3.10)
project(RRTStarCore LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 查找 Eigen3
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})

# 项目自身的头文件
include_directories(${CMAKE_SOURCE_DIR}/include)

add_executable(rrt_star src/main.cpp src/RRT_star.cpp)
target_link_libraries(rrt_star Eigen3::Eigen)