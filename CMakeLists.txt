cmake_minimum_required(VERSION 2.8)

project(WORKFORSIN)

# 找 OpenCV
find_package(OpenCV REQUIRED)

# 自动收集 src 目录下所有 cpp
file(GLOB SOURCES "src/*.cpp")

# 生成可执行文件
add_executable(main src/main.cpp)
target_link_libraries(main ${OpenCV_LIBS})

target_include_directories(main
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
)