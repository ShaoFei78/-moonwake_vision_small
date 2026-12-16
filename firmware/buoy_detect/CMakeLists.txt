# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)

add_compile_options(-fdiagnostics-color=always)
# esp-dl master 用到 IDF 5.5+ 的 MALLOC_CAP_SIMD；S3 无此内存类型，定义为 0
add_compile_options(-DMALLOC_CAP_SIMD=0)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(buoy_detect)
