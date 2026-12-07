cmake_minimum_required(VERSION 3.22)
project(umr_native LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-ffp-contract=off -fno-fast-math)
enable_testing()

include(aten_runtime.cmake)
include(../packaging/runtime.cmake)

include(cmake/core_and_numerics.cmake)
include(cmake/body_and_mesh.cmake)
include(cmake/pipelines_and_viser.cmake)
