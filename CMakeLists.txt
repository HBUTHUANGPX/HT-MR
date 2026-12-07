cmake_minimum_required(VERSION 3.22)
project(ht_mr VERSION 3.1.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-ffp-contract=off -fno-fast-math)
enable_testing()

option(HTMR_ENABLE_UMR "Build native UMR mesh/correspondence retargeting and Viser components" ON)
option(HTMR_ENABLE_EMR "Build native EMR locomotion, dexterous, and HOI components" ON)
option(HTMR_ENABLE_SPARK "Build native SPARK kinodynamic retargeting components" ON)

find_package(Eigen3 QUIET NO_MODULE)
add_subdirectory(native)

add_test(NAME repository.no_python
  COMMAND ${CMAKE_COMMAND} -DROOT=${CMAKE_SOURCE_DIR} -P ${CMAKE_SOURCE_DIR}/cmake/no_python.cmake)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_test(NAME deployment.trace_audit COMMAND bash
    ${CMAKE_SOURCE_DIR}/native/packaging/test_trace_audit.sh
    ${CMAKE_SOURCE_DIR}/native/packaging/audit_trace.sh)
endif()

# Native tests must execute their assertions in Release builds too.
function(htmr_enable_test_assertions directory)
  get_property(targets DIRECTORY ${directory} PROPERTY BUILDSYSTEM_TARGETS)
  foreach(target IN LISTS targets)
    if(target MATCHES "test")
      target_compile_options(${target} PRIVATE -UNDEBUG)
    endif()
  endforeach()
  get_property(children DIRECTORY ${directory} PROPERTY SUBDIRECTORIES)
  foreach(child IN LISTS children)
    htmr_enable_test_assertions(${child})
  endforeach()
endfunction()
htmr_enable_test_assertions(${CMAKE_CURRENT_SOURCE_DIR})

include(native/packaging/finalize_runtime.cmake)
