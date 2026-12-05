cmake_minimum_required(VERSION 3.22)
# Transitional test-only allowlist: the 21 pre-existing oracle helpers are
# retained by explicit migration policy. New Python sources remain forbidden.
file(STRINGS "${ROOT}/cmake/python_test_helpers.txt" allowed)
file(GLOB_RECURSE files RELATIVE "${ROOT}" LIST_DIRECTORIES false
  "${ROOT}/*.py" "${ROOT}/*.pyi" "${ROOT}/*.pyc" "${ROOT}/*.ipynb")
foreach(path IN LISTS files)
  set(source "${path}")
  if(path MATCHES "^(.*)/__pycache__/([^/]+)\\.[^.]+\\.pyc$")
    set(source "${CMAKE_MATCH_1}/${CMAKE_MATCH_2}.py")
  endif()
  if(NOT source IN_LIST allowed)
    message(FATAL_ERROR "Unapproved Python artifact in native repository: ${path}")
  endif()
endforeach()
message(STATUS "No new Python artifacts; existing test-only helpers retained")
