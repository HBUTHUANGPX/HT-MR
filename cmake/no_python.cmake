cmake_minimum_required(VERSION 3.22)
file(GLOB_RECURSE files RELATIVE "${ROOT}" LIST_DIRECTORIES true
  "${ROOT}/*.py" "${ROOT}/*.pyi" "${ROOT}/*.pyc" "${ROOT}/*.ipynb" "${ROOT}/__pycache__")
foreach(path IN LISTS files)
  if(NOT path MATCHES "^\\.git/" AND (path MATCHES "\\.(py|pyi|pyc|ipynb)$" OR path MATCHES "(^|/)__pycache__$"))
    message(FATAL_ERROR "Python artifact in native repository: ${path}")
  endif()
endforeach()
message(STATUS "Native repository contains no Python artifacts")
