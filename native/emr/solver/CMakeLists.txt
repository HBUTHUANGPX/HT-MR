add_library(htmr-emr-qp qp.cpp)
# FAST is a separate translation unit: neither its ISA nor contraction flags
# may reach the default QP/assembly/engine targets. Runtime opt-in is --fast.
set(_htmr_fast_supported OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$" AND CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang)$")
  set(_htmr_fast_supported ON)
endif()
option(HTMR_EMR_FAST_BACKEND "Build isolated opt-in AVX2/FMA FAST backend" ${_htmr_fast_supported})
if(HTMR_EMR_FAST_BACKEND)
  if(NOT _htmr_fast_supported)
    message(FATAL_ERROR "HTMR_EMR_FAST_BACKEND requires GNU/Clang on x86-64")
  endif()
  add_library(htmr-emr-fast-backend STATIC fast_backend.cpp)
  set_target_properties(htmr-emr-fast-backend PROPERTIES
    POSITION_INDEPENDENT_CODE ON UNITY_BUILD OFF DISABLE_PRECOMPILE_HEADERS ON
    INTERPROCEDURAL_OPTIMIZATION FALSE)
  target_link_libraries(htmr-emr-fast-backend PRIVATE Eigen3::Eigen)
  target_include_directories(htmr-emr-fast-backend PRIVATE "${PROJECT_SOURCE_DIR}/native/third_party/elastiqp/include" "${PROJECT_SOURCE_DIR}/native" "${PROJECT_SOURCE_DIR}/native/emr")
  target_compile_options(htmr-emr-fast-backend PRIVATE -O3 -mavx2 -mfma -ffp-contract=fast -fno-lto)
  find_package(Threads REQUIRED)
  add_executable(htmr-test-emr-fast-backend tests/test_fast_backend.cpp)
  target_link_libraries(htmr-test-emr-fast-backend PRIVATE htmr-emr-fast-backend Threads::Threads)
  add_test(NAME emr.fast_backend COMMAND htmr-test-emr-fast-backend)
  set_tests_properties(emr.fast_backend PROPERTIES SKIP_RETURN_CODE 77 LABELS "fast")
endif()
target_include_directories(htmr-emr-qp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${PROJECT_SOURCE_DIR}/native ${PROJECT_SOURCE_DIR}/native/emr)
target_link_libraries(htmr-emr-qp PUBLIC elastiqp)
add_executable(htmr-test-emr-qp tests/test_qp.cpp)
target_link_libraries(htmr-test-emr-qp PRIVATE htmr-emr-qp)
add_test(NAME emr.qp_ffi_semantics COMMAND htmr-test-emr-qp)
add_executable(htmr-emr-qp-replay tests/replay.cpp)
target_link_libraries(htmr-emr-qp-replay PRIVATE htmr-emr-qp)
# Match the upstream macOS JAX-FFI build's contraction policy. This is local to
# ElastiQP; UMR's pinned no-contraction policy is intentionally retained.
if(APPLE)
  target_compile_options(htmr-emr-qp PRIVATE -ffp-contract=on)
  target_compile_options(htmr-test-emr-qp PRIVATE -ffp-contract=on)
endif()
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  add_test(NAME emr.qp_jax_reference COMMAND ${CMAKE_COMMAND}
   -DREPLAY=$<TARGET_FILE:htmr-emr-qp-replay>
   -DINPUT=${PROJECT_SOURCE_DIR}/tests/fixtures/emr/core/qp.txt
   -DEXPECTED=${PROJECT_SOURCE_DIR}/tests/fixtures/emr/core/qp-expected.txt
   -DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/qp-observed.txt
   -P ${CMAKE_SOURCE_DIR}/cmake/qp_reference.cmake)
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  add_test(NAME emr.qp_jax_linux_reference COMMAND ${CMAKE_COMMAND}
    -DREPLAY=$<TARGET_FILE:htmr-emr-qp-replay>
    -DINPUT=${PROJECT_SOURCE_DIR}/tests/fixtures/emr/core/qp.txt
    -DEXPECTED=${PROJECT_SOURCE_DIR}/tests/fixtures/emr/core/linux-x86_64/qp-expected.txt
    -DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/qp-linux-observed.txt
    -P ${CMAKE_SOURCE_DIR}/cmake/qp_reference.cmake)
endif()
# Frozen real Sharpa first-frame QP, fed directly to the backend (no row assembly).
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  add_test(NAME emr.qp_identical_hand_jax_reference COMMAND ${CMAKE_COMMAND}
    -DREPLAY=$<TARGET_FILE:htmr-emr-qp-replay>
    -DINPUT=${PROJECT_SOURCE_DIR}/tests/fixtures/emr/solver/hand-qp.txt
    -DEXPECTED=${PROJECT_SOURCE_DIR}/tests/fixtures/emr/solver/hand-expected.txt
    -DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/hand-observed.txt
    -P ${CMAKE_SOURCE_DIR}/cmake/qp_reference.cmake)
endif()

# Explicit, solver-only profile for the Linux x86-64 ElastiQP 0.2.1 wheel.
# UMR and all public Eigen types continue to use the project's Eigen 3.4.0.
set(HTMR_EMR_QP_EIGEN334_ROOT "" CACHE PATH "Eigen 3.3.4 include root for isolated Linux JAX-wheel QP profile")
if(HTMR_EMR_QP_EIGEN334_ROOT)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$" OR NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    message(FATAL_ERROR "The Eigen 3.3.4 QP wheel profile is validated only for GNU/Linux x86-64")
  endif()
  file(READ "${HTMR_EMR_QP_EIGEN334_ROOT}/Eigen/src/Core/util/Macros.h" _qp_eigen_macros)
  foreach(pair "WORLD;3" "MAJOR;3" "MINOR;4")
    list(GET pair 0 part)
    list(GET pair 1 version)
    if(NOT _qp_eigen_macros MATCHES "#define EIGEN_${part}_VERSION ${version}([^0-9]|$)")
      message(FATAL_ERROR "QP profile requires exactly Eigen 3.3.4")
    endif()
  endforeach()
  add_library(htmr-emr-qp-eigen334 OBJECT profile_eigen334.cpp)
  set_target_properties(htmr-emr-qp-eigen334 PROPERTIES CXX_STANDARD 17 POSITION_INDEPENDENT_CODE ON)
  target_include_directories(htmr-emr-qp-eigen334 SYSTEM PRIVATE "${HTMR_EMR_QP_EIGEN334_ROOT}")
  target_include_directories(htmr-emr-qp-eigen334 PRIVATE "${PROJECT_SOURCE_DIR}/native/third_party/elastiqp/include" "${PROJECT_SOURCE_DIR}/native" "${PROJECT_SOURCE_DIR}/native/emr")
  target_compile_options(htmr-emr-qp-eigen334 PRIVATE -ffp-contract=off -fno-fast-math -march=x86-64 -mtune=generic)
  target_compile_definitions(htmr-emr-qp PRIVATE HTMR_EMR_QP_EIGEN334_PROFILE=1)
  target_sources(htmr-emr-qp PRIVATE $<TARGET_OBJECTS:htmr-emr-qp-eigen334>)
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  add_executable(htmr-test-emr-qp-hand-profile tests/test_hand_profile.cpp)
  target_link_libraries(htmr-test-emr-qp-hand-profile PRIVATE htmr-emr-qp)
  add_test(NAME emr.qp_hand_full_ffi_reference COMMAND htmr-test-emr-qp-hand-profile
    ${PROJECT_SOURCE_DIR}/tests/fixtures/emr/solver/hand-qp.txt
    ${PROJECT_SOURCE_DIR}/tests/fixtures/emr/solver/hand-full-expected.txt)
endif()

# Optional frozen real G1 convergence QPs. The offline oracle artifact lives
# outside the checkout; execution of this strict native test needs no Python.
set(HTMR_EMR_QP_G1_FIXTURE "" CACHE FILEPATH "Original G1 44-QP cold/zero/accepted-warm FFI fixture")
if(HTMR_EMR_QP_G1_FIXTURE)
  add_executable(htmr-test-emr-qp-g1-profile tests/test_g1_profile.cpp)
  target_link_libraries(htmr-test-emr-qp-g1-profile PRIVATE htmr-emr-qp)
  add_test(NAME emr.qp_g1_full_ffi_reference COMMAND htmr-test-emr-qp-g1-profile "${HTMR_EMR_QP_G1_FIXTURE}")
endif()

get_property(_htmr_mod_targets DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} PROPERTY BUILDSYSTEM_TARGETS)
foreach(_htmr_tgt IN LISTS _htmr_mod_targets)
  get_target_property(_htmr_type ${_htmr_tgt} TYPE)
  if(_htmr_type STREQUAL "EXECUTABLE")
    target_include_directories(${_htmr_tgt} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/tests)
  endif()
endforeach()
unset(_htmr_mod_targets)
unset(_htmr_tgt)
unset(_htmr_type)
