include_guard(GLOBAL)
if(NOT TARGET umr-pipeline)
  return()
endif()
add_executable(umr-test-full-qpos-reference "${CMAKE_CURRENT_LIST_DIR}/full_qpos_reference.cpp")
target_link_libraries(umr-test-full-qpos-reference PRIVATE umr-storage)
set(UMR_SOMA4644_REGRESSION_CASE "" CACHE PATH "Immutable original SOMA4644 full-solver case directory")
set(UMR_SOMA4644_REFERENCE_ROOT "" CACHE PATH "Original UMR root with robot assets")
if(UMR_SOMA4644_REGRESSION_CASE)
  if(NOT IS_DIRECTORY "${UMR_SOMA4644_REFERENCE_ROOT}")
    message(FATAL_ERROR "SOMA4644 regression requires the original reference root")
  endif()
  set(_soma_output "${CMAKE_CURRENT_BINARY_DIR}/soma4644-regression/result.npz")
  add_test(NAME umr.soma4644_raw_production COMMAND "${CMAKE_COMMAND}"
    "-DCASE=${UMR_SOMA4644_REGRESSION_CASE}"
    "-DROOT=${UMR_SOMA4644_REFERENCE_ROOT}"
    "-DBINARY=$<TARGET_FILE:umr-native>"
    "-DOUTPUT=${_soma_output}"
    "-DPINS=${CMAKE_CURRENT_LIST_DIR}/../../../tests/fixtures/umr/soma4644/provenance.json"
    -P "${CMAKE_CURRENT_LIST_DIR}/run_full_qpos_reference.cmake")
  add_test(NAME umr.soma4644_qpos_exact_reference COMMAND umr-test-full-qpos-reference
    "${UMR_SOMA4644_REGRESSION_CASE}/reference.npz" "${_soma_output}" 4644 36)
  set_tests_properties(umr.soma4644_raw_production PROPERTIES
    FIXTURES_SETUP soma4644_regression TIMEOUT 600)
  set_tests_properties(umr.soma4644_qpos_exact_reference PROPERTIES
    FIXTURES_REQUIRED soma4644_regression)
  set_tests_properties(umr.soma4644_raw_production umr.soma4644_qpos_exact_reference PROPERTIES
    ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16;OPENBLAS_NUM_THREADS=16"
    PROCESSORS 16 RUN_SERIAL TRUE LABELS "umr;real-long;raw-input;exact;regression")
endif()
