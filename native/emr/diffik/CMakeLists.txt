add_library(htmr-emr-diffik step.cpp assembly.cpp)
target_include_directories(htmr-emr-diffik PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(htmr-emr-diffik PUBLIC htmr-emr-qp)
option(HTMR_EMR_XLA_AVX_GEMM "Use verified JAX 0.9.1 Linux AVX Eigen 3.4.0 Gram arithmetic" OFF)
if(HTMR_EMR_XLA_AVX_GEMM)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
    message(FATAL_ERROR "HTMR_EMR_XLA_AVX_GEMM requires the verified Linux x86_64 profile")
  endif()
  target_sources(htmr-emr-diffik PRIVATE xla_gram.cpp)
  set_source_files_properties(xla_gram.cpp PROPERTIES COMPILE_OPTIONS "-mavx;-mno-avx2;-mno-avx512f;-mno-fma;-ffp-contract=off;-fno-fast-math")
  target_compile_definitions(htmr-emr-diffik PRIVATE HTMR_EMR_XLA_AVX_GEMM=1)
endif()
add_executable(htmr-test-emr-step test_step.cpp)
target_link_libraries(htmr-test-emr-step PRIVATE htmr-emr-diffik)
add_test(NAME emr.diffik_state_machine COMMAND htmr-test-emr-step)
add_executable(htmr-test-emr-assembly test_assembly.cpp)
target_link_libraries(htmr-test-emr-assembly PRIVATE htmr-emr-diffik)
add_test(NAME emr.qp_assembly COMMAND htmr-test-emr-assembly)
add_executable(htmr-emr-assembly-replay assembly_replay.cpp)
target_link_libraries(htmr-emr-assembly-replay PRIVATE htmr-emr-diffik)
add_executable(htmr-emr-integrate-replay integrate_replay.cpp)
target_link_libraries(htmr-emr-integrate-replay PRIVATE htmr-emr-diffik)
add_executable(htmr-test-emr-integrate-reference test_integrate_reference.cpp)
target_link_libraries(htmr-test-emr-integrate-reference PRIVATE htmr-emr-diffik)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  add_test(NAME emr.integration_linux_exact_reference COMMAND htmr-test-emr-integrate-reference ${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/linux-x86_64/integrate.bin)
endif()
add_executable(htmr-test-emr-gram-reference test_gram_reference.cpp)
add_executable(htmr-test-emr-vector-reference test_vector_reference.cpp)
add_executable(htmr-test-emr-cost-reference test_cost_reference.cpp)
target_link_libraries(htmr-test-emr-cost-reference PRIVATE htmr-emr-diffik)
target_link_libraries(htmr-test-emr-vector-reference PRIVATE htmr-emr-diffik)
target_link_libraries(htmr-test-emr-gram-reference PRIVATE htmr-emr-diffik)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  add_test(NAME emr.qp_cost_linux_exact_reference COMMAND htmr-test-emr-cost-reference ${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/linux-x86_64/assembly-cost.bin)
  add_test(NAME emr.qp_weighted_vector_linux_exact_reference COMMAND htmr-test-emr-vector-reference ${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/linux-x86_64/assembly-weighted-vector.bin weighted)
  add_test(NAME emr.qp_vector_linux_exact_reference COMMAND htmr-test-emr-vector-reference ${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/linux-x86_64/assembly-vector.bin)
  add_test(NAME emr.qp_gram_linux_exact_reference COMMAND htmr-test-emr-gram-reference ${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/linux-x86_64/assembly-gram.bin)
  set_tests_properties(emr.qp_gram_linux_exact_reference PROPERTIES ENVIRONMENT "PJRT_NPROC=32")
endif()

# Original DiffIKSolver._qp goldens, including compiler-unroll and tail boundaries.
# Native-only, bitwise comparisons; enabled only for the explicit XLA profile.
if(HTMR_EMR_XLA_AVX_GEMM)
  add_executable(htmr-test-emr-small-assembly-reference fixtures/small-kernels/replay.cpp)
  target_link_libraries(htmr-test-emr-small-assembly-reference PRIVATE htmr-emr-diffik)
  foreach(suffix "" "-fresh" "-broad" "-narrow" "-edge")
    add_test(NAME emr.qp_small_original${suffix}_exact_reference
      COMMAND htmr-test-emr-small-assembly-reference
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/small-kernels/original-qp${suffix}.bin)
  endforeach()
  add_test(NAME emr.qp_short_weighted_vector_exact_reference
    COMMAND htmr-test-emr-vector-reference
    ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/small-kernels/w-weighted-vector.bin weighted)
endif()

add_executable(htmr-test-emr-integration-context-reference test_integration_context_reference.cpp)
target_link_libraries(htmr-test-emr-integration-context-reference PRIVATE htmr-emr-diffik htmr-emr-kinematics)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  add_test(NAME emr.integration_context_linux_exact_reference
    COMMAND htmr-test-emr-integration-context-reference
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/whole-init/integration.bin
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/whole-init/root-transform.bin
      ${CMAKE_CURRENT_SOURCE_DIR}/../kinematics/fixtures)
  add_executable(htmr-test-emr-scan-integration-reference test_scan_integration_reference.cpp)
  target_link_libraries(htmr-test-emr-scan-integration-reference PRIVATE htmr-emr-diffik)
  add_test(NAME emr.scan_integration_linux_exact_reference COMMAND htmr-test-emr-scan-integration-reference
    ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/whole-scan/integration.bin)
endif()
