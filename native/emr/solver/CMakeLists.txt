add_library(htmr-emr-qp qp.cpp)
target_include_directories(htmr-emr-qp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(htmr-emr-qp PUBLIC elastiqp)
add_executable(htmr-test-emr-qp test_qp.cpp)
target_link_libraries(htmr-test-emr-qp PRIVATE htmr-emr-qp)
add_test(NAME emr.qp_ffi_semantics COMMAND htmr-test-emr-qp)
add_executable(htmr-emr-qp-replay replay.cpp)
target_link_libraries(htmr-emr-qp-replay PRIVATE htmr-emr-qp)
# Match the upstream macOS JAX-FFI build's contraction policy. This is local to
# ElastiQP; UMR's pinned no-contraction policy is intentionally retained.
if(APPLE)
  target_compile_options(htmr-emr-qp PRIVATE -ffp-contract=on)
  target_compile_options(htmr-test-emr-qp PRIVATE -ffp-contract=on)
endif()
add_test(NAME emr.qp_jax_reference COMMAND ${CMAKE_COMMAND}
 -DREPLAY=$<TARGET_FILE:htmr-emr-qp-replay>
 -DINPUT=${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/qp.txt
 -DEXPECTED=${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/qp-expected.txt
 -DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/qp-observed.txt
 -P ${CMAKE_SOURCE_DIR}/cmake/qp_reference.cmake)
