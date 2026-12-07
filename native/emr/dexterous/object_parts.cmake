# Included by the owning dexterous CMake after the dependency targets exist.
# Intentionally separate so a worker never overwrites the shared CMakeLists.
foreach(pair IN ITEMS
    "HTMR_DEXTEROUS_NUMPY_LIBRARY|ad494a874a8241624183202c0313c67605d648c3b3d6807d899bd6b350347472"
    "HTMR_DEXTEROUS_QHULL_LIBRARY|278bf5e6c3496513b35f46b304cd1bc41a97e6bdd2de34ea8716cb972f9109ce"
    "HTMR_RUNTIME_COACD_LIBRARY|46b24d42a86e17f1ab68971a57464a8204b3d2bc3337668dc446892c6e41e6b4")
  string(REPLACE "|" ";" fields "${pair}")
  list(GET fields 0 variable)
  list(GET fields 1 expected)
  if(NOT EXISTS "${${variable}}")
    message(FATAL_ERROR "object parts requires pinned ${variable}")
  endif()
  file(SHA256 "${${variable}}" actual)
  if(NOT actual STREQUAL expected)
    message(FATAL_ERROR "object parts ${variable} SHA256 mismatch: ${actual}")
  endif()
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${${variable}}")
endforeach()
if(NOT TARGET umr-coacd OR NOT TARGET htmr-emr-dexterous-hand-model)
  message(FATAL_ERROR "object parts requires umr-coacd and htmr-emr-dexterous-hand-model")
endif()
add_library(htmr-emr-dexterous-object-parts ${CMAKE_CURRENT_LIST_DIR}/object_parts.cpp)
target_compile_features(htmr-emr-dexterous-object-parts PUBLIC cxx_std_20)
target_compile_options(htmr-emr-dexterous-object-parts PRIVATE -ffp-contract=off -fno-fast-math)
target_include_directories(htmr-emr-dexterous-object-parts PUBLIC ${CMAKE_CURRENT_LIST_DIR}
  PRIVATE ${HTMR_DEXTEROUS_QHULL_INCLUDE})
target_link_libraries(htmr-emr-dexterous-object-parts PUBLIC htmr-emr-dexterous-hand-model umr-coacd
  PRIVATE ${HTMR_DEXTEROUS_QHULL_LIBRARY} ${HTMR_DEXTEROUS_NUMPY_LIBRARY})
add_executable(htmr-test-emr-object-parts ${CMAKE_CURRENT_LIST_DIR}/tests/test_object_parts.cpp)
target_link_libraries(htmr-test-emr-object-parts PRIVATE htmr-emr-dexterous-object-parts)
target_compile_options(htmr-test-emr-object-parts PRIVATE -UNDEBUG -ffp-contract=off -fno-fast-math)
set(HTMR_DEXTEROUS_OBJECT_PARTS_REFERENCE "${PROJECT_SOURCE_DIR}/tests/fixtures/emr/dexterous/object-parts/original-v1.bin"
  CACHE FILEPATH "Unchanged original object-parts and native CoACD fixture")
add_test(NAME emr.dexterous_object_parts_byte_exact_reference COMMAND htmr-test-emr-object-parts
  ${HTMR_DEXTEROUS_OBJECT_PARTS_REFERENCE})
set_tests_properties(emr.dexterous_object_parts_byte_exact_reference PROPERTIES LABELS "exact;acceptance;object-parts")
get_filename_component(_hand_parts_reference_dir "${HTMR_DEXTEROUS_OBJECT_PARTS_REFERENCE}" DIRECTORY)
add_test(NAME emr.dexterous_object_parts_convex_byte_exact_reference COMMAND htmr-test-emr-object-parts
  ${_hand_parts_reference_dir}/original-v2.bin)
set_tests_properties(emr.dexterous_object_parts_convex_byte_exact_reference PROPERTIES LABELS "exact;acceptance;object-parts")
