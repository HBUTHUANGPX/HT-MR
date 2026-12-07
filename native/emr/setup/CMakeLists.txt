find_package(OpenSSL REQUIRED COMPONENTS Crypto)
add_library(htmr-emr-sphere-fit STATIC ../geometry/sphere_fit.cpp)
target_include_directories(htmr-emr-sphere-fit PUBLIC ${HTMR_HOI_JSON_INCLUDE} ${PROJECT_SOURCE_DIR}/native ${PROJECT_SOURCE_DIR}/native/emr PRIVATE ${HTMR_HOI_QHULL_INCLUDE_DIR})
target_link_libraries(htmr-emr-sphere-fit PUBLIC Eigen3::Eigen umr-numerics PRIVATE ${HTMR_HOI_QHULL_LIBRARY})
add_library(htmr-emr-setup STATIC common.cpp spheres.cpp floor.cpp capsules.cpp build_hoi.cpp)
target_include_directories(htmr-emr-setup PUBLIC ${HTMR_HOI_HEAD_MUJOCO_ROOT}/include)
target_link_libraries(htmr-emr-setup PUBLIC htmr-emr-sphere-fit htmr-emr-evaluation PRIVATE OpenSSL::Crypto ${HTMR_HOI_HEAD_MUJOCO_LIBRARY})
add_executable(htmr-test-emr-sphere-fit tests/test_sphere_fit.cpp)
target_link_libraries(htmr-test-emr-sphere-fit PRIVATE htmr-emr-sphere-fit)
target_compile_definitions(htmr-test-emr-sphere-fit PRIVATE HTMR_SETUP_FIXTURES="${PROJECT_SOURCE_DIR}/tests/fixtures/emr/setup")
add_test(NAME emr.setup_sphere_fit COMMAND htmr-test-emr-sphere-fit)
foreach(command fit-collision-spheres fit_collision_spheres fit-floor-points fit_floor_points fit-collision-capsules fit_collision_capsules build-hoi-robot build_hoi_robot)
 add_test(NAME emr.setup_${command}_help COMMAND htmr-emr-native setup ${command} --help)
endforeach()
add_executable(htmr-emr-sphere-fit-replay tests/sphere_fit_replay.cpp)
target_link_libraries(htmr-emr-sphere-fit-replay PRIVATE htmr-emr-setup)
add_executable(htmr-test-emr-capsules tests/test_capsules.cpp)
target_link_libraries(htmr-test-emr-capsules PRIVATE htmr-emr-setup)
add_test(NAME emr.setup_capsules COMMAND htmr-test-emr-capsules)
add_executable(htmr-test-emr-build-hoi tests/test_build_hoi.cpp)
target_link_libraries(htmr-test-emr-build-hoi PRIVATE htmr-emr-setup)
add_test(NAME emr.setup_build_hoi_helpers COMMAND htmr-test-emr-build-hoi)
add_executable(htmr-test-emr-rounding tests/test_rounding.cpp)
target_link_libraries(htmr-test-emr-rounding PRIVATE htmr-emr-setup)
add_test(NAME emr.setup_rounding COMMAND htmr-test-emr-rounding)
foreach(command fit-collision-spheres fit-floor-points fit-collision-capsules build-hoi-robot)
 add_test(NAME emr.setup_${command}_missing_value COMMAND htmr-emr-native setup ${command} --robot)
 set_tests_properties(emr.setup_${command}_missing_value PROPERTIES WILL_FAIL TRUE)
endforeach()
if(HTMR_HOI_SVD_PROFILE STREQUAL "oracle-numpy-2.5.5")
 target_compile_definitions(htmr-emr-setup PRIVATE HTMR_SETUP_GESDD=scipy_dgesdd_64_ HTMR_SETUP_ILP64=1)
else()
 target_compile_definitions(htmr-emr-setup PRIVATE HTMR_SETUP_GESDD=scipy_dgesdd_ HTMR_SETUP_ILP64=0)
endif()
target_link_libraries(htmr-emr-setup PRIVATE "${HTMR_HOI_SVD_LIBRARY}")

# Native test drivers; parser controls do not require robot assets.
add_executable(htmr-test-emr-setup-cli-isolation tests/test_cli_isolation.cpp)
target_include_directories(htmr-test-emr-setup-cli-isolation PRIVATE ${HTMR_HOI_JSON_INCLUDE} ${PROJECT_SOURCE_DIR}/native ${PROJECT_SOURCE_DIR}/native/emr)
target_link_libraries(htmr-test-emr-setup-cli-isolation PRIVATE OpenSSL::Crypto)
add_executable(htmr-test-emr-setup-batch4a-parity tests/test_batch4a_parity.cpp)
target_include_directories(htmr-test-emr-setup-batch4a-parity PRIVATE ${HTMR_HOI_JSON_INCLUDE} ${PROJECT_SOURCE_DIR}/native ${PROJECT_SOURCE_DIR}/native/emr)
target_link_libraries(htmr-test-emr-setup-batch4a-parity PRIVATE OpenSSL::Crypto umr-config)
add_test(NAME emr.setup_batch4a_comparator COMMAND htmr-test-emr-setup-batch4a-parity self-check)
set(HTMR_SETUP_TEST_ASSETS "" CACHE PATH "Real robot assets root for isolated setup CLI tests")
set(HTMR_SETUP_TEST_CONFIG_ROOT "${PROJECT_SOURCE_DIR}/configs/emr" CACHE PATH "Source configs copied by setup isolation tests")
add_test(NAME emr.setup_cli_parser_contracts COMMAND htmr-test-emr-setup-cli-isolation
   --native $<TARGET_FILE:htmr-emr-native> --parser-only)
set_tests_properties(emr.setup_cli_parser_contracts PROPERTIES TIMEOUT 30)
if(HTMR_SETUP_TEST_ASSETS)
 add_executable(htmr-test-emr-setup-default-pairs tests/test_default_pairs.cpp)
 target_link_libraries(htmr-test-emr-setup-default-pairs PRIVATE htmr-emr-setup)
 add_test(NAME emr.setup_cli_isolation COMMAND htmr-test-emr-setup-cli-isolation
   --native $<TARGET_FILE:htmr-emr-native>
   --config-root "${HTMR_SETUP_TEST_CONFIG_ROOT}"
   --assets-root "${HTMR_SETUP_TEST_ASSETS}"
   --pair-helper $<TARGET_FILE:htmr-test-emr-setup-default-pairs>)
 set_tests_properties(emr.setup_cli_isolation PROPERTIES TIMEOUT 90)
endif()

# Only completed ORIGINAL reference evidence is accepted. No Python process is
# launched, and no existing native evidence is copied into fresh workspaces.
set(HTMR_SETUP_PARITY_REFERENCE_WORK ""
 CACHE PATH "Frozen independent original setup evidence workspace; empty disables parity integration")
if(HTMR_SETUP_PARITY_REFERENCE_WORK)
 add_test(NAME emr.setup_batch4a_parity COMMAND htmr-test-emr-setup-batch4a-parity check
   --from-work "${HTMR_SETUP_PARITY_REFERENCE_WORK}"
   --native $<TARGET_FILE:htmr-emr-native>
   --report "${CMAKE_CURRENT_BINARY_DIR}/batch4a-comparison.json")
 set_tests_properties(emr.setup_batch4a_parity PROPERTIES TIMEOUT 1000)
endif()

# Remaining setup workflows share the same in-process public dispatcher.
target_sources(htmr-emr-setup PRIVATE fetch_assets.cpp derive_dex5.cpp fit_thumb_map.cpp)
find_package(manifold 3.5.5 EXACT REQUIRED
 PATHS ${HTMR_DEXTEROUS_MANIFOLD_ROOT}/lib/cmake/manifold NO_DEFAULT_PATH)
target_link_libraries(htmr-emr-setup PRIVATE htmr-emr-dexterous-cli manifold::manifold)
foreach(command fetch-assets fetch_assets derive-dex5 derive_dex5 fit-thumb-map fit_thumb_map)
 add_test(NAME emr.setup_${command}_help COMMAND htmr-emr-native setup ${command} --help)
endforeach()
foreach(command fetch-assets derive-dex5 fit-thumb-map)
 add_test(NAME emr.setup_${command}_unknown_option COMMAND htmr-emr-native setup ${command} --not-an-option)
 set_tests_properties(emr.setup_${command}_unknown_option PROPERTIES WILL_FAIL TRUE)
endforeach()
add_test(NAME emr.setup_native_dispatch COMMAND ${CMAKE_COMMAND}
 -DSOURCE_ROOT=${PROJECT_SOURCE_DIR} -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_dispatch.cmake)

set_tests_properties(emr.setup_fetch-assets_help emr.setup_fetch_assets_help
 PROPERTIES PASS_REGULAR_EXPRESSION "--link-from")
set_tests_properties(emr.setup_derive-dex5_help emr.setup_derive_dex5_help
 PROPERTIES PASS_REGULAR_EXPRESSION "--dst")
set_tests_properties(emr.setup_fit-thumb-map_help emr.setup_fit_thumb_map_help
 PROPERTIES PASS_REGULAR_EXPRESSION "--heldout")
target_include_directories(htmr-emr-setup PRIVATE ${HTMR_HOI_QHULL_INCLUDE_DIR})
target_link_libraries(htmr-emr-setup PRIVATE ${HTMR_HOI_QHULL_LIBRARY})
add_executable(htmr-test-emr-derive-dex5 tests/test_derive_dex5.cpp)
target_link_libraries(htmr-test-emr-derive-dex5 PRIVATE htmr-emr-setup)
add_test(NAME emr.setup_derive_dex5_geometry COMMAND htmr-test-emr-derive-dex5)
add_test(NAME emr.setup_derive_dex5_isolation COMMAND htmr-test-emr-derive-dex5 --isolation-only)
add_executable(htmr-test-emr-fetch-assets tests/test_fetch_assets.cpp)
add_test(NAME emr.setup_fetch_assets_offline COMMAND htmr-test-emr-fetch-assets
 $<TARGET_FILE:htmr-emr-native> ${HTMR_SETUP_TEST_ASSETS})
set_tests_properties(emr.setup_fetch_assets_offline PROPERTIES TIMEOUT 60)

target_compile_definitions(htmr-emr-setup PRIVATE HTMR_EMR_SOURCE_ROOT="${PROJECT_SOURCE_DIR}")
if(HTMR_SETUP_TEST_ASSETS)
 foreach(robot sharpa_wave unitree_dex5)
  add_test(NAME emr.setup_thumb_varied_${robot} COMMAND htmr-test-emr-bench-thumb
   --regression "${PROJECT_SOURCE_DIR}/tests/fixtures/emr/dexterous/bench_thumb_varied_${robot}.npz"
   "${HTMR_SETUP_TEST_CONFIG_ROOT}/robots/${robot}.json" "${HTMR_SETUP_TEST_ASSETS}"
   "${CMAKE_CURRENT_BINARY_DIR}/thumb-varied-${robot}.npz")
  set_tests_properties(emr.setup_thumb_varied_${robot} PROPERTIES
   ENVIRONMENT "OPENBLAS_NUM_THREADS=1;OMP_NUM_THREADS=1;MKL_NUM_THREADS=1" TIMEOUT 120)
 endforeach()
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
