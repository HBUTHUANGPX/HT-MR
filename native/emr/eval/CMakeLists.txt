add_library(htmr-emr-evaluation STATIC robot_model.cpp locomotion.cpp locomotion_cli.cpp
  compare_dexterous.cpp certified_geometry.cpp hoi_reports.cpp hoi_io.cpp hoi_cli.cpp hoi_geometry.cpp hoi_metrics.cpp hoi_humoto_input.cpp)
target_include_directories(htmr-emr-evaluation PUBLIC ${HTMR_HOI_JSON_INCLUDE}
  PRIVATE ${HTMR_HOI_HEAD_MUJOCO_ROOT}/include ${HTMR_HOI_QHULL_INCLUDE_DIR})
target_link_libraries(htmr-emr-evaluation PUBLIC htmr-emr-dexterous-cli
  htmr-emr-hoi-head-evaluator htmr-emr-hoi-robot-composition htmr-emr-locomotion-cli
  PRIVATE ${HTMR_HOI_HEAD_MUJOCO_LIBRARY} ${HTMR_HOI_QHULL_LIBRARY})
target_compile_options(htmr-emr-evaluation PRIVATE -ffp-contract=off -fno-fast-math -Wall -Wextra)
foreach(command locomotion compare-dexterous compare_dexterous_runs)
  add_test(NAME emr.eval_${command}_help COMMAND htmr-emr-native eval ${command} --help)
endforeach()
add_test(NAME emr.certified_geometry_help COMMAND htmr-emr-native tools check-certified-geometry --help)
add_executable(htmr-test-emr-eval-locomotion tests/test_locomotion.cpp)
target_link_libraries(htmr-test-emr-eval-locomotion PRIVATE htmr-emr-evaluation)
add_test(NAME emr.eval_locomotion_metrics COMMAND htmr-test-emr-eval-locomotion)
add_executable(htmr-test-emr-eval-compare tests/test_compare_dexterous.cpp)
target_link_libraries(htmr-test-emr-eval-compare PRIVATE htmr-emr-evaluation)
target_include_directories(htmr-test-emr-eval-compare PRIVATE ${HTMR_HOI_QHULL_INCLUDE_DIR})
add_test(NAME emr.eval_compare_dexterous_kernels COMMAND htmr-test-emr-eval-compare
  ${PROJECT_SOURCE_DIR}/tests/fixtures/emr/dexterous/selection_hand.urdf
  ${PROJECT_SOURCE_DIR}/tests/fixtures/emr/dexterous/hand-metrics/robot.urdf)
add_executable(htmr-test-emr-certified-geometry tests/test_certified_geometry.cpp)
target_link_libraries(htmr-test-emr-certified-geometry PRIVATE htmr-emr-evaluation)
add_test(NAME emr.certified_geometry_kernels COMMAND htmr-test-emr-certified-geometry)
add_test(NAME emr.eval_parity_comparator COMMAND htmr-test-emr-batch2a-parity self-test)
add_executable(htmr-test-emr-eval-robot-model tests/test_robot_model.cpp)
target_link_libraries(htmr-test-emr-eval-robot-model PRIVATE htmr-emr-evaluation)
set(HTMR_EMR_EVAL_ROBOT_ORACLES "" CACHE STRING "Semicolon-separated original MuJoCo robot trajectory oracle files")
if(HTMR_EMR_EVAL_ROBOT_ORACLES)
  add_test(NAME emr.eval_robot_model_reference COMMAND htmr-test-emr-eval-robot-model ${HTMR_EMR_EVAL_ROBOT_ORACLES})
endif()
set(HTMR_EMR_EVAL_PARITY_ORACLE_ROOT "" CACHE PATH "Prepared Step2A CLI oracle workspace with cpp-reference-manifest.json")
if(HTMR_EMR_EVAL_PARITY_ORACLE_ROOT)
  add_test(NAME emr.eval_cli_parity COMMAND htmr-test-emr-batch2a-parity verify-native
    --base ${HTMR_EMR_EVAL_PARITY_ORACLE_ROOT} --binary $<TARGET_FILE:htmr-emr-native>)
  set_tests_properties(emr.eval_cli_parity PROPERTIES TIMEOUT 600 RUN_SERIAL TRUE)
endif()
set_tests_properties(emr.eval_locomotion_metrics emr.eval_compare_dexterous_kernels
  emr.certified_geometry_kernels PROPERTIES ENVIRONMENT "OMP_NUM_THREADS=1;MKL_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1")

target_compile_definitions(htmr-emr-evaluation PRIVATE HTMR_EMR_SOURCE_ROOT="${PROJECT_SOURCE_DIR}")
if(HTMR_HOI_GRAB_INPUT_FIXTURE)
  add_test(NAME emr.certified_geometry_uncached_cli COMMAND htmr-test-emr-certified-geometry ${HTMR_HOI_GRAB_INPUT_FIXTURE})
  set_tests_properties(emr.certified_geometry_uncached_cli PROPERTIES TIMEOUT 180
    ENVIRONMENT "OMP_NUM_THREADS=1;MKL_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1")
endif()

add_executable(htmr-test-emr-hoi-reports tests/test_hoi_reports.cpp)
target_link_libraries(htmr-test-emr-hoi-reports PRIVATE htmr-emr-evaluation)
add_test(NAME emr.eval_hoi_reports COMMAND htmr-test-emr-hoi-reports ${PROJECT_SOURCE_DIR}/configs/emr/benchmarks/hoi_metrics.json)
add_test(NAME emr.eval_hoi_cli COMMAND htmr-test-emr-hoi-cli $<TARGET_FILE:htmr-emr-native>)
add_executable(htmr-test-emr-hoi-io tests/test_hoi_io.cpp)
target_link_libraries(htmr-test-emr-hoi-io PRIVATE htmr-emr-evaluation htmr-emr-hoi-result)
add_test(NAME emr.eval_hoi_io COMMAND htmr-test-emr-hoi-io)
add_executable(htmr-test-emr-hoi-geometry tests/test_hoi_geometry.cpp)
target_link_libraries(htmr-test-emr-hoi-geometry PRIVATE htmr-emr-evaluation)
add_test(NAME emr.eval_hoi_geometry COMMAND htmr-test-emr-hoi-geometry)
set(HTMR_EMR_HOI_GEOMETRY_ORACLE "" CACHE FILEPATH "Original HOI hull and SDF oracle")
if(HTMR_EMR_HOI_GEOMETRY_ORACLE)
  add_test(NAME emr.eval_hoi_geometry_reference COMMAND htmr-test-emr-hoi-geometry ${HTMR_EMR_HOI_GEOMETRY_ORACLE})
endif()
add_test(NAME emr.eval_hoi_parity_comparator COMMAND htmr-test-emr-batch2b-parity self-test)
set(HTMR_EMR_HOI_PARITY_ORACLE_ROOT "" CACHE PATH "Prepared Step2B CLI oracle workspace")
if(HTMR_EMR_HOI_PARITY_ORACLE_ROOT)
  add_test(NAME emr.eval_hoi_cli_parity COMMAND htmr-test-emr-batch2b-parity verify-native
    --base ${HTMR_EMR_HOI_PARITY_ORACLE_ROOT} --binary $<TARGET_FILE:htmr-emr-native>)
  set_tests_properties(emr.eval_hoi_cli_parity PROPERTIES TIMEOUT 1860 RUN_SERIAL TRUE)
endif()
set_tests_properties(emr.eval_hoi_geometry emr.eval_hoi_io emr.eval_hoi_reports
 PROPERTIES ENVIRONMENT "OMP_NUM_THREADS=1;MKL_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1")
add_executable(htmr-test-emr-hoi-metrics tests/test_hoi_metrics.cpp)
target_link_libraries(htmr-test-emr-hoi-metrics PRIVATE htmr-emr-evaluation)
add_test(NAME emr.eval_hoi_metrics COMMAND htmr-test-emr-hoi-metrics)
set_tests_properties(emr.eval_hoi_metrics PROPERTIES ENVIRONMENT "OMP_NUM_THREADS=1;MKL_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1")

add_executable(htmr-test-emr-hoi-humoto tests/test_hoi_humoto_input.cpp)
target_link_libraries(htmr-test-emr-hoi-humoto PRIVATE htmr-emr-evaluation)
set(HTMR_EMR_HOI_HUMOTO_ORACLES "" CACHE STRING "Semicolon-separated converted HUMOTO input reference oracle files")
set(_htmr_humoto_oracle_index 0)
foreach(_htmr_humoto_oracle IN LISTS HTMR_EMR_HOI_HUMOTO_ORACLES)
  math(EXPR _htmr_humoto_oracle_index "${_htmr_humoto_oracle_index} + 1")
  set(_htmr_humoto_test "emr.eval_hoi_humoto_reference_${_htmr_humoto_oracle_index}")
  add_test(NAME ${_htmr_humoto_test} COMMAND htmr-test-emr-hoi-humoto "${_htmr_humoto_oracle}")
  set_tests_properties(${_htmr_humoto_test} PROPERTIES TIMEOUT 600 RUN_SERIAL TRUE
    ENVIRONMENT "OMP_NUM_THREADS=1;MKL_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1")
endforeach()
unset(_htmr_humoto_test)
unset(_htmr_humoto_oracle_index)

# Step6A: validation programs contain no interpreter launcher. Original oracle
# values are external, independently generated and SHA256-verified on import.
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
foreach(_pair IN ITEMS
    "htmr-test-emr-batch2a-parity|tests/test_batch2a_parity.cpp"
    "htmr-test-emr-batch2b-parity|tests/test_batch2b_parity.cpp"
    "htmr-test-emr-hoi-cli|tests/test_hoi_cli.cpp"
    "htmr-generate-emr-hoi-geometry-oracle|tests/generate_hoi_geometry_oracle.cpp"
    "htmr-generate-emr-hoi-humoto-input-oracle|tests/generate_hoi_humoto_input_oracle.cpp"
    "htmr-generate-emr-robot-model-oracle|tests/generate_robot_model_oracle.cpp")
  string(REPLACE "|" ";" _parts "${_pair}")
  list(GET _parts 0 _target)
  list(GET _parts 1 _source)
  add_executable(${_target} ${_source})
  target_include_directories(${_target} PRIVATE ${HTMR_HOI_JSON_INCLUDE} ${PROJECT_SOURCE_DIR}/native ${PROJECT_SOURCE_DIR}/native/emr)
  target_link_libraries(${_target} PRIVATE umr-storage OpenSSL::Crypto)
  target_compile_options(${_target} PRIVATE -Wall -Wextra -ffp-contract=off -fno-fast-math)
endforeach()
unset(_pair)
unset(_parts)
unset(_target)
unset(_source)

set(HTMR_EMR_EVAL_FROZEN_ROOT ""
  CACHE PATH "SHA256-sealed independent original eval oracle bundles")
if(HTMR_EMR_EVAL_FROZEN_ROOT)
  foreach(_required IN ITEMS geometry/frozen-manifest.json robot/frozen-manifest.json
      humoto/frozen-manifest.json humoto/oracle.json humoto/contact-oracle.json)
    if(NOT EXISTS "${HTMR_EMR_EVAL_FROZEN_ROOT}/${_required}")
      message(FATAL_ERROR "Incomplete eval frozen reference bundle: ${HTMR_EMR_EVAL_FROZEN_ROOT}/${_required}")
    endif()
  endforeach()
  unset(_required)
  add_test(NAME emr.eval_export_geometry_oracle
    COMMAND htmr-generate-emr-hoi-geometry-oracle
      --frozen-root "${HTMR_EMR_EVAL_FROZEN_ROOT}/geometry"
      --out "${CMAKE_CURRENT_BINARY_DIR}/exported-oracles/geometry.json")
  add_test(NAME emr.eval_export_robot_oracles
    COMMAND htmr-generate-emr-robot-model-oracle
      --frozen-root "${HTMR_EMR_EVAL_FROZEN_ROOT}/robot"
      --output "${CMAKE_CURRENT_BINARY_DIR}/exported-oracles/robot")
  foreach(_humoto_name IN ITEMS oracle contact-oracle)
    set(_humoto_file "${HTMR_EMR_EVAL_FROZEN_ROOT}/humoto/${_humoto_name}.json")
    file(READ "${_humoto_file}" _humoto_json)
    foreach(_field IN ITEMS sequence converted_root body_models mano_models)
      string(JSON _humoto_${_field} GET "${_humoto_json}" ${_field})
    endforeach()
    add_test(NAME emr.eval_export_humoto_${_humoto_name}
      COMMAND htmr-generate-emr-hoi-humoto-input-oracle
        --frozen-root "${HTMR_EMR_EVAL_FROZEN_ROOT}/humoto"
        --sequence "${_humoto_sequence}"
        --converted-root "${_humoto_converted_root}"
        --body-models "${_humoto_body_models}"
        --mano-models "${_humoto_mano_models}"
        --out "${CMAKE_CURRENT_BINARY_DIR}/exported-oracles/humoto-${_humoto_name}.json")
  endforeach()
  unset(_humoto_name)
  unset(_humoto_file)
  unset(_humoto_json)
  unset(_humoto_sequence)
  unset(_humoto_converted_root)
  unset(_humoto_body_models)
  unset(_humoto_mano_models)
  unset(_field)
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
