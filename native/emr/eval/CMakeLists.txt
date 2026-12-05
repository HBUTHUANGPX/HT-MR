add_library(htmr-emr-evaluation STATIC robot_model.cpp locomotion.cpp locomotion_cli.cpp
  compare_dexterous.cpp certified_geometry.cpp)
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
add_executable(htmr-test-emr-eval-locomotion test_locomotion.cpp)
target_link_libraries(htmr-test-emr-eval-locomotion PRIVATE htmr-emr-evaluation)
add_test(NAME emr.eval_locomotion_metrics COMMAND htmr-test-emr-eval-locomotion)
add_executable(htmr-test-emr-eval-compare test_compare_dexterous.cpp)
target_link_libraries(htmr-test-emr-eval-compare PRIVATE htmr-emr-evaluation)
target_include_directories(htmr-test-emr-eval-compare PRIVATE ${HTMR_HOI_QHULL_INCLUDE_DIR})
add_test(NAME emr.eval_compare_dexterous_kernels COMMAND htmr-test-emr-eval-compare
  ${CMAKE_CURRENT_SOURCE_DIR}/../dexterous/fixtures/selection_hand.urdf
  ${CMAKE_CURRENT_SOURCE_DIR}/../dexterous/fixtures/hand-metrics/robot.urdf)
add_executable(htmr-test-emr-certified-geometry test_certified_geometry.cpp)
target_link_libraries(htmr-test-emr-certified-geometry PRIVATE htmr-emr-evaluation)
add_test(NAME emr.certified_geometry_kernels COMMAND htmr-test-emr-certified-geometry)
if(HTMR_HOI_CLI_TEST_PYTHON)
  add_test(NAME emr.eval_parity_comparator COMMAND ${HTMR_HOI_CLI_TEST_PYTHON}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_batch2a_parity.py self-test)
endif()
add_executable(htmr-test-emr-eval-robot-model test_robot_model.cpp)
target_link_libraries(htmr-test-emr-eval-robot-model PRIVATE htmr-emr-evaluation)
set(HTMR_EMR_EVAL_ROBOT_ORACLES "" CACHE STRING "Semicolon-separated original MuJoCo robot trajectory oracle files")
if(HTMR_EMR_EVAL_ROBOT_ORACLES)
  add_test(NAME emr.eval_robot_model_reference COMMAND htmr-test-emr-eval-robot-model ${HTMR_EMR_EVAL_ROBOT_ORACLES})
endif()
set(HTMR_EMR_EVAL_PARITY_ORACLE_ROOT "" CACHE PATH "Prepared Step2A CLI oracle workspace (test_batch2a_parity.py)")
if(HTMR_EMR_EVAL_PARITY_ORACLE_ROOT AND HTMR_HOI_CLI_TEST_PYTHON)
  add_test(NAME emr.eval_cli_parity COMMAND ${HTMR_HOI_CLI_TEST_PYTHON}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_batch2a_parity.py verify-native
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
