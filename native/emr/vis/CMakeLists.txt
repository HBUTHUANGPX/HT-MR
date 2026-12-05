add_library(htmr-emr-vis STATIC render.cpp robot.cpp video.cpp input.cpp cli.cpp dexterous_cli.cpp hoi_compare_cli.cpp)
target_link_libraries(htmr-emr-vis PUBLIC htmr-emr-evaluation PRIVATE ${HTMR_HOI_QHULL_LIBRARY} umr-video htmr-emr-hoi-clips)
target_include_directories(htmr-emr-vis PRIVATE ${HTMR_HOI_HEAD_MUJOCO_ROOT}/include ${HTMR_HOI_QHULL_INCLUDE_DIR})
target_compile_definitions(htmr-emr-vis PRIVATE HTMR_EMR_SOURCE_ROOT="${PROJECT_SOURCE_DIR}")
target_compile_options(htmr-emr-vis PRIVATE -ffp-contract=off -fno-fast-math -Wall -Wextra)
foreach(command locomotion hoi dexterous dexterous-bimanual dexterous_bimanual hoi-compare hoi_compare)
  add_test(NAME emr.vis_${command}_help COMMAND htmr-emr-native visualize ${command} --help)
endforeach()
add_executable(htmr-test-emr-vis-render test_render.cpp)
target_link_libraries(htmr-test-emr-vis-render PRIVATE htmr-emr-vis)
add_test(NAME emr.vis_render COMMAND htmr-test-emr-vis-render)
add_executable(htmr-test-emr-vis-robot test_robot.cpp)
target_link_libraries(htmr-test-emr-vis-robot PRIVATE htmr-emr-vis)
add_test(NAME emr.vis_robot COMMAND htmr-test-emr-vis-robot)
add_executable(htmr-test-emr-vis-video test_video.cpp)
target_link_libraries(htmr-test-emr-vis-video PRIVATE htmr-emr-vis)
if(HTMR_HOI_CLI_TEST_PYTHON)
  add_test(NAME emr.vis_video COMMAND ${HTMR_HOI_CLI_TEST_PYTHON}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_video.py $<TARGET_FILE:htmr-test-emr-vis-video>)
endif()
set(HTMR_EMR_VIS_RENDER_ORACLE "" CACHE FILEPATH "Reference software rasterizer oracle")
if(HTMR_EMR_VIS_RENDER_ORACLE)
  add_test(NAME emr.vis_render_reference COMMAND htmr-test-emr-vis-render ${HTMR_EMR_VIS_RENDER_ORACLE})
endif()
set(HTMR_EMR_VIS_ROBOT_ORACLE "" CACHE FILEPATH "Reference robot renderer oracle")
if(HTMR_EMR_VIS_ROBOT_ORACLE)
  add_test(NAME emr.vis_robot_reference COMMAND htmr-test-emr-vis-robot ${HTMR_EMR_VIS_ROBOT_ORACLE} --pixels)
endif()
if(HTMR_HOI_CLI_TEST_PYTHON)
  add_test(NAME emr.vis_cli COMMAND ${HTMR_HOI_CLI_TEST_PYTHON}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_cli.py $<TARGET_FILE:htmr-emr-native>)
endif()

add_executable(htmr-test-emr-vis-capture capture_cli.cpp)
target_link_libraries(htmr-test-emr-vis-capture PRIVATE htmr-emr-vis)

set(HTMR_EMR_VIS_PARITY_ROOT "" CACHE PATH "Frozen same-argument visualization reference workspace")
set(HTMR_EMR_VIS_REFERENCE_ROOT "" CACHE PATH "Original EMR checkout for optional edge-case tests")
set(HTMR_EMR_VIS_ORACLE_PYTHON "${HTMR_HOI_CLI_TEST_PYTHON}" CACHE FILEPATH "Python with original EMR dependencies for edge-case reference runs")
if(HTMR_HOI_CLI_TEST_PYTHON AND HTMR_EMR_VIS_PARITY_ROOT)
  add_test(NAME emr.vis_cli_parity COMMAND ${HTMR_HOI_CLI_TEST_PYTHON}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_batch3a_parity.py verify-native
    --base ${HTMR_EMR_VIS_PARITY_ROOT}
    --binary $<TARGET_FILE:htmr-emr-native>
    --capture-binary $<TARGET_FILE:htmr-test-emr-vis-capture>
    --total-timeout 300)
  set_tests_properties(emr.vis_cli_parity PROPERTIES TIMEOUT 330 RESOURCE_LOCK emr_vis_parity)
  if(HTMR_EMR_VIS_REFERENCE_ROOT)
    add_test(NAME emr.vis_indices COMMAND ${HTMR_HOI_CLI_TEST_PYTHON}
      ${CMAKE_CURRENT_SOURCE_DIR}/test_edges.py --base ${HTMR_EMR_VIS_PARITY_ROOT}
      --reference ${HTMR_EMR_VIS_REFERENCE_ROOT} --python ${HTMR_EMR_VIS_ORACLE_PYTHON}
      --capture-binary $<TARGET_FILE:htmr-test-emr-vis-capture>)
    set_tests_properties(emr.vis_indices PROPERTIES TIMEOUT 180)
  endif()
endif()

set(HTMR_EMR_VIS_BATCH3B_ROOT "" CACHE PATH "Frozen same-argument dexterous and HOI comparison visualization workspace")
if(HTMR_HOI_CLI_TEST_PYTHON AND HTMR_EMR_VIS_BATCH3B_ROOT)
  add_test(NAME emr.vis_batch3b_parity COMMAND ${HTMR_HOI_CLI_TEST_PYTHON}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_batch3b_parity.py verify-native
    --base ${HTMR_EMR_VIS_BATCH3B_ROOT}
    --binary $<TARGET_FILE:htmr-emr-native>
    --capture-binary $<TARGET_FILE:htmr-test-emr-vis-capture>
    --total-timeout 600)
  set_tests_properties(emr.vis_batch3b_parity PROPERTIES TIMEOUT 630 RESOURCE_LOCK emr_vis_batch3b_parity)
  add_test(NAME emr.vis_robot_config_path COMMAND ${HTMR_HOI_CLI_TEST_PYTHON}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_robot_config_path.py
    $<TARGET_FILE:htmr-emr-native> ${HTMR_EMR_VIS_BATCH3B_ROOT})
  set_tests_properties(emr.vis_robot_config_path PROPERTIES TIMEOUT 120)
endif()
