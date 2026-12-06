find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_package(ZLIB REQUIRED)
add_library(htmr-emr-data STATIC cli.cpp manifest.cpp splits.cpp noisy.cpp
  humoto_conversion.cpp humoto_to_smplx.cpp humoto_object_parts.cpp bvh_io.cpp roots.cpp lafan.cpp style.cpp bones.cpp smplx_fit.cpp)
target_compile_features(htmr-emr-data PUBLIC cxx_std_20)
target_compile_options(htmr-emr-data PRIVATE -ffp-contract=off -fno-fast-math)
target_include_directories(htmr-emr-data PRIVATE ${PROJECT_SOURCE_DIR}/native/src)
target_compile_definitions(htmr-emr-data PRIVATE HTMR_HUMOTO_SVML=1)
target_compile_definitions(htmr-emr-data PUBLIC HTMR_EMR_SOURCE_ROOT="${PROJECT_SOURCE_DIR}")
target_link_libraries(htmr-emr-data PUBLIC htmr-emr-config htmr-emr-human htmr-emr-smplx htmr-emr-motion
  htmr-emr-hoi-dataset-inputs umr-lafan-convert umr-coacd umr-mesh-process
  umr-storage umr-numerics umr-scipy-rotation OpenSSL::Crypto ZLIB::ZLIB htmr-emr-locomotion-cli htmr-emr-dexterous-production htmr-emr-dexterous-surface "${HTMR_HOI_SVD_LIBRARY}")
foreach(command oakink2-manifest humoto-to-smplx humoto-object-parts bones-seed-splits noisy-inputs lafan1-to-smplx 100style-to-smplx bones-seed-to-smplx)
  string(REPLACE "-" "_" alias "${command}")
  foreach(spelling "${command}" "${alias}")
    add_test(NAME emr.data_${spelling}_help COMMAND htmr-emr-native data ${spelling} --help)
  endforeach()
endforeach()
foreach(pair "dexterous|oakink2-manifest" "hoi|humoto-to-smplx" "hoi|humoto-object-parts" "locomotion|bones-seed-splits" "locomotion|noisy-inputs" "locomotion|lafan1-to-smplx" "locomotion|100style-to-smplx" "locomotion|bones-seed-to-smplx")
  string(REPLACE "|" ";" parts "${pair}")
  list(GET parts 0 group)
  list(GET parts 1 command)
  add_test(NAME emr.data_group_${command}_help COMMAND htmr-emr-native data ${group} ${command} --help)
endforeach()
add_executable(htmr-test-emr-data-dispatch cli.cpp test_dispatch.cpp)
target_compile_features(htmr-test-emr-data-dispatch PRIVATE cxx_std_20)
add_test(NAME emr.data_dispatch_aliases COMMAND htmr-test-emr-data-dispatch)
add_test(NAME emr.data_cli_reject_unknown COMMAND ${CMAKE_COMMAND}
  -DEMR=$<TARGET_FILE:htmr-emr-native> -P ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_contract.cmake)
add_executable(htmr-test-emr-data-bvh bvh_io.cpp roots.cpp test_bvh_roots.cpp)
target_link_libraries(htmr-test-emr-data-bvh PRIVATE Eigen3::Eigen)
target_compile_features(htmr-test-emr-data-bvh PRIVATE cxx_std_20)
add_test(NAME emr.data_bvh_roots COMMAND htmr-test-emr-data-bvh ${CMAKE_CURRENT_BINARY_DIR}/bvh-roots-test)
add_executable(htmr-test-emr-data-generators test_data_generators.cpp)
target_link_libraries(htmr-test-emr-data-generators PRIVATE htmr-emr-data)
add_test(NAME emr.data_generator_options COMMAND htmr-test-emr-data-generators)
add_executable(htmr-test-emr-data-humoto humoto_test.cpp)
target_link_libraries(htmr-test-emr-data-humoto PRIVATE htmr-emr-data)
add_test(NAME emr.data_humoto_metadata COMMAND htmr-test-emr-data-humoto)
set(HTMR_EMR_DATA_LAFAN_FIXTURE "" CACHE PATH "Isolated Step 5A LAFAN oracle fixture root")
if(HTMR_EMR_DATA_LAFAN_FIXTURE AND HTMR_EMR_SMPLX_MODEL_ROOT)
  add_executable(htmr-test-emr-data-lafan test_lafan_fixture.cpp)
  target_link_libraries(htmr-test-emr-data-lafan PRIVATE htmr-emr-data)
  foreach(mode none first_frame_mesh_min)
    add_test(NAME emr.data_lafan_${mode}_exact COMMAND htmr-test-emr-data-lafan
      ${HTMR_EMR_DATA_LAFAN_FIXTURE}/data/raw_datasets/locomotion/lafan1
      ${HTMR_EMR_SMPLX_MODEL_ROOT}
      ${HTMR_EMR_DATA_LAFAN_FIXTURE}/data/oracle-${mode}
      ${CMAKE_CURRENT_BINARY_DIR}/lafan-${mode} ${mode})
    set_tests_properties(emr.data_lafan_${mode}_exact PROPERTIES ENVIRONMENT
      "OMP_NUM_THREADS=1;MKL_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1;EMR_DATA_DIR=${HTMR_EMR_DATA_LAFAN_FIXTURE}/data;EMR_THIRD_PARTY_DIR=${HTMR_EMR_DATA_LAFAN_FIXTURE}/third-party")
  endforeach()
endif()
add_test(NAME emr.data_python_policy COMMAND ${CMAKE_COMMAND}
  -DSCRATCH=${CMAKE_CURRENT_BINARY_DIR}/python-policy-test
  -DCHECK=${PROJECT_SOURCE_DIR}/cmake/no_python.cmake
  -P ${PROJECT_SOURCE_DIR}/cmake/test_python_allowlist.cmake)
add_test(NAME emr.data_smplx_cli_contract COMMAND ${CMAKE_COMMAND}
  -DEMR=$<TARGET_FILE:htmr-emr-native> -P ${CMAKE_CURRENT_SOURCE_DIR}/test_smplx_cli.cmake)
set(HTMR_EMR_DATA_SMPLX_FIXTURE "" CACHE PATH "Isolated Step 5B SMPL-X conversion oracle fixtures")
if(HTMR_EMR_DATA_SMPLX_FIXTURE)
  add_executable(htmr-test-emr-data-smplx-parity test_smplx_parity.cpp)
  target_link_libraries(htmr-test-emr-data-smplx-parity PRIVATE htmr-emr-data)
  foreach(case style_constant style_none_legs style_mesh_windows style_spans_shard
      bones_transfer bones_default bones_split_shard bones_default_device bones_single bones_two
      style_bare_windows bones_bare_split)
    add_test(NAME emr.data_smplx_${case} COMMAND htmr-test-emr-data-smplx-parity
      ${HTMR_EMR_DATA_SMPLX_FIXTURE}/ctest-cases.json ${case}
      ${CMAKE_CURRENT_BINARY_DIR}/smplx-parity/${case}
      ${HTMR_EMR_DATA_SMPLX_FIXTURE}/config)
    set_tests_properties(emr.data_smplx_${case} PROPERTIES ENVIRONMENT
      "OMP_NUM_THREADS=1;MKL_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1;EMR_DATA_DIR=${HTMR_EMR_DATA_SMPLX_FIXTURE}/data;CUDA_VISIBLE_DEVICES=" PROCESSORS 2)
  endforeach()
endif()
if(HTMR_EMR_SMPLX_MODEL_ROOT)
  add_executable(htmr-test-emr-data-smplx-model test_smplx_model.cpp)
  target_link_libraries(htmr-test-emr-data-smplx-model PRIVATE umr-body-model)
  add_test(NAME emr.data_smplx_model_reuse COMMAND htmr-test-emr-data-smplx-model
    ${HTMR_EMR_SMPLX_MODEL_ROOT})
  set_tests_properties(emr.data_smplx_model_reuse PROPERTIES ENVIRONMENT
    "OMP_NUM_THREADS=1;MKL_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1")
endif()
