include_guard(GLOBAL)
# Parent includes after the production hand CLI and raw dataset targets exist.
# Original fixtures are external frozen exports of unchanged Linux Python;
# configure/CTest never run Python or derive a golden from native contacts.
option(HTMR_EMR_ARCTIC_CONTACT_ACCEPTANCE "Strict original ARCTIC raw contact and CLI gates" OFF)
if(NOT HTMR_EMR_ARCTIC_CONTACT_ACCEPTANCE)
 return()
endif()
foreach(dep htmr-emr-hand-retarget htmr-emr-hand-pipeline htmr-emr-hoi-dataset-inputs)
 if(NOT TARGET ${dep})
  message(FATAL_ERROR "ARCTIC contact acceptance requires ${dep}")
 endif()
endforeach()
set(HTMR_ARCTIC_CONTACT_REFERENCE "" CACHE PATH "Frozen unchanged-original full9 stages directory")
set(HTMR_ARCTIC_CONTACT_ROOT "" CACHE PATH "Raw synthetic ARCTIC root (s01/box_use_01)")
set(HTMR_ARCTIC_CONTACT_MANO "" CACHE PATH "Matching original MANO model directory")
set(HTMR_ARCTIC_CONTACT_MODELS "" CACHE PATH "Body model root for raw loader")
set(HTMR_ARCTIC_CONTACT_ASSETS "" CACHE PATH "SHARPA robot asset root")
get_filename_component(arctic_repo "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
set(HTMR_ARCTIC_CONTACT_ROBOT "${arctic_repo}/configs/emr/robots/sharpa_wave.json" CACHE FILEPATH "ARCTIC contact acceptance robot")
set(HTMR_ARCTIC_CONTACT_TASK "${arctic_repo}/configs/emr/dexterous/mano_to_sharpa_wave.json" CACHE FILEPATH "ARCTIC contact acceptance task")
set(HTMR_ARCTIC_CONTACT_THUMB "${arctic_repo}/configs/emr/dexterous/thumb_maps/sharpa_wave_grab_s1.json" CACHE FILEPATH "ARCTIC contact acceptance thumb map")
foreach(key REFERENCE ROOT MANO MODELS ASSETS ROBOT TASK THUMB)
 if(NOT HTMR_ARCTIC_CONTACT_${key} OR NOT EXISTS "${HTMR_ARCTIC_CONTACT_${key}}")
  message(FATAL_ERROR "Missing requested ARCTIC contact acceptance input HTMR_ARCTIC_CONTACT_${key}")
 endif()
endforeach()
foreach(side right left)
 set(file "${HTMR_ARCTIC_CONTACT_REFERENCE}/${side}-original-stages.npz")
 if(NOT EXISTS "${file}")
  message(FATAL_ERROR "Missing unchanged-original ARCTIC contact fixture: ${file}")
 endif()
 if(side STREQUAL "right")
  set(expected ac1033e060eba64bf3657bba4582b1d1c584e8ba923262ccb0ab93f82506ecd7)
 else()
  set(expected 9f54d9c924b284022c97b3b39c436fb582d99fcb1d869d39a85b077aae9c1a08)
 endif()
 file(SHA256 "${file}" actual)
 if(NOT actual STREQUAL expected)
  message(FATAL_ERROR "Unchanged-original ARCTIC ${side} fixture SHA256 mismatch")
 endif()
 set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${file}")
endforeach()
foreach(name reference cli-anchors)
 if(name STREQUAL "reference")
  set(source tests/test_arctic_contact_reference.cpp)
 else()
  set(source tests/test_arctic_cli_anchors.cpp)
 endif()
 add_executable(htmr-test-arctic-contact-${name} "${CMAKE_CURRENT_LIST_DIR}/${source}")
 target_compile_features(htmr-test-arctic-contact-${name} PRIVATE cxx_std_20)
 target_compile_options(htmr-test-arctic-contact-${name} PRIVATE -ffp-contract=off -fno-fast-math)
 target_link_libraries(htmr-test-arctic-contact-${name} PRIVATE htmr-emr-hand-pipeline htmr-emr-hoi-dataset-inputs)
endforeach()
set(arctic_args "${HTMR_ARCTIC_CONTACT_ROOT}" "${HTMR_ARCTIC_CONTACT_MANO}" "${HTMR_ARCTIC_CONTACT_MODELS}" "${HTMR_ARCTIC_CONTACT_REFERENCE}")
add_test(NAME emr.arctic_contact_original_104866_exact COMMAND htmr-test-arctic-contact-reference ${arctic_args})
add_test(NAME emr.arctic_contact_prior_original_exact COMMAND htmr-test-arctic-contact-reference ${arctic_args}
 --prior "${HTMR_ARCTIC_CONTACT_ROBOT}" "${HTMR_ARCTIC_CONTACT_ASSETS}" "${HTMR_ARCTIC_CONTACT_TASK}")
set(arctic_tests emr.arctic_contact_original_104866_exact emr.arctic_contact_prior_original_exact)
foreach(variant fast keypoints)
 # One test owns both execution and comparison: stale/partial output can never
 # satisfy a separately scheduled verifier. Every invocation keeps a new dir.
 add_test(NAME emr.arctic_contact_${variant}_raw_cli_original_anchors_exact COMMAND "${CMAKE_COMMAND}"
  "-DCLI=$<TARGET_FILE:htmr-emr-hand-retarget>"
  "-DCHECKER=$<TARGET_FILE:htmr-test-arctic-contact-cli-anchors>"
  "-DREFERENCE=${HTMR_ARCTIC_CONTACT_REFERENCE}"
  "-DRAW=${HTMR_ARCTIC_CONTACT_ROOT}" "-DMANO=${HTMR_ARCTIC_CONTACT_MANO}"
  "-DMODELS=${HTMR_ARCTIC_CONTACT_MODELS}" "-DASSETS=${HTMR_ARCTIC_CONTACT_ASSETS}"
  "-DROBOT=${HTMR_ARCTIC_CONTACT_ROBOT}" "-DTASK=${HTMR_ARCTIC_CONTACT_TASK}"
  "-DTHUMB=${HTMR_ARCTIC_CONTACT_THUMB}" "-DVARIANT=${variant}"
  "-DOUTPUT_ROOT=${CMAKE_CURRENT_BINARY_DIR}/arctic-contact-acceptance"
  -P "${CMAKE_CURRENT_LIST_DIR}/run_arctic_contact_acceptance.cmake")
 list(APPEND arctic_tests emr.arctic_contact_${variant}_raw_cli_original_anchors_exact)
endforeach()
set_tests_properties(${arctic_tests} PROPERTIES
 ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16;OPENBLAS_NUM_THREADS=16"
 PROCESSORS 16 TIMEOUT 600 RESOURCE_LOCK arctic_contact_acceptance
 LABELS "emr;dexterous;arctic;contact;exact;acceptance;raw-input;synthetic")
