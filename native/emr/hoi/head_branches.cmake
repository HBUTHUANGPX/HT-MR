set(HTMR_HOI_HEAD_BRANCH_ROOT "" CACHE PATH "Frozen unchanged-original complete HOI head-option branch references")
if(TARGET htmr-test-hoi-cascade-reference AND HTMR_HOI_HEAD_BRANCH_ROOT)
 foreach(branch no-head-relation no-head-topology surface-preset)
  set(reference "${HTMR_HOI_HEAD_BRANCH_ROOT}/original-${branch}-v1")
  if(NOT EXISTS "${reference}/original.npz" OR NOT EXISTS "${reference}/settings.json")
   message(FATAL_ERROR "Missing complete head-option reference: ${reference}")
  endif()
  set(output "${CMAKE_CURRENT_BINARY_DIR}/cascade-${branch}-output")
  add_test(NAME emr.hoi_${branch}_raw_production COMMAND htmr-emr-hoi-retarget
   --grab ${HTMR_HOI_CASCADE_GRAB_ROOT}/s1/fixture.npz
   --grab-root ${HTMR_HOI_CASCADE_GRAB_ROOT} --models ${HTMR_EMR_SMPLX_MODEL_ROOT}
   --mano ${HTMR_HOI_CASCADE_GRAB_ROOT}/mano --assets ${HTMR_HOI_CASCADE_ASSETS}
   --config-root ${PROJECT_SOURCE_DIR}/configs/emr --settings ${reference}/settings.json
   --thumb ${PROJECT_SOURCE_DIR}/configs/emr/dexterous/thumb_maps/sharpa_wave_grab_s1.json --output ${output})
  add_test(NAME emr.hoi_${branch}_complete_exact COMMAND htmr-test-hoi-cascade-reference
   ${reference}/original.npz ${output}/fixture.npz)
  set_tests_properties(emr.hoi_${branch}_raw_production PROPERTIES FIXTURES_SETUP hoi_${branch} TIMEOUT 600)
  set_tests_properties(emr.hoi_${branch}_complete_exact PROPERTIES FIXTURES_REQUIRED hoi_${branch})
  set_tests_properties(emr.hoi_${branch}_raw_production emr.hoi_${branch}_complete_exact
   PROPERTIES ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16;OPENBLAS_NUM_THREADS=16"
   PROCESSORS 16 LABELS "hoi;cascade;synthetic;raw-input;acceptance;head-options")
 endforeach()
endif()
