# Parent may include this after creating hand-model and body-model targets.
include_guard(GLOBAL)
add_library(htmr-emr-hand-float-fk STATIC ${CMAKE_CURRENT_LIST_DIR}/hand_float_fk.cpp)
target_include_directories(htmr-emr-hand-float-fk PUBLIC ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(htmr-emr-hand-float-fk PUBLIC htmr-emr-dexterous-hand-model PRIVATE umr-body-model)
target_compile_features(htmr-emr-hand-float-fk PUBLIC cxx_std_20)
target_compile_options(htmr-emr-hand-float-fk PRIVATE -ffp-contract=off -fno-fast-math)
set(HTMR_HAND_FLOAT_FK_REFERENCE "" CACHE PATH "Original float32 RobotHand capsule fixtures")
set(HTMR_HAND_FLOAT_FK_GEOMETRY "" CACHE FILEPATH "Source hand geometry table")
set(HTMR_HAND_FLOAT_FK_URDF "" CACHE FILEPATH "Source hand URDF")
if(HTMR_HAND_FLOAT_FK_REFERENCE)
  add_executable(htmr-test-hand-float-fk ${CMAKE_CURRENT_LIST_DIR}/tests/test_hand_float_fk.cpp)
  target_link_libraries(htmr-test-hand-float-fk PRIVATE htmr-emr-hand-float-fk umr-body-model)
  add_test(NAME emr.hand_float_fk_16_exact COMMAND htmr-test-hand-float-fk
    ${HTMR_HAND_FLOAT_FK_GEOMETRY} ${HTMR_HAND_FLOAT_FK_URDF} ${HTMR_HAND_FLOAT_FK_REFERENCE})
  set_tests_properties(emr.hand_float_fk_16_exact PROPERTIES ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16" PROCESSORS 16)
endif()

if(HTMR_HAND_FLOAT_FK_REFERENCE AND EXISTS "${HTMR_HAND_FLOAT_FK_REFERENCE}/large/provenance.json")
  add_test(NAME emr.hand_float_fk_large_16_exact COMMAND htmr-test-hand-float-fk
    ${HTMR_HAND_FLOAT_FK_GEOMETRY} ${HTMR_HAND_FLOAT_FK_URDF} ${HTMR_HAND_FLOAT_FK_REFERENCE}/large --large)
  set_tests_properties(emr.hand_float_fk_large_16_exact PROPERTIES ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16" PROCESSORS 16)
endif()
if(HTMR_HAND_FLOAT_FK_REFERENCE AND EXISTS "${HTMR_HAND_FLOAT_FK_REFERENCE}/synthetic/provenance.json")
  add_test(NAME emr.hand_float_fk_mimic_16_exact COMMAND htmr-test-hand-float-fk
    ${HTMR_HAND_FLOAT_FK_REFERENCE}/synthetic/geometry.txt ${HTMR_HAND_FLOAT_FK_REFERENCE}/synthetic/model.urdf ${HTMR_HAND_FLOAT_FK_REFERENCE}/synthetic)
  set_tests_properties(emr.hand_float_fk_mimic_16_exact PROPERTIES ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16" PROCESSORS 16)
endif()
