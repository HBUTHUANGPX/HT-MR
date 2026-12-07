include(packaging/runtime.cmake)

if(HTMR_ENABLE_UMR OR HTMR_ENABLE_EMR)
  add_subdirectory(umr)
endif()

if(HTMR_ENABLE_EMR)
  find_package(Eigen3 REQUIRED NO_MODULE)
  add_subdirectory(third_party/elastiqp)
  add_subdirectory(emr)
endif()

if(HTMR_ENABLE_SPARK)
  if(NOT HTMR_ENABLE_EMR)
    message(FATAL_ERROR "HTMR_ENABLE_SPARK requires HTMR_ENABLE_EMR=ON (shares elastiqp and htmr-emr-{kinematics,motion,result}).")
  endif()
  add_subdirectory(spark)
endif()

add_subdirectory(app)
