# Register and seal all native executables, including future production CLIs.
include(${CMAKE_CURRENT_LIST_DIR}/register_runtimes.cmake)
htmr_finalize_runtime_directory(${CMAKE_CURRENT_SOURCE_DIR})
get_property(_htmr_runtime_rows GLOBAL PROPERTY HTMR_RUNTIME_ENTRIES)
string(JOIN "" _htmr_runtime_rows ${_htmr_runtime_rows})
file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/runtime-inputs.tsv" CONTENT "${_htmr_runtime_rows}")
get_property(_htmr_runtime_exes GLOBAL PROPERTY HTMR_RUNTIME_EXECUTABLES)
string(JOIN "" _htmr_runtime_exes ${_htmr_runtime_exes})
file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/runtime-executables.txt" CONTENT "${_htmr_runtime_exes}")

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  get_property(_htmr_production GLOBAL PROPERTY HTMR_PRODUCTION_TARGETS)
  add_custom_target(htmr-production-clis DEPENDS ${_htmr_production})
  get_property(_htmr_production_paths GLOBAL PROPERTY HTMR_PRODUCTION_EXECUTABLES)
  string(JOIN "" _htmr_production_paths ${_htmr_production_paths})
  file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/runtime-production-executables.txt" CONTENT "${_htmr_production_paths}")
  set(HTMR_NATIVE_BUNDLE_DIR "${CMAKE_BINARY_DIR}/native-distribution" CACHE PATH "Fresh unified native distribution destination")
  add_custom_target(htmr-native-bundle
   COMMAND bash "${CMAKE_CURRENT_LIST_DIR}/install_bundle.sh" "${CMAKE_BINARY_DIR}" "${HTMR_NATIVE_BUNDLE_DIR}"
   DEPENDS htmr-production-clis USES_TERMINAL VERBATIM)
endif()
