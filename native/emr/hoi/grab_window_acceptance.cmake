include_guard(GLOBAL)
# Synthetic GRAB RAW production acceptance. Never a substitute for real-long data.
# The manifest is external and immutable: {schema:1, synthetic:true, sequence,
# files:{relative-or-absolute-path:sha256}, cases:{full/window:{reference,input,
# report}}, metadata:{robot,clip,fps,part_names} }.
# Every reference/input/report and every raw file must be listed in files.
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANIFEST "" CACHE FILEPATH "Pinned synthetic raw GRAB full/window acceptance manifest")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_SHA256 "" CACHE STRING "SHA256 of the external GRAB window acceptance manifest (required)")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_RAW_ROOT "" CACHE PATH "Original raw GRAB root; no preconverted inputs")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MODELS "" CACHE PATH "SMPL-X body model root")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANO "" CACHE PATH "MANO model root")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_ASSETS "" CACHE PATH "Raw robot assets root")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_CONFIG_ROOT "" CACHE PATH "Production EMR config root")
if(NOT HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANIFEST)
  return()
endif()
if(NOT TARGET htmr-emr-hoi-retarget)
  message(FATAL_ERROR "GRAB window acceptance requires the official htmr-emr-hoi-retarget and raw GRAB loader")
endif()
foreach(_key RAW_ROOT MODELS MANO ASSETS CONFIG_ROOT)
  if(NOT EXISTS "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_${_key}}")
    message(FATAL_ERROR "Missing HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_${_key}")
  endif()
endforeach()
string(LENGTH "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_SHA256}" _pin_length)
if(NOT _pin_length EQUAL 64 OR NOT HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_SHA256 MATCHES "^[0-9a-fA-F]+$")
  message(FATAL_ERROR "An explicit GRAB window acceptance manifest SHA256 pin is required")
endif()
file(SHA256 "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANIFEST}" _actual_pin)
string(TOLOWER "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_SHA256}" _expected_pin)
if(NOT _actual_pin STREQUAL _expected_pin)
  message(FATAL_ERROR "GRAB window acceptance manifest SHA256 mismatch")
endif()
foreach(_mode full window)
  add_test(NAME emr.hoi_grab_window_synthetic_raw_${_mode}_production_exact
    COMMAND htmr-test-hoi-synthetic-acceptance grab
    "$<TARGET_FILE:htmr-emr-hoi-retarget>" "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANIFEST}"
    "${_expected_pin}" "${_mode}" "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_RAW_ROOT}"
    "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MODELS}" "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANO}"
    "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_ASSETS}" "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_CONFIG_ROOT}"
    "${CMAKE_CURRENT_BINARY_DIR}/grab_window-synthetic-acceptance/${_mode}")
  set_tests_properties(emr.hoi_grab_window_synthetic_raw_${_mode}_production_exact PROPERTIES
    ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16;OPENBLAS_NUM_THREADS=16"
    PROCESSORS 16 RUN_SERIAL TRUE TIMEOUT 600 LABELS "hoi;grab_window;synthetic;raw-input;production;exact")
endforeach()

# Parser checks use no assets and must reject before any dataset/model loading.
add_test(NAME emr.hoi_grab_window_cli_invalid_contract
  COMMAND htmr-test-hoi-grab-window-cli-contract
  "$<TARGET_FILE:htmr-emr-hoi-retarget>" "${CMAKE_CURRENT_BINARY_DIR}/grab_window-invalid-contract")
set_tests_properties(emr.hoi_grab_window_cli_invalid_contract PROPERTIES
  ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16;OPENBLAS_NUM_THREADS=16"
  PROCESSORS 16 RUN_SERIAL TRUE TIMEOUT 120 LABELS "hoi;grab_window;raw-input;production;contract")
