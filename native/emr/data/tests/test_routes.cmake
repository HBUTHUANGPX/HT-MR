cmake_minimum_required(VERSION 3.20)
# Full-build contract, no compilation or asset work:
# cmake -DEMR=/absolute/path/emr-native -P native/emr/data/test_routes.cmake
# Optional REFERENCE_SCRIPTS checks the original 32-file inventory as well.
# SOURCE_ROOT may point at a copied tree for negative/mutation checks.
if(NOT DEFINED EMR OR NOT EXISTS "${EMR}")
  message(FATAL_ERROR "EMR must name an existing full-feature emr-native executable")
endif()
if(NOT DEFINED SOURCE_ROOT)
  get_filename_component(SOURCE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
endif()
set_property(GLOBAL PROPERTY route_failures "")
set_property(GLOBAL PROPERTY route_checks 0)
function(fail text)
  set_property(GLOBAL APPEND PROPERTY route_failures "${text}")
endfunction()
function(check_cli expected needle)
  # An empty PATH catches accidental reliance on Python, shell launchers, and
  # PATH-resolved legacy runners. Absolute sibling forwarding is checked below.
  execute_process(COMMAND "${CMAKE_COMMAND}" -E env
    "PATH=/__htmr_route_contract_no_executables__" "PYTHON=/__no_python__"
    "PYTHONHOME=/__no_python__" "PYTHONPATH=/__no_python__"
    "OMP_NUM_THREADS=1" "OPENBLAS_NUM_THREADS=1" "MKL_NUM_THREADS=1"
    "CUDA_VISIBLE_DEVICES=" "${EMR}" ${ARGN}
    RESULT_VARIABLE status OUTPUT_VARIABLE output ERROR_VARIABLE error TIMEOUT 20)
  get_property(count GLOBAL PROPERTY route_checks)
  math(EXPR count "${count}+1")
  set_property(GLOBAL PROPERTY route_checks "${count}")
  string(JOIN " " label ${ARGN})
  if(NOT "${status}" STREQUAL "${expected}")
    fail("${label}: expected exit ${expected}, got ${status}: ${output}${error}")
  elseif(NOT "${output}${error}" MATCHES "${needle}")
    fail("${label}: missing command-specific output '${needle}': ${output}${error}")
  endif()
  if("${output}${error}" MATCHES "not implemented|not built in this release yet|requires its native workflow target|cannot execute|Python fallback")
    fail("${label}: placeholder or external-runner diagnostic")
  endif()
endfunction()

# Inventory: 30 executable scripts + two library-only helpers = 32 Python files.
# Columns: original path | group | canonical native command | help fingerprint.
set(routes
  "data/dexterous/oakink2_manifest.py|data|oakink2-manifest|--root"
  "data/hoi/humoto_to_smplx.py|data|humoto-to-smplx|--no-arm-ik"
  "data/hoi/humoto_object_parts.py|data|humoto-object-parts|--max-parts"
  "data/locomotion/100style_to_smplx.py|data|100style-to-smplx|--ground-align"
  "data/locomotion/100style_to_soma.py|data|100style-to-soma|--foot-offset"
  "data/locomotion/bones_seed_splits.py|data|bones-seed-splits|--metadata"
  "data/locomotion/bones_seed_to_smplx.py|data|bones-seed-to-smplx|--ground-offset"
  "data/locomotion/bones_seed_to_soma.py|data|bones-seed-to-soma|--moves-file"
  "data/locomotion/lafan1_to_smplx.py|data|lafan1-to-smplx|--body-model-root"
  "data/locomotion/lafan1_to_soma.py|data|lafan1-to-soma|--fit-trunk"
  "data/locomotion/noisy_inputs.py|data|noisy-inputs|--src"
  "eval/compare_dexterous_runs.py|eval|compare-dexterous|--objective"
  "eval/hoi.py|eval|hoi|--floating-ref"
  "eval/locomotion.py|eval|locomotion|--run"
  "retarget/dexterous.py|retarget|dexterous|--dataset"
  "retarget/hoi.py|retarget|hoi|--clips-per-process"
  "retarget/locomotion.py|retarget|locomotion|--motion"
  "setup/build_hoi_robot.py|setup|build-hoi-robot|--palm-max-spheres"
  "setup/derive_dex5.py|setup|derive-dex5|--src"
  "setup/fetch_assets.py|setup|fetch-assets|--no-download"
  "setup/fit_collision_capsules.py|setup|fit-collision-capsules|--pair-samples"
  "setup/fit_collision_spheres.py|setup|fit-collision-spheres|--robot"
  "setup/fit_floor_points.py|setup|fit-floor-points|--tol"
  "setup/fit_thumb_map.py|setup|fit-thumb-map|--synthetic"
  "tools/check_certified_geometry.py|tools|check-certified-geometry|--mode"
  "visualize/dexterous.py|visualize|dexterous|--mano-dir"
  "visualize/dexterous_bimanual.py|visualize|dexterous-bimanual|--clips"
  "visualize/hoi.py|visualize|hoi|--distance"
  "visualize/hoi_compare.py|visualize|hoi-compare|--sheet-only"
  "visualize/locomotion.py|visualize|locomotion|--human")
set(inventory data/locomotion/bvh_io.py data/locomotion/roots.py)
foreach(route IN LISTS routes)
  string(REPLACE "|" ";" fields "${route}")
  list(GET fields 0 script)
  list(GET fields 1 group)
  list(GET fields 2 command)
  list(GET fields 3 needle)
  list(APPEND inventory "${script}")
  check_cli(0 "${needle}" "${group}" "${command}" --help)
  get_filename_component(alias "${script}" NAME_WE)
  if(NOT alias STREQUAL command)
    check_cli(0 "${needle}" "${group}" "${alias}" --help)
  endif()
  if(group STREQUAL "data")
    get_filename_component(parent "${script}" DIRECTORY)
    get_filename_component(subgroup "${parent}" NAME)
    check_cli(0 "${needle}" data "${subgroup}" "${command}" --help)
    check_cli(0 "${needle}" data "${subgroup}" "${alias}" --help)
  endif()
endforeach()
list(LENGTH inventory inventory_size)
if(NOT inventory_size EQUAL 32)
  fail("Inventory must contain exactly 32 original files, got ${inventory_size}")
endif()
if(DEFINED REFERENCE_SCRIPTS)
  file(GLOB_RECURSE actual RELATIVE "${REFERENCE_SCRIPTS}" "${REFERENCE_SCRIPTS}/*.py")
  list(SORT actual)
  list(SORT inventory)
  if(NOT "${actual}" STREQUAL "${inventory}")
    fail("Original script inventory changed: expected ${inventory}, found ${actual}")
  endif()
endif()
foreach(helper bvh_io roots)
  if(NOT EXISTS "${SOURCE_ROOT}/native/emr/data/${helper}.cpp")
    fail("Missing native implementation of library helper ${helper}.py")
  endif()
endforeach()

# Source guard complements help tests: a forwarder can return perfect help from
# an installed sibling binary. Only central dispatchers must never spawn. HOI
# workers legitimately re-exec /proc/self/exe; git/ffmpeg are native utilities.
foreach(relative native/emr/cli/emr_native_main.cpp native/emr/data/cli.cpp)
  file(READ "${SOURCE_ROOT}/${relative}" source)
  if(source MATCHES "run_runner|run_umr_args|sibling_runner|exec[a-z]*[ \t\r\n]*\\(|posix_spawn[a-z_]*[ \t\r\n]*\\(|system[ \t\r\n]*\\(|popen[ \t\r\n]*\\(")
    fail("${relative}: external command forwarding in native dispatcher")
  endif()
endforeach()
file(READ "${SOURCE_ROOT}/native/emr/cli/emr_native_main.cpp" main)
foreach(entry run_locomotion_retarget run_dexterous_retarget run_hoi_retarget
    build_dataset_cli build_correspondence_dataset train_correspondence)
  if(NOT main MATCHES "${entry}[ \t\r\n]*\\(")
    fail("Native dispatcher no longer directly calls ${entry}")
  endif()
endforeach()
file(GLOB_RECURSE production_sources
  "${SOURCE_ROOT}/native/emr/cli/*.cpp" "${SOURCE_ROOT}/native/emr/data/*.cpp"
  "${SOURCE_ROOT}/native/emr/eval/*.cpp" "${SOURCE_ROOT}/native/emr/vis/*.cpp"
  "${SOURCE_ROOT}/native/emr/setup/*.cpp")
foreach(path IN LISTS production_sources)
  get_filename_component(name "${path}" NAME)
  if(name MATCHES "^test_|_test\\.cpp$")
    continue()
  endif()
  file(READ "${path}" source)
  if(source MATCHES "run_runner|run_umr_args|sibling_runner|Py_Initialize|PyRun_|dlopen[^\n]*libpython|\"python[0-9.]*\"|\"[^\"]*/python[0-9.]*\"")
    fail("${path}: external runner or Python runtime dependency")
  endif()
endforeach()

# Failure paths must be handled by the selected command, not a generic dispatcher.
check_cli(2 "step" data bones_seed_to_soma --step 0)
check_cli(2 "shard" data locomotion bones-seed-to-soma --shard 1/1)
check_cli(2 "unknown command" data __route_contract_unknown__)
check_cli(2 "unknown setup command" setup __route_contract_unknown__)
check_cli(2 "unknown retarget command" retarget __route_contract_unknown__)
check_cli(2 "not a recognized command" eval __route_contract_unknown__)
check_cli(2 "not a recognized command" visualize __route_contract_unknown__)
check_cli(2 "COMMAND" data locomotion)

# Legacy workflows were moved in-process. Preserve the existing native parser's
# HelpRequested -> success and ArgumentError -> exit 2 contracts, not just linkage.
check_cli(0 "--epochs" data train-correspondence --help)
check_cli(0 "--num-points" data build-dataset --root "${SOURCE_ROOT}" --help)
check_cli(2 "unknown|unrecognized" data train-correspondence --route-contract-invalid)
check_cli(2 "unknown|unrecognized" data build-dataset --root "${SOURCE_ROOT}" --route-contract-invalid)
check_cli(2 "invalid arguments" data build-correspondence --route-contract-invalid)

get_property(checks GLOBAL PROPERTY route_checks)
get_property(failures GLOBAL PROPERTY route_failures)
if(failures)
  list(JOIN failures "\n\n" detail)
  message(FATAL_ERROR "Route contract failures (${checks} CLI checks):\n${detail}")
endif()
message(STATUS "Passed ${checks} CLI checks, 32-script inventory, and native forwarding guards")
