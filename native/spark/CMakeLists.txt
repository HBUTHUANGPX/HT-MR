find_package(nlohmann_json REQUIRED)
find_package(urdfdom_headers QUIET)
find_path(SPARK_PINOCCHIO_INCLUDE_DIR NAMES pinocchio/multibody.hpp REQUIRED)
find_path(SPARK_URDFDOM_HEADERS_INCLUDE_DIR NAMES urdf_model/model.h PATH_SUFFIXES urdfdom_headers REQUIRED)
find_path(SPARK_URDFDOM_INCLUDE_DIR NAMES urdf_parser/urdf_parser.h PATH_SUFFIXES urdfdom REQUIRED)
find_path(SPARK_COAL_INCLUDE_DIR NAMES coal/collision.h hpp/fcl/collision.h REQUIRED)
find_library(SPARK_PINOCCHIO_DEFAULT_LIB NAMES pinocchio_default REQUIRED)
find_library(SPARK_PINOCCHIO_PARSERS_LIB NAMES pinocchio_parsers REQUIRED)
find_library(SPARK_PINOCCHIO_COLLISION_LIB NAMES pinocchio_collision REQUIRED)
find_library(SPARK_COAL_LIB NAMES coal hpp-fcl REQUIRED)
find_library(SPARK_URDFDOM_MODEL_LIB NAMES urdfdom_model REQUIRED)
find_library(SPARK_URDFDOM_WORLD_LIB NAMES urdfdom_world REQUIRED)
find_library(SPARK_BOOST_FILESYSTEM_LIB NAMES boost_filesystem REQUIRED)
find_library(SPARK_BOOST_SERIALIZATION_LIB NAMES boost_serialization REQUIRED)
find_path(SPARK_IPOPT_INCLUDE_DIR NAMES coin-or/IpTNLP.hpp IpTNLP.hpp REQUIRED)
find_library(SPARK_IPOPT_LIBRARY NAMES ipopt REQUIRED)

if(DEFINED urdfdom_headers_VERSION_MAJOR)
  set(SPARK_URDFDOM_MAJOR "${urdfdom_headers_VERSION_MAJOR}")
  set(SPARK_URDFDOM_MINOR "${urdfdom_headers_VERSION_MINOR}")
  set(SPARK_URDFDOM_PATCH "${urdfdom_headers_VERSION_PATCH}")
elseif(EXISTS "${SPARK_URDFDOM_HEADERS_INCLUDE_DIR}/urdf_model/types.hpp")
  set(SPARK_URDFDOM_MAJOR 3)
  set(SPARK_URDFDOM_MINOR 0)
  set(SPARK_URDFDOM_PATCH 0)
else()
  set(SPARK_URDFDOM_MAJOR 1)
  set(SPARK_URDFDOM_MINOR 0)
  set(SPARK_URDFDOM_PATCH 0)
endif()

set(SPARK_STRICT_WARNINGS -Wall -Wextra -Werror -Wno-unused-parameter)

# -----------------------------------------------------------------------------
# Layer 1: Pure contracts & zero-external-runtime math (Eigen3 only)
# -----------------------------------------------------------------------------
add_library(htmr-spark-contracts
  contracts/contracts.cpp
)
target_include_directories(htmr-spark-contracts PUBLIC
  ${PROJECT_SOURCE_DIR}/native
)
target_link_libraries(htmr-spark-contracts PUBLIC
  Eigen3::Eigen
)
target_compile_options(htmr-spark-contracts PRIVATE
  -O3 -ffp-contract=fast ${SPARK_STRICT_WARNINGS}
)

add_library(htmr-spark-math
  math/cwc.cpp
  math/so3.cpp
  math/mesh_aabb.cpp
)
target_include_directories(htmr-spark-math PUBLIC
  ${PROJECT_SOURCE_DIR}/native
)
target_link_libraries(htmr-spark-math PUBLIC
  htmr-spark-contracts
  Eigen3::Eigen
)
target_compile_options(htmr-spark-math PRIVATE
  -O3 -ffp-contract=fast ${SPARK_STRICT_WARNINGS}
)

# -----------------------------------------------------------------------------
# Layer 2A: Domain Core (Pinocchio + ElastiQP + IPOPT; zero disk-format/CLI coupling)
# -----------------------------------------------------------------------------
add_library(htmr-spark-core
  core/robot_spec.cpp
  core/human_urdf.cpp
  core/ik.cpp
  core/id_qp.cpp
  core/kto.cpp
  core/kdto.cpp
  core/trajectory_metrics.cpp
  core/edit.cpp
)
target_include_directories(htmr-spark-core PUBLIC
  ${PROJECT_SOURCE_DIR}/native
)
target_include_directories(htmr-spark-core SYSTEM PUBLIC
  ${SPARK_PINOCCHIO_INCLUDE_DIR}
  ${SPARK_PINOCCHIO_INCLUDE_DIR}/pinocchio/deprecated
)
target_include_directories(htmr-spark-core SYSTEM PRIVATE
  ${SPARK_URDFDOM_HEADERS_INCLUDE_DIR}
  ${SPARK_URDFDOM_INCLUDE_DIR}
  ${SPARK_COAL_INCLUDE_DIR}
  ${SPARK_IPOPT_INCLUDE_DIR}
)
target_compile_definitions(htmr-spark-core PUBLIC
  BOOST_MPL_LIMIT_LIST_SIZE=30
  BOOST_MPL_LIMIT_VECTOR_SIZE=30
  BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
  BOOST_FUSION_INVOKE_MAX_ARITY=12
  PINOCCHIO_ENABLE_TEMPLATE_INSTANTIATION
  PINOCCHIO_WITH_COLLISION
  PINOCCHIO_WITH_HPP_FCL
  PINOCCHIO_WITH_URDFDOM
  PINOCCHIO_URDFDOM_HEADERS_MAJOR_VERSION=${SPARK_URDFDOM_MAJOR}
  PINOCCHIO_URDFDOM_HEADERS_MINOR_VERSION=${SPARK_URDFDOM_MINOR}
  PINOCCHIO_URDFDOM_HEADERS_PATCH_VERSION=${SPARK_URDFDOM_PATCH}
)
target_link_libraries(htmr-spark-core PUBLIC
  htmr-spark-contracts
  htmr-spark-math
  ${SPARK_PINOCCHIO_DEFAULT_LIB}
  ${SPARK_PINOCCHIO_PARSERS_LIB}
  ${SPARK_PINOCCHIO_COLLISION_LIB}
  ${SPARK_COAL_LIB}
  ${SPARK_URDFDOM_MODEL_LIB}
  ${SPARK_URDFDOM_WORLD_LIB}
  ${SPARK_BOOST_FILESYSTEM_LIB}
  ${SPARK_BOOST_SERIALIZATION_LIB}
  PRIVATE
  htmr-common-platform
  nlohmann_json::nlohmann_json
  elastiqp
  ${SPARK_IPOPT_LIBRARY}
)
target_compile_options(htmr-spark-core PRIVATE
  -O3 -ffp-contract=fast ${SPARK_STRICT_WARNINGS}
)

# -----------------------------------------------------------------------------
# Layer 2B: Motion I/O Adapter (SMPL-X / SOMA / BVH / NPZ codec)
# -----------------------------------------------------------------------------
add_library(htmr-spark-io
  io/motion_io.cpp
)
target_include_directories(htmr-spark-io PUBLIC
  ${PROJECT_SOURCE_DIR}/native
)
target_link_libraries(htmr-spark-io PUBLIC
  htmr-spark-contracts
  htmr-spark-math
  PRIVATE
  htmr-common-io
  htmr-common-platform
  htmr-emr-motion
  htmr-emr-result
)
target_compile_options(htmr-spark-io PRIVATE
  -O3 -ffp-contract=fast ${SPARK_STRICT_WARNINGS}
)

# -----------------------------------------------------------------------------
# Layer 3: Service / Workflow Orchestration
# -----------------------------------------------------------------------------
add_library(htmr-spark-service
  service/workflows.cpp
)
target_include_directories(htmr-spark-service PUBLIC
  ${PROJECT_SOURCE_DIR}/native
)
target_link_libraries(htmr-spark-service PUBLIC
  htmr-spark-core
  htmr-spark-io
  nlohmann_json::nlohmann_json
)
target_compile_options(htmr-spark-service PRIVATE
  -O3 -ffp-contract=fast ${SPARK_STRICT_WARNINGS}
)

# -----------------------------------------------------------------------------
# Layer 4: Thin CLI Entry & Layered Unit Tests
# -----------------------------------------------------------------------------
get_filename_component(SPARK_PINOCCHIO_LIBDIR "${SPARK_PINOCCHIO_DEFAULT_LIB}" DIRECTORY)
get_filename_component(SPARK_IPOPT_LIBDIR "${SPARK_IPOPT_LIBRARY}" DIRECTORY)

add_executable(spark-native cli/spark_main.cpp)
target_link_libraries(spark-native PRIVATE htmr-spark-service)
target_compile_options(spark-native PRIVATE -O3 ${SPARK_STRICT_WARNINGS})
install(TARGETS spark-native RUNTIME DESTINATION bin)

add_executable(htmr-test-spark-contracts-math tests/test_contracts_math.cpp)
target_link_libraries(htmr-test-spark-contracts-math PRIVATE htmr-spark-math)
target_compile_options(htmr-test-spark-contracts-math PRIVATE ${SPARK_STRICT_WARNINGS})
add_test(NAME spark.contracts_and_math COMMAND htmr-test-spark-contracts-math)

add_executable(htmr-test-spark-stage1 tests/test_stage1.cpp)
target_include_directories(htmr-test-spark-stage1 SYSTEM PRIVATE
  ${SPARK_URDFDOM_HEADERS_INCLUDE_DIR}
  ${SPARK_URDFDOM_INCLUDE_DIR}
)
target_link_libraries(htmr-test-spark-stage1 PRIVATE htmr-spark-core htmr-spark-io htmr-emr-kinematics)
target_compile_options(htmr-test-spark-stage1 PRIVATE ${SPARK_STRICT_WARNINGS})
add_test(NAME spark.stage1_calibration_and_ik
  COMMAND htmr-test-spark-stage1 ${PROJECT_SOURCE_DIR})

add_executable(htmr-test-spark-kto-id tests/test_kto_id.cpp)
target_link_libraries(htmr-test-spark-kto-id PRIVATE htmr-spark-core htmr-spark-io)
target_compile_options(htmr-test-spark-kto-id PRIVATE ${SPARK_STRICT_WARNINGS})
add_test(NAME spark.stage2_kto_and_id
  COMMAND htmr-test-spark-kto-id ${PROJECT_SOURCE_DIR})

add_executable(htmr-test-spark-kdto-edit tests/test_kdto_edit.cpp)
target_link_libraries(htmr-test-spark-kdto-edit PRIVATE htmr-spark-core htmr-spark-io)
target_compile_options(htmr-test-spark-kdto-edit PRIVATE ${SPARK_STRICT_WARNINGS})
add_test(NAME spark.stage2_kdto_and_editing
  COMMAND htmr-test-spark-kdto-edit ${PROJECT_SOURCE_DIR})

set_target_properties(
  spark-native
  htmr-test-spark-stage1
  htmr-test-spark-kto-id
  htmr-test-spark-kdto-edit
  PROPERTIES
    BUILD_WITH_INSTALL_RPATH FALSE
    BUILD_RPATH "${SPARK_PINOCCHIO_LIBDIR};${SPARK_IPOPT_LIBDIR}"
)

add_test(NAME spark.cli_help
  COMMAND spark-native --help)
add_test(NAME spark.cli_version
  COMMAND spark-native --version)
add_test(NAME spark.cli_alias_calibrate
  COMMAND spark-native calibrate --repo ${PROJECT_SOURCE_DIR} --target piplus
          --motion ${PROJECT_SOURCE_DIR}/native/emr/human/fixtures/soma-random.npz --frames 8)
