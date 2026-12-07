# Real assets, frozen with the independent original Frax Linux/x86_64 oracle.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  foreach(robot IN ITEMS unitree_h2 sharpa_right sharpa_left)
    add_test(NAME emr.kinematics_${robot}_exact_reference
      COMMAND htmr-test-emr-combined-fixed
      ${PROJECT_SOURCE_DIR}/tests/fixtures/emr/kinematics/linux-x86_64/real-robots/${robot} --standalone-unfused)
    set_tests_properties(emr.kinematics_${robot}_exact_reference PROPERTIES
      LABELS "acceptance;exact;kinematics;real-robot")
    add_test(NAME emr.kinematics_${robot}_quaternion_exact_reference
      COMMAND htmr-test-emr-combined-fixed
      ${PROJECT_SOURCE_DIR}/tests/fixtures/emr/kinematics/linux-x86_64/real-robots-quaternion/${robot} --standalone-unfused)
    set_tests_properties(emr.kinematics_${robot}_quaternion_exact_reference PROPERTIES
      LABELS "acceptance;exact;kinematics;real-robot;quaternion")
    add_test(NAME emr.kinematics_${robot}_random_exact_reference
      COMMAND htmr-test-emr-combined-fixed
      ${PROJECT_SOURCE_DIR}/tests/fixtures/emr/kinematics/linux-x86_64/real-robots-random-limits/${robot} --standalone-unfused)
    set_tests_properties(emr.kinematics_${robot}_random_exact_reference PROPERTIES
      LABELS "acceptance;exact;kinematics;real-robot;random-quaternion")
  endforeach()
  add_test(NAME emr.kinematics_mimic_random_exact_reference
    COMMAND htmr-test-emr-combined-fixed
    ${PROJECT_SOURCE_DIR}/tests/fixtures/emr/kinematics/linux-x86_64/mimic-random --standalone-unfused)
  set_tests_properties(emr.kinematics_mimic_random_exact_reference PROPERTIES
    LABELS "acceptance;exact;kinematics;mimic")
endif()
