add_library(htmr-emr-config config.cpp hand_config.cpp registry.cpp)
target_include_directories(htmr-emr-config PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${PROJECT_SOURCE_DIR}/native ${PROJECT_SOURCE_DIR}/native/emr ${PROJECT_SOURCE_DIR}/native/umr/include)
target_link_libraries(htmr-emr-config PUBLIC umr-config htmr-common-platform)
add_executable(htmr-emr-config-replay replay.cpp)
target_link_libraries(htmr-emr-config-replay PRIVATE htmr-emr-config)
add_executable(htmr-test-emr-config test.cpp)
target_link_libraries(htmr-test-emr-config PRIVATE htmr-emr-config)
add_test(NAME emr.config COMMAND htmr-test-emr-config ${PROJECT_SOURCE_DIR}/configs/emr)
add_executable(htmr-test-emr-hand-config test_hand.cpp)
target_link_libraries(htmr-test-emr-hand-config PRIVATE htmr-emr-config)
add_test(NAME emr.hand_config COMMAND htmr-test-emr-hand-config ${PROJECT_SOURCE_DIR}/configs/emr)

add_executable(htmr-test-emr-registry test_registry.cpp)
target_link_libraries(htmr-test-emr-registry PRIVATE htmr-emr-config)
add_test(NAME emr.registry COMMAND htmr-test-emr-registry ${PROJECT_SOURCE_DIR})

# Copy the executable (not a symlink) into an isolated install tree and exec it
# from a separate cwd, so /proc/self/exe exercises real installation discovery.
add_executable(htmr-test-emr-installed-registry test_installed_registry.cpp ../data/roots.cpp)
target_link_libraries(htmr-test-emr-installed-registry PRIVATE htmr-emr-config)
target_compile_features(htmr-test-emr-installed-registry PRIVATE cxx_std_20)
add_test(NAME emr.registry_installed COMMAND htmr-test-emr-installed-registry ${PROJECT_SOURCE_DIR}/configs/emr)
