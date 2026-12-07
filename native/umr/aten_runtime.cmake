# Both direct ATen links and the body-model dependency closure use this target.
# INTERFACE link objects survive archive extraction, including --gc-sections;
# CMake deduplicates the interface when multiple body libraries reach one CLI.
add_library(umr-aten-runtime STATIC ${CMAKE_CURRENT_LIST_DIR}/src/aten_runtime.cpp)
set_target_properties(umr-aten-runtime PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(umr-aten-runtime PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)
find_package(Threads REQUIRED)
target_link_libraries(umr-aten-runtime PUBLIC ${CMAKE_DL_LIBS} Threads::Threads)
add_library(umr-aten-startup OBJECT ${CMAKE_CURRENT_LIST_DIR}/src/aten_startup.cpp)
set_target_properties(umr-aten-startup PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(umr-aten-startup PRIVATE umr-aten-runtime)
add_library(umr-aten-initialized INTERFACE)
target_link_libraries(umr-aten-initialized INTERFACE
  $<TARGET_OBJECTS:umr-aten-startup> umr-aten-runtime)
