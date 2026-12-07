add_library(htmr-common-platform STATIC
  platform.cpp
)
target_include_directories(htmr-common-platform PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/..
)
target_compile_features(htmr-common-platform PUBLIC cxx_std_20)
target_compile_options(htmr-common-platform PRIVATE -Wall -Wextra -Werror)

if(NOT TARGET Eigen3::Eigen)
  find_package(Eigen3 QUIET NO_MODULE)
endif()

if(TARGET Eigen3::Eigen)
  add_library(htmr-common-io STATIC
    bvh_io.cpp
  )
  target_include_directories(htmr-common-io PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/..
  )
  target_link_libraries(htmr-common-io PUBLIC
    Eigen3::Eigen
  )
  target_compile_features(htmr-common-io PUBLIC cxx_std_20)
  target_compile_options(htmr-common-io PRIVATE -Wall -Wextra -Werror)
endif()
