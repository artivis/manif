cmake_minimum_required(VERSION 3.22.1)

find_package(GTest REQUIRED)

# small helper function
function(manif_add_gtest target)
  add_executable(${target} ${ARGN})
  target_link_libraries(${target} ${PROJECT_NAME} GTest::gtest)

  # Fill uninitialized Eigen matrices with NaN so that
  # reads of uninitialized coefficients make tests fail deterministically.
  target_compile_definitions(${target} PRIVATE EIGEN_INITIALIZE_MATRICES_BY_NAN)

  if ("${CMAKE_CXX_COMPILER_ID}" STREQUAL "GNU")
    # GCC is not strict enough by default, so enable most of the warnings.
    target_compile_options(${target} PRIVATE
      -Werror=all
      -Werror=extra
      )
    # GCC 15 emits false-positive array-bounds
    # warnings after inlining (see Eigen 3.4 + GCC 15).
    if(CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 15)
      target_compile_options(${target} PRIVATE
        -Wno-array-bounds
        )
    endif()
  endif()

  add_test(NAME ${target} COMMAND ${target})
endfunction()

include_directories(${GTEST_INCLUDE_DIRS})

manif_add_gtest(gtest_misc gtest_misc.cpp)

set(CXX_TEST_TARGETS

  ${CXX_TEST_TARGETS}

  gtest_misc
)

# # R^n tests
add_subdirectory(rn)

# # SO2 tests
add_subdirectory(so2)

# RxSO2 tests
add_subdirectory(rxso2)

# SO3 tests
add_subdirectory(so3)

# RxSO3 tests
add_subdirectory(rxso3)

# SE2 tests
add_subdirectory(se2)

# # SE3 tests
add_subdirectory(se3)

# Sim2 tests
add_subdirectory(sim2)

# Sim3 tests
add_subdirectory(sim3)

# DHu tests
add_subdirectory(dhu)

# SE_2_3 tests
add_subdirectory(se_2_3)

# # SGal3 tests
add_subdirectory(sgal3)

if(NOT MSVC)
  # Bundle tests
  add_subdirectory(bundle)
endif()

find_package(Ceres QUIET)

if(CERES_FOUND)

  message(STATUS "Found ceres_solver, building ceres tests.")
  add_subdirectory(ceres)

else()
  message(STATUS "Could not find ceres_solver, ceres tests will not be built.")
endif()

find_package(autodiff QUIET)

if(autodiff_FOUND)

  message(STATUS "Found autodiff, building autodiff tests.")
  add_subdirectory(autodiff)

else()
  message(STATUS "Could not find autodiff, autodiff tests will not be built.")
endif()

if(NOT DEFINED CMAKE_CXX_STANDARD)
  # Set required C++11 flag
  set_property(TARGET ${CXX_TEST_TARGETS} PROPERTY CXX_STANDARD 11)
endif()
set_property(TARGET ${CXX_TEST_TARGETS} PROPERTY CXX_STANDARD_REQUIRED ON)
set_property(TARGET ${CXX_TEST_TARGETS} PROPERTY CXX_EXTENSIONS OFF)
