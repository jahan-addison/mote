option(ENABLE_TEST_COVERAGE "Enable test coverage" OFF)

enable_testing()

include(${doctest_SOURCE_DIR}/scripts/cmake/doctest.cmake)

file(GLOB_RECURSE test_sources CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_SOURCE_DIR}/test/*.cc")

# Add a test suite compiled with a C++ standard, such as 17.
function(add_test_suite target output_name standard)
  add_executable(${target} ${test_sources})
  target_link_libraries(${target} PRIVATE mote::mote doctest::doctest)
  set_target_properties(
    ${target}
    PROPERTIES CXX_STANDARD ${standard}
               CXX_STANDARD_REQUIRED ON
               OUTPUT_NAME ${output_name})
  if(MSVC)
    target_compile_definitions(${target} PRIVATE DOCTEST_CONFIG_USE_STD_HEADERS)
  endif()
  doctest_discover_tests(${target} TEST_PREFIX "cpp${standard}/")
endfunction()

add_test_suite(Test_Suite test_suite 17)
add_test_suite(Test_Suite_CPP20 test_suite_cpp20 20)

target_compile_definitions(Test_Suite PRIVATE MOTE_TEST_STANDARD=201703L)
target_compile_definitions(Test_Suite_CPP20 PRIVATE MOTE_TEST_STANDARD=202002L)

if(ENABLE_TEST_COVERAGE)
  message(STATUS "Clang coverage enabled: adding -fprofile-instr-generate")
  target_compile_options(Test_Suite PUBLIC -fprofile-instr-generate
                                           -fcoverage-mapping)
  target_link_options(Test_Suite PUBLIC -fprofile-instr-generate
                      -fcoverage-mapping)

  find_program(LLVM_PROFDATA llvm-profdata)
  find_program(LLVM_COV llvm-cov)

  if(LLVM_PROFDATA AND LLVM_COV)

    add_custom_target(
      coverage
      COMMAND ./test_suite
      COMMAND ${LLVM_PROFDATA} merge -sparse default.profraw -o
              coverage.profdata
      COMMAND
        ${LLVM_COV} show ./test_suite -instr-profile=coverage.profdata
        -show-line-counts-or-regions -show-region-summary=false
        -show-branch-summary=false -output-dir=coverage_report -format=html
        ${CMAKE_SOURCE_DIR}/${PROJECT_NAME}
      WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
      COMMENT "Generating Clang native coverage report...")
  endif()
endif()
