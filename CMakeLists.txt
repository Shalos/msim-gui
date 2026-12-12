cmake_minimum_required(VERSION 3.28)

project(msim-gui VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# Required so the shared msim_sdk library links cleanly against static engine and third-party archives on Linux/Unix.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

option(MSE_BUILD_TESTS "Build the test programs" OFF)
option(MSE_WARNINGS_AS_ERRORS "Treat compiler warnings in the project's own targets as errors" OFF)
option(MSE_WINDOW_TESTS "Register the tests of label \"window\", which open a window on the current display (CI sets it)" OFF)
option(MSE_GPU_TESTS "Register every render test again under the label \"gpu\": on a discrete GPU, validation required, goldens not compared (docs/testing.md)" OFF)
option(MSE_ENABLE_VALIDATION "Request the Vulkan validation layer by default (MSE_VK_VALIDATION=0/1 overrides at run time)" OFF)

# Sanitizers (tools/sanitize.sh runs the builds): every target compiled here is instrumented - third-party code and
# msim-core included, so that the sanitizer sees every allocation and every access. A sanitized program runs several
# times slower: MSE_TEST_TIMEOUT_SCALE multiplies every test's time limit (1 in a normal build).
set(MSE_SANITIZE "" CACHE STRING "Sanitizers for every target: empty (none), address,undefined, or thread")
set(MSE_TEST_TIMEOUT_SCALE 1 CACHE STRING "Factor on the time limit of every test (for sanitizer builds)")
if(MSE_SANITIZE)
    if(NOT MSE_SANITIZE MATCHES "^(address,undefined|address|undefined|thread)$")
        message(FATAL_ERROR "MSE_SANITIZE is '${MSE_SANITIZE}': use address,undefined, address, undefined or thread")
    endif()
    if(MSVC)
        if(NOT MSE_SANITIZE STREQUAL "address")
            message(FATAL_ERROR "MSE_SANITIZE is '${MSE_SANITIZE}': MSVC supports only 'address'")
        endif()
        add_compile_options(/fsanitize=address)
    else()
        # a finding stops the program (status non-zero), so that a test cannot pass over it
        add_compile_options(-fsanitize=${MSE_SANITIZE} -fno-sanitize-recover=all -fno-omit-frame-pointer)
        add_link_options(-fsanitize=${MSE_SANITIZE})
    endif()
endif()
# libFuzzer targets (tests/fuzz): the whole build gets the fuzzer's coverage instrumentation.
option(MSE_BUILD_FUZZERS "Build the libFuzzer targets of tests/fuzz (Clang, with MSE_SANITIZE)" OFF)
if(MSE_BUILD_FUZZERS)
    if(MSVC OR NOT CMAKE_CXX_COMPILER_ID STREQUAL "Clang" OR NOT MSE_SANITIZE)
        message(FATAL_ERROR "MSE_BUILD_FUZZERS needs Clang and MSE_SANITIZE (address,undefined)")
    endif()
    add_compile_options(-fsanitize=fuzzer-no-link)
endif()
if(NOT MSE_TEST_TIMEOUT_SCALE MATCHES "^[1-9][0-9]*$")
    message(FATAL_ERROR "MSE_TEST_TIMEOUT_SCALE is '${MSE_TEST_TIMEOUT_SCALE}': use a whole number from 1")
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(msewarnings)
include(msethirdparty)
include(mseshaders)

# msim-core: the simulation library, and through it mathlib, at the version msim-core pins.
# Pinned to a release tag. To build against local checkouts instead, configure with
# -DFETCHCONTENT_SOURCE_DIR_MSIM_CORE=<path to msim-core> (and -DFETCHCONTENT_SOURCE_DIR_MATHLIB=<path to mathlib>)
include(FetchContent)
FetchContent_Declare(msim_core
    GIT_REPOSITORY https://github.com/Shalos/msim-core.git
    GIT_TAG v0.7.1
)
FetchContent_MakeAvailable(msim_core)

# Third-party libraries (git submodules under external/).
add_subdirectory(external)

# The notices of the third-party code in the exported program (target mse_notices): generated from the table of
# docs/third-party.md and the license files it names by cmake/msenotices.cmake. The editor embeds the text for its
# packs, the runtime program for --licenses; both depend on the target.
set(MSE_NOTICES_FILE "${CMAKE_BINARY_DIR}/generated/THIRD-PARTY-NOTICES.txt")
add_custom_command(
    OUTPUT "${MSE_NOTICES_FILE}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_BINARY_DIR}/generated"
    COMMAND "${CMAKE_COMMAND}"
        "-DTABLE=${PROJECT_SOURCE_DIR}/docs/third-party.md"
        "-DSOURCE_DIR=${PROJECT_SOURCE_DIR}"
        "-DMSIM_CORE_DIR=${msim_core_SOURCE_DIR}"
        "-DMATHLIB_DIR=${mathlib_SOURCE_DIR}"
        "-DOUTPUT=${MSE_NOTICES_FILE}"
        -P "${PROJECT_SOURCE_DIR}/cmake/msenotices.cmake"
    DEPENDS "${PROJECT_SOURCE_DIR}/docs/third-party.md" "${PROJECT_SOURCE_DIR}/cmake/msenotices.cmake" "${PROJECT_SOURCE_DIR}/docs/licenses/lua.txt" "${PROJECT_SOURCE_DIR}/LICENSE"
    COMMENT "Writing the third-party notices"
    VERBATIM
)
add_custom_target(mse_notices DEPENDS "${MSE_NOTICES_FILE}")

# The project's own targets.
add_subdirectory(protocol)
add_subdirectory(engine)
add_subdirectory(editor)
add_subdirectory(runtime)
add_subdirectory(msimctl)

if(MSE_BUILD_TESTS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt")
    enable_testing()
    add_subdirectory(tests)
endif()
if(MSE_BUILD_FUZZERS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/fuzz/CMakeLists.txt")
    add_subdirectory(tests/fuzz)
endif()
