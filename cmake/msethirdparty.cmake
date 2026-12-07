# Helpers for third-party code under external/.
#
# Third-party code is compiled without warnings (-w) and its headers reach the project's targets as SYSTEM
# include directories, so the project warning level (msewarnings.cmake) applies to the project's code only.

# mse_third_party_library(<name> [INTERFACE]
#     [SOURCES <file>...] [INCLUDES <dir>...] [DEFINITIONS <definition>...] [LINKS <target>...])
# A static (or, with INTERFACE, header-only) library made from third-party sources that have no usable CMake
# build of their own. INCLUDES, DEFINITIONS and LINKS are passed on to the targets that link the library.
function(mse_third_party_library name)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "INTERFACE" "" "SOURCES;INCLUDES;DEFINITIONS;LINKS")
    if(ARG_INTERFACE)
        add_library(${name} INTERFACE)
        set(scope INTERFACE)
    else()
        add_library(${name} STATIC ${ARG_SOURCES})
        set(scope PUBLIC)
        if(MSVC)
            target_compile_options(${name} PRIVATE /w)
        else()
            target_compile_options(${name} PRIVATE -w)
        endif()
    endif()
    target_include_directories(${name} SYSTEM ${scope} ${ARG_INCLUDES})
    target_compile_definitions(${name} ${scope} ${ARG_DEFINITIONS})
    target_link_libraries(${name} ${scope} ${ARG_LINKS})
endfunction()

# mse_third_party_subdirectory(<dir>): add a third-party project that has its own CMake build. Its targets are
# built only when something depends on them, and their include directories are SYSTEM for the targets that use them.
# The -w option is set once for the whole external/ directory (external/CMakeLists.txt).
macro(mse_third_party_subdirectory dir)
    add_subdirectory(${dir} EXCLUDE_FROM_ALL SYSTEM)
endmacro()
