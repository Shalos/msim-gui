# The runtime: the program that plays an exported scene (docs/pack-format.md). All of its code is in the static
# library mse_runtimelib (namespace mse::runtime), so the tests link the same code the program runs; the executable
# msim-runtime is main() only. It is above the engine and beside the editor: it links mse_engine and nothing of the
# editor (tests/boundary: runtime_boundary; tests/unit: runtime_link).
# Headers are included as "mse/runtime/<file>.h"; include/mse/runtime is also a private include directory, so a .cpp
# file includes its own header by bare name (the rule of engine/CMakeLists.txt about file names applies here too).
add_library(mse_runtimelib STATIC)

target_sources(mse_runtimelib
    PRIVATE
        src/player.cpp
        src/playerlayer.cpp
        src/runtimeapp.cpp
    PUBLIC
        FILE_SET HEADERS
        BASE_DIRS include
        FILES
            include/mse/runtime/player.h
            include/mse/runtime/playerlayer.h
            include/mse/runtime/runtimeapp.h
)
target_include_directories(mse_runtimelib PRIVATE include/mse/runtime)

# The notices of the third-party code in the program (the top-level target mse_notices writes the file), for
# --licenses of a program that plays a pack without notices.
mse_embed_files(mse_runtimelib NAME runtimenotices
    FILES
        runtimeNotices "${MSE_NOTICES_FILE}"
)
add_dependencies(mse_runtimelib mse_notices)

target_link_libraries(mse_runtimelib PUBLIC mse_engine)
mse_set_warnings(mse_runtimelib)

# MSE_RUNTIME_STRIP: link msim-runtime without its symbol table. An exported scene is this file with a pack appended,
# so its size is in every export.
if(CMAKE_BUILD_TYPE STREQUAL "Release")
    set(mseRuntimeStripDefault ON)
else()
    set(mseRuntimeStripDefault OFF)
endif()
option(MSE_RUNTIME_STRIP "Link msim-runtime stripped of its symbols (-s)" ${mseRuntimeStripDefault})
# MSE_RUNTIME_STATIC_STDLIB: the C++ runtime inside the program, so that an exported scene needs no libstdc++ of
# the right version on the machine it is passed to.
option(MSE_RUNTIME_STATIC_STDLIB "Link libstdc++ and libgcc statically into msim-runtime" OFF)

add_executable(msim-runtime app/main.cpp)
target_link_libraries(msim-runtime PRIVATE mse_runtimelib)
mse_set_warnings(msim-runtime)
# The link map says which objects of which libraries are in the program: the test runtime_link reads it.
if(MSVC)
    target_link_options(msim-runtime PRIVATE "/MAP:${CMAKE_CURRENT_BINARY_DIR}/msim-runtime.map")
else()
    target_link_options(msim-runtime PRIVATE "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/msim-runtime.map")
    if(MSE_RUNTIME_STRIP)
        target_link_options(msim-runtime PRIVATE -s)
    endif()
    if(MSE_RUNTIME_STATIC_STDLIB)
        target_link_options(msim-runtime PRIVATE -static-libstdc++ -static-libgcc)
    endif()
endif()

# A built editor always has its runtime beside it: export.runtime takes the program from there.
add_custom_command(TARGET msim-runtime POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E make_directory "$<TARGET_FILE_DIR:msim-editor>"
    COMMAND "${CMAKE_COMMAND}" -E copy "$<TARGET_FILE:msim-runtime>" "$<TARGET_FILE_DIR:msim-editor>/$<TARGET_FILE_NAME:msim-runtime>"
    COMMENT "Copying msim-runtime next to msim-editor"
    VERBATIM
)
add_dependencies(msim-editor msim-runtime)
