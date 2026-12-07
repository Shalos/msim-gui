# msimctl: the command-line client of the editor's socket (msim-editor --listen). Its own program: it links the
# protocol library and the JSON helpers and nothing of the engine or the editor - no graphics, no Vulkan - so that a
# script or an agent can talk to a running editor with a small tool. tests/e2e holds it to that.
add_executable(msimctl main.cpp)
target_link_libraries(msimctl PRIVATE mse_protocol mse_corejson)
if(WIN32)
    target_link_libraries(msimctl PRIVATE shell32)
endif()
target_compile_definitions(msimctl PRIVATE "MSIMCTL_VERSION=\"${PROJECT_VERSION}\"")
mse_set_warnings(msimctl)
