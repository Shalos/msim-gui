# Third-party libraries: git submodules pinned to release tags (docs/third-party.md lists version, license, purpose).
# Nothing below external/ is edited; everything is configured from here. Tests, examples, documentation and install
# rules of the third-party projects are switched off to keep build time down.

# Third-party code is compiled without warnings; the project warning level applies to the project's own code only.
if(MSVC)
    add_compile_options(/w)
else()
    add_compile_options(-w)
endif()

# Let the plain variables below override option() in third-party projects that ask for an old CMake version.
set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
set(BUILD_SHARED_LIBS OFF)

# Vulkan-Headers: Vulkan C and C++ (vulkan.hpp) headers. No Vulkan SDK is needed; the loader libvulkan.so.1 is opened
# at run time. Declared before nvrhi, which uses the existing Vulkan::Headers target instead of fetching its own copy.
set(VULKAN_HEADERS_ENABLE_TESTS OFF)
set(VULKAN_HEADERS_ENABLE_INSTALL OFF)
set(VULKAN_HEADERS_ENABLE_MODULE OFF)
mse_third_party_subdirectory(Vulkan-Headers)

# nvrhi: rendering hardware interface, Vulkan back end, with its validation layer wrapper.
set(NVRHI_BUILD_SHARED OFF)
set(NVRHI_INSTALL OFF)
set(NVRHI_BUILD_TESTS OFF)
set(NVRHI_WITH_VALIDATION ON)
set(NVRHI_WITH_VULKAN ON)
set(NVRHI_WITH_DX11 OFF)
set(NVRHI_WITH_DX12 OFF)
set(NVRHI_WITH_NVAPI OFF)
set(NVRHI_WITH_RTXMU OFF)
set(NVRHI_WITH_AFTERMATH OFF)
set(NVRHI_FETCH_VULKAN_HEADERS OFF)
mse_third_party_subdirectory(nvrhi)
# The Vulkan back end uses functions of nvrhi's common library, but nvrhi's CMake does not say so; without this the
# static libraries can end up in the wrong order on the link line.
target_link_libraries(nvrhi_vk INTERFACE nvrhi)

# GLFW: windows and input (X11 and Wayland). Not used in headless mode.
set(GLFW_BUILD_EXAMPLES OFF)
set(GLFW_BUILD_TESTS OFF)
set(GLFW_BUILD_DOCS OFF)
set(GLFW_INSTALL OFF)
mse_third_party_subdirectory(glfw)

# glslang: GLSL to SPIR-V compiler, built as a build-time tool (target glslang-standalone) for mse_add_shaders.
# The SPIR-V optimizer (which would need SPIRV-Tools) and HLSL input are off.
set(ENABLE_OPT OFF)
set(ENABLE_HLSL OFF)
set(ENABLE_GLSLANG_BINARIES ON)
set(GLSLANG_TESTS OFF)
set(GLSLANG_ENABLE_INSTALL OFF)
set(BUILD_EXTERNAL OFF)
mse_third_party_subdirectory(glslang)

# glm: header-only vector and matrix mathematics for rendering.
mse_third_party_library(glm INTERFACE
    INCLUDES "${CMAKE_CURRENT_SOURCE_DIR}/glm"
)

# EnTT: entity-component registry of the scene (header-only).
mse_third_party_library(entt INTERFACE
    INCLUDES "${CMAKE_CURRENT_SOURCE_DIR}/entt/src"
)

# nlohmann/json: JSON values and the JSON parser (header-only). The project parses without exceptions and reads values
# through the non-throwing helpers of engine/include/mse/core/json.h.
mse_third_party_library(nlohmann_json INTERFACE
    INCLUDES "${CMAKE_CURRENT_SOURCE_DIR}/json/include"
)

# stb: stb_image (PNG and JPEG read) and stb_image_write (PNG write). Implementation in src/stb_impl.c.
mse_third_party_library(stb
    SOURCES src/stb_impl.c
    INCLUDES "${CMAKE_CURRENT_SOURCE_DIR}/stb"
)

# cgltf: glTF 2.0 parser (single header). Implementation in src/cgltf_impl.c.
mse_third_party_library(cgltf
    SOURCES src/cgltf_impl.c
    INCLUDES "${CMAKE_CURRENT_SOURCE_DIR}/cgltf"
)

# Lua 5.4: the scripting language of the script module, built from its sources as C (errors are longjmp, never C++
# exceptions; engine/src/script is written for that). Left out on purpose: lua.c (the interpreter), linit.c
# (luaL_openlibs), and the libraries a sandboxed script never gets - liolib.c, loslib.c, loadlib.c, ldblib.c: their
# code is not in the programs at all. ltests.c and onelua.c are Lua's own test and one-file builds.
# luai_makeseed is Lua's documented hook for the seed of its string hashes; its default mixes the time of day and
# addresses, which would make the order of pairs() differ from run to run. A constant makes a script's run
# repeatable (the simulation's results are compared bit for bit). The public headers are copied into a directory
# of their own, so that Lua's internal headers (lstate.h, lstring.h, ...) are on no include path.
set(MSE_LUA_SOURCES
    lapi.c lauxlib.c lbaselib.c lcode.c lcorolib.c lctype.c ldebug.c ldo.c ldump.c lfunc.c lgc.c llex.c lmathlib.c
    lmem.c lobject.c lopcodes.c lparser.c lstate.c lstring.c lstrlib.c ltable.c ltablib.c ltm.c lundump.c lutf8lib.c
    lvm.c lzio.c
)
list(TRANSFORM MSE_LUA_SOURCES PREPEND lua/)
foreach(header lua.h luaconf.h lualib.h lauxlib.h)
    configure_file(lua/${header} "${CMAKE_CURRENT_BINARY_DIR}/lua-include/${header}" COPYONLY)
endforeach()
mse_third_party_library(lua
    SOURCES ${MSE_LUA_SOURCES}
    INCLUDES "${CMAKE_CURRENT_BINARY_DIR}/lua-include"
)
if(MSVC)
    # MSVC does not accept function-like macro definitions on the command line (-Dluai_makeseed(L)=...);
    # force-include a generated header instead without modifying external/lua/.
    file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/lua_seed_override.h"
        CONTENT "#ifndef luai_makeseed\n#define luai_makeseed(L) 0x6d736531u\n#endif\n"
    )
    target_compile_options(lua PRIVATE "/FI${CMAKE_CURRENT_BINARY_DIR}/lua_seed_override.h")
else()
    # (a compile option, not a definition: CMake drops function-like macros from target_compile_definitions)
    target_compile_options(lua PRIVATE "-Dluai_makeseed(L)=0x6d736531u")
endif()
if(UNIX)
    # _setjmp/_longjmp for errors (no signal mask saved with every protected call)
    target_compile_definitions(lua PRIVATE LUA_USE_POSIX)
endif()

# Dear ImGui (docking branch). The platform and renderer back ends are the project's own (engine/src/app and
# engine/src/render), so none of imgui/backends is compiled.
mse_third_party_library(imgui
    SOURCES
        imgui/imgui.cpp
        imgui/imgui_demo.cpp
        imgui/imgui_draw.cpp
        imgui/imgui_tables.cpp
        imgui/imgui_widgets.cpp
        imgui/misc/cpp/imgui_stdlib.cpp
    INCLUDES "${CMAKE_CURRENT_SOURCE_DIR}/imgui"
    DEFINITIONS IMGUI_DISABLE_OBSOLETE_FUNCTIONS
)

# ImPlot: plots for Dear ImGui.
mse_third_party_library(implot
    SOURCES
        implot/implot.cpp
        implot/implot_items.cpp
    INCLUDES "${CMAKE_CURRENT_SOURCE_DIR}/implot"
    LINKS imgui
)

# Jolt Physics: collision shapes, the narrow phase (GJK/EPA, supporting faces, manifolds) and shape queries of the
# physics module. Built by its own CMake (JoltPhysics/Build; target Jolt); its unit tests, samples and viewer are
# only built when Jolt is the top-level project. The settings and their reasons are in docs/third-party.md. In short:
# the baseline instruction set of the processor and no fused multiply-add, so that Jolt asks for no compiler option
# that would change the arithmetic of the targets that link it; single precision; none of the parts that are not used
# (debug renderer, profiler, object stream, compute back ends); C++ RTTI on, because project classes derive from
# Jolt's interfaces; exceptions off (Jolt throws nothing). Asserts follow NDEBUG: on in a Debug build.
# The variables have general names (USE_AVX, ENABLE_INSTALL, ...): the block keeps them away from everything else.
block()
    set(USE_SSE4_1 OFF)
    set(USE_SSE4_2 OFF)
    set(USE_AVX OFF)
    set(USE_AVX2 OFF)
    set(USE_AVX512 OFF)
    set(USE_LZCNT OFF)
    set(USE_TZCNT OFF)
    set(USE_F16C OFF)
    set(USE_FMADD OFF)
    set(CROSS_PLATFORM_DETERMINISTIC ON)
    set(DOUBLE_PRECISION OFF)
    set(INTERPROCEDURAL_OPTIMIZATION OFF)
    set(OVERRIDE_CXX_FLAGS OFF)
    set(GENERATE_DEBUG_SYMBOLS OFF)
    set(ENABLE_ALL_WARNINGS OFF)
    set(FLOATING_POINT_EXCEPTIONS_ENABLED OFF)
    set(USE_ASSERTS OFF)
    set(CPP_RTTI_ENABLED ON)
    set(CPP_EXCEPTIONS_ENABLED OFF)
    set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF)
    set(DEBUG_RENDERER_IN_DISTRIBUTION OFF)
    set(PROFILER_IN_DEBUG_AND_RELEASE OFF)
    set(PROFILER_IN_DISTRIBUTION OFF)
    set(ENABLE_OBJECT_STREAM OFF)
    set(JPH_USE_DX12 OFF)
    set(JPH_USE_VK OFF)
    set(JPH_USE_MTL OFF)
    set(JPH_USE_CPU_COMPUTE OFF)
    set(ENABLE_INSTALL OFF)
    set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF)
    mse_third_party_subdirectory(JoltPhysics/Build)
endblock()
# Jolt's CMake hands -msse2 -mfpmath=sse -pthread (what x86-64 does anyway) to the targets that link it. No
# instruction-set or floating-point option may reach a project target through a library - the simulation's results
# are compared bit for bit - so the list is emptied, whatever a later version of Jolt puts there. The definitions
# stay: the headers must see what the library was compiled with (JPH::RegisterTypes checks it at run time).
set_target_properties(Jolt PROPERTIES INTERFACE_COMPILE_OPTIONS "")
get_target_property(MSE_JOLT_DEFINITIONS Jolt INTERFACE_COMPILE_DEFINITIONS)
if(MSE_JOLT_DEFINITIONS MATCHES "JPH_USE_|JPH_DOUBLE_PRECISION")
    message(FATAL_ERROR "Jolt was configured with an instruction set, a compute back end or double precision "
        "(${MSE_JOLT_DEFINITIONS}): a cached variable overrides the settings of external/CMakeLists.txt")
endif()
message(STATUS "Jolt: definitions for its users: ${MSE_JOLT_DEFINITIONS}")
