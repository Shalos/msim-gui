# mse_engine: the engine library. Modules (docs/architecture.md): core <- scene <- asset <- render <- app.
# Public headers are included as "mse/<module>/<file>.h". Each module directory is also a private include directory, so
# a .cpp file includes its own header by bare name; file names are therefore unique within the library and never the
# name of a C library header (time.h, assert.h, math.h, ...).
add_library(mse_engine STATIC)

target_sources(mse_engine
    PRIVATE
        src/core/args.cpp
        src/core/asserts.cpp
        src/core/checksum.cpp
        src/core/events.cpp
        src/core/expression.cpp
        src/core/fileio.cpp
        src/core/filesource.cpp
        src/core/frametime.cpp
        src/core/input.cpp
        src/core/json.cpp
        src/core/keycodes.cpp
        src/core/layer.cpp
        src/core/layerstack.cpp
        src/core/log.cpp
        src/core/netsocket.cpp
        src/core/pack.cpp
        src/core/uuid.cpp
        src/core/version.cpp
        src/core/window.cpp
        src/scene/attachment.cpp
        src/scene/blockrules.cpp
        src/scene/fieldbinding.cpp
        src/scene/gravity.cpp
        src/scene/reflection.cpp
        src/scene/scene.cpp
        src/scene/scenebinary.cpp
        src/scene/scenefile.cpp
        src/scene/scenevalidation.cpp
        src/scene/signalports.cpp
        src/scene/state.cpp
        src/scene/blockwidths.cpp
        src/asset/assetregistry.cpp
        src/asset/gltfimport.cpp
        src/asset/hdrimage.cpp
        src/asset/imagedata.cpp
        src/asset/meshdata.cpp
        src/asset/modelasset.cpp
        src/asset/modelinstance.cpp
        src/asset/meshprimitives.cpp
        src/analysis/blockplan.cpp
        src/analysis/blockrun.cpp
        src/analysis/mqttclient.cpp
        src/analysis/outputformat.cpp
        src/analysis/ros2client.cpp
        src/analysis/signals.cpp
        src/analysis/spectrum.cpp
        src/sim/bindings.cpp
        src/sim/contactresponse.cpp
        src/sim/forcerun.cpp
        src/sim/jacobian.cpp
        src/sim/modelbuild.cpp
        src/sim/modelcheck.cpp
        src/sim/recording.cpp
        src/sim/resultsfile.cpp
        src/sim/simrunner.cpp
        src/sim/stateops.cpp
        src/script/apibase.cpp
        src/script/apieditor.cpp
        src/script/apiinput.cpp
        src/script/apilog.cpp
        src/script/apimath.cpp
        src/script/apiphysics.cpp
        src/script/apiresults.cpp
        src/script/apiscene.cpp
        src/script/apisim.cpp
        src/script/binding.cpp
        src/script/blockscript.cpp
        src/script/luastate.cpp
        src/script/runstate.cpp
        src/script/scriptapi.cpp
        src/script/scriptcheck.cpp
        src/script/scriptdocs.cpp
        src/script/scripthost.cpp
        src/script/scriptrun.cpp
        src/physics/colliderbuild.cpp
        src/physics/collidershape.cpp
        src/physics/contact.cpp
        src/physics/debuglines.cpp
        src/physics/joltsetup.cpp
        src/physics/physicsquery.cpp
        src/physics/physicsworld.cpp
        src/app/application.cpp
        src/app/imguiplatform.cpp
        src/app/theme.cpp
        src/app/uifont.cpp
        src/render/devicemanager.cpp
        src/render/environmentmaps.cpp
        src/render/framegraph.cpp
        src/render/gpucache.cpp
        src/render/image.cpp
        src/render/imguirenderer.cpp
        src/render/mechanismoverlay.cpp
        src/render/mechanismshapes.cpp
        src/render/renderquality.cpp
        src/render/orbitcamera.cpp
        src/render/overlay.cpp
        src/render/readback.cpp
        src/render/renderpasses.cpp
        src/render/rendertarget.cpp
        src/render/scenerenderer.cpp
        src/render/shadingmath.cpp
        src/render/shadowmap.cpp
        src/render/shaderlibrary.cpp
    PUBLIC
        FILE_SET HEADERS
        BASE_DIRS include
        FILES
            include/mse/core/args.h
            include/mse/core/asserts.h
            include/mse/core/checksum.h
            include/mse/core/events.h
            include/mse/core/expression.h
            include/mse/core/fileio.h
            include/mse/core/filesource.h
            include/mse/core/frametime.h
            include/mse/core/input.h
            include/mse/core/json.h
            include/mse/core/keycodes.h
            include/mse/core/layer.h
            include/mse/core/layerstack.h
            include/mse/core/log.h
            include/mse/core/netsocket.h
            include/mse/core/pack.h
            include/mse/core/uuid.h
            include/mse/core/version.h
            include/mse/core/window.h
            include/mse/scene/attachment.h
            include/mse/scene/blockrules.h
            include/mse/scene/fieldbinding.h
            include/mse/scene/components.h
            include/mse/scene/gravity.h
            include/mse/scene/reflection.h
            include/mse/scene/scene.h
            include/mse/scene/scenefile.h
            include/mse/scene/scenevalidation.h
            include/mse/scene/signalports.h
            include/mse/scene/state.h
            include/mse/scene/blockwidths.h
            include/mse/asset/assetregistry.h
            include/mse/asset/gltfimport.h
            include/mse/asset/hdrimage.h
            include/mse/asset/imagedata.h
            include/mse/asset/meshdata.h
            include/mse/asset/modelasset.h
            include/mse/asset/modelinstance.h
            include/mse/asset/meshprimitives.h
            include/mse/analysis/blockplan.h
            include/mse/analysis/blockrun.h
            include/mse/analysis/mqttclient.h
            include/mse/analysis/outputformat.h
            include/mse/analysis/ros2client.h
            include/mse/analysis/signals.h
            include/mse/analysis/spectrum.h
            include/mse/sim/bindings.h
            include/mse/sim/contactresponse.h
            include/mse/sim/forcerun.h
            include/mse/sim/jacobian.h
            include/mse/sim/modelbuild.h
            include/mse/sim/modelcheck.h
            include/mse/sim/recording.h
            include/mse/sim/resultsfile.h
            include/mse/sim/simhooks.h
            include/mse/sim/simrunner.h
            include/mse/sim/stateops.h
            include/mse/script/blockscript.h
            include/mse/script/scriptapi.h
            include/mse/script/scriptcheck.h
            include/mse/script/scripthost.h
            include/mse/script/scriptrun.h
            include/mse/physics/collidercheck.h
            include/mse/physics/contact.h
            include/mse/physics/debuglines.h
            include/mse/physics/physicsworld.h
            include/mse/app/application.h
            include/mse/app/imguiplatform.h
            include/mse/app/theme.h
            include/mse/app/uifont.h
            include/mse/render/devicemanager.h
            include/mse/render/environmentmaps.h
            include/mse/render/framegraph.h
            include/mse/render/gpucache.h
            include/mse/render/image.h
            include/mse/render/imguirenderer.h
            include/mse/render/mechanismoverlay.h
            include/mse/render/mechanismshapes.h
            include/mse/render/renderquality.h
            include/mse/render/orbitcamera.h
            include/mse/render/overlay.h
            include/mse/render/readback.h
            include/mse/render/renderpasses.h
            include/mse/render/rendertarget.h
            include/mse/render/scenerenderer.h
            include/mse/render/shadingmath.h
            include/mse/render/shadowmap.h
            include/mse/render/shaderlibrary.h
)

target_include_directories(mse_engine PRIVATE include/mse/core include/mse/scene include/mse/asset include/mse/render include/mse/app)
target_include_directories(mse_engine PRIVATE include/mse/sim include/mse/analysis src/sim)
target_include_directories(mse_engine PRIVATE include/mse/physics src/physics)
target_include_directories(mse_engine PRIVATE include/mse/script src/script)
# The version of the msim-core the programs are built with (the pinned tag, or a local checkout given by
# FETCHCONTENT_SOURCE_DIR_MSIM_CORE), read from its project() line for "--version" of the editor and the runtime.
file(STRINGS "${msim_core_SOURCE_DIR}/CMakeLists.txt" msimCoreProjectLine REGEX "^project\\(msim-core VERSION [0-9]+\\.[0-9]+\\.[0-9]+")
string(REGEX REPLACE "^project\\(msim-core VERSION ([0-9]+\\.[0-9]+\\.[0-9]+).*" "\\1" MSE_MSIM_CORE_VERSION "${msimCoreProjectLine}")
if(NOT MSE_MSIM_CORE_VERSION MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+$")
    message(FATAL_ERROR "cannot read msim-core's version from ${msim_core_SOURCE_DIR}/CMakeLists.txt")
endif()
message(STATUS "msim-gui is built with msim-core ${MSE_MSIM_CORE_VERSION} from ${msim_core_SOURCE_DIR}")
set_source_files_properties(src/core/version.cpp PROPERTIES COMPILE_DEFINITIONS "MSE_VERSION=\"${PROJECT_VERSION}\";MSE_MSIM_CORE_VERSION=\"${MSE_MSIM_CORE_VERSION}\"")
# The compiled default of "ask for Vulkan validation" (the environment variable MSE_VK_VALIDATION overrides it).
set_source_files_properties(src/render/devicemanager.cpp PROPERTIES
    COMPILE_DEFINITIONS "MSE_ENABLE_VALIDATION_DEFAULT=$<BOOL:${MSE_ENABLE_VALIDATION}>")

# The fonts of the user interface (assets/fonts, with their license), embedded at build time: no file is read at run
# time.
mse_embed_files(mse_engine NAME uifonts
    FILES
        interRegular "${PROJECT_SOURCE_DIR}/assets/fonts/Inter-Regular.ttf"
        liberationMonoRegular "${PROJECT_SOURCE_DIR}/assets/fonts/LiberationMono-Regular.ttf"
)

# The engine's own shaders (GLSL, compiled to SPIR-V and embedded at build time).
mse_add_shaders(mse_engine NAME engineshaders
    SOURCES
        shaders/imgui.vert
        shaders/imgui.frag
        shaders/scene.vert
        shaders/prepass.frag
        shaders/prepassdepth.frag
        shaders/pbr.frag
        shaders/fullscreen.vert
        shaders/fullscreenfar.vert
        shaders/tonemap.frag
        shaders/fxaa.frag
        shaders/shadow.vert
        shaders/shadow.frag
        shaders/ssao.frag
        shaders/ssaoblur.frag
        shaders/sky.frag
        shaders/skyms.frag
        shaders/iblcube.frag
        shaders/iblirradiance.frag
        shaders/iblprefilter.frag
        shaders/iblbrdf.frag
        shaders/entityid.frag
        shaders/overlay.vert
        shaders/overlay.frag
        shaders/overlayid.frag
        shaders/outline.frag
        shaders/debugids.frag
        shaders/debugview.frag
    INCLUDES
        shaders/scene.glsl
        shaders/shading.glsl
        shaders/lighting.glsl
        shaders/ibl.glsl
        shaders/sky.glsl
)

# nvrhi's and Dear ImGui's types are part of the public headers, as is the JSON value type (mse::Json is
# nlohmann's ordered_json). The Vulkan headers, GLFW, stb and cgltf stay private: the rest of the program reaches the device
# only through nvrhi.
target_link_libraries(mse_engine
    PUBLIC
        nvrhi
        imgui
        nlohmann_json
        entt
        glm
    PRIVATE
        nvrhi_vk
        Vulkan::Headers
        glfw
        stb
        cgltf
        ${CMAKE_DL_LIBS}
)
# The simulation itself: the sim module builds msim-core's models and steps them. Only its sources include msim-core's
# headers (the public headers of mse/sim do not), so the engine's users need the library, not its include path.
target_link_libraries(mse_engine PRIVATE msim-core::msim-core)
# Collision detection: the physics module's sources use Jolt Physics. No public header of the engine includes a Jolt
# header, so the engine's users need the library, not its include path or its definitions.
target_link_libraries(mse_engine PRIVATE Jolt)
# Scripting: the script module's sources use Lua (built as C in external/). No public header of the engine includes
# a header of Lua, so the engine's users need the library, not its include path.
target_link_libraries(mse_engine PRIVATE lua)
if(WIN32)
    target_link_libraries(mse_engine PRIVATE ws2_32)
endif()
mse_set_warnings(mse_engine)
