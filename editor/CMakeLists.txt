# The editor. All of its code is in the static library mse_editorlib (namespace mse::editor), so the tests link the
# same code the program runs; the executable msim-editor is main() only.
# Headers are included as "mse/editor/<file>.h"; include/mse/editor is also a private include directory, so a .cpp
# file includes its own header by bare name (the rule of engine/CMakeLists.txt about file names applies here too).
add_library(mse_editorlib STATIC)

target_sources(mse_editorlib
    PRIVATE
        src/agentcommands.cpp
        src/agentdocs.cpp
        src/assetcommands.cpp
        src/bindingcommands.cpp
        src/collideroverlay.cpp
        src/diagramgroups.cpp
        src/commandregistry.cpp
        src/docgen.cpp
        src/editorapp.cpp
        src/editorhost.cpp
        src/editorlayer.cpp
        src/eventlog.cpp
        src/exportcommands.cpp
        src/exporter.cpp
        src/exportpanel.cpp
        src/libraryexporter.cpp
        src/filedialog.cpp
        src/gizmo.cpp
        src/groupcommands.cpp
        src/hierarchypanel.cpp
        src/inspectorpanel.cpp
        src/jacobiancommands.cpp
        src/jacobianpanel.cpp
        src/librarypanel.cpp
        src/statecommands.cpp
        src/statespanel.cpp
        src/mcpserver.cpp
        src/miscpanels.cpp
        src/nodecommands.cpp
        src/nodegraph.cpp
        src/nodepanel.cpp
        src/overlays.cpp
        src/physicscommands.cpp
        src/playback.cpp
        src/playbackcommands.cpp
        src/plotcommands.cpp
        src/plotpanels.cpp
        src/plots.cpp
        src/resultspanels.cpp
        src/rpcserver.cpp
        src/scenecommands.cpp
        src/scriptbridge.cpp
        src/scriptcache.cpp
        src/scriptcommands.cpp
        src/session.cpp
        src/sessioncommands.cpp
        src/simcommands.cpp
        src/transport.cpp
        src/ui/icons.cpp
        src/ui/layout.cpp
        src/ui/modelkinds.cpp
        src/ui/theme.cpp
        src/ui/widgets.cpp
        src/uicommands.cpp
        src/uicontext.cpp
        src/uistate.cpp
        src/undostack.cpp
        src/viewmath.cpp
        src/viewportpanel.cpp
        src/windowbars.cpp
    PUBLIC
        FILE_SET HEADERS
        BASE_DIRS include
        FILES
            include/mse/editor/agentdocs.h
            include/mse/editor/collideroverlay.h
            include/mse/editor/commandregistry.h
            include/mse/editor/diagramgroups.h
            include/mse/editor/docgen.h
            include/mse/editor/editorapp.h
            include/mse/editor/editorhost.h
            include/mse/editor/editorlayer.h
            include/mse/editor/eventlog.h
            include/mse/editor/exporter.h
            include/mse/editor/framehost.h
            include/mse/editor/gizmo.h
            include/mse/editor/librarypanel.h
            include/mse/editor/mcpserver.h
            include/mse/editor/nodegraph.h
            include/mse/editor/playback.h
            include/mse/editor/plots.h
            include/mse/editor/rpcserver.h
            include/mse/editor/sceneoverlay.h
            include/mse/editor/scriptcache.h
            include/mse/editor/session.h
            include/mse/editor/transport.h
            include/mse/editor/uistate.h
            include/mse/editor/undostack.h
)
target_include_directories(mse_editorlib PRIVATE include/mse/editor)
# The widget kit (src/ui) includes the panels' shared header uicontext.h by its bare name.
target_include_directories(mse_editorlib PRIVATE src)

# The editor's own fonts (assets/fonts, with their licenses): Inter SemiBold for headers and the Lucide icons. The
# exported program has neither (the engine's fonts are in engine/CMakeLists.txt).
mse_embed_files(mse_editorlib NAME editorfonts
    FILES
        interSemiBold "${PROJECT_SOURCE_DIR}/assets/fonts/Inter-SemiBold.ttf"
        lucideIcons "${PROJECT_SOURCE_DIR}/assets/fonts/lucide.ttf"
)

# What the program serves to agents (mse/editor/agentdocs.h), embedded at build time: the guide, the skill for agents
# that use the program and its worked examples. An installed program has them without any file.
mse_embed_files(mse_editorlib NAME agentdocuments
    FILES
        agentGuide "${PROJECT_SOURCE_DIR}/docs/agent-guide.md"
        skillBuildSimulation "${PROJECT_SOURCE_DIR}/skills/mse-build-simulation/SKILL.md"
        exampleFourBar "${PROJECT_SOURCE_DIR}/skills/mse-build-simulation/examples/four_bar.jsonl"
        exampleSliderCrank "${PROJECT_SOURCE_DIR}/skills/mse-build-simulation/examples/slider_crank.jsonl"
        exampleFallingBall "${PROJECT_SOURCE_DIR}/skills/mse-build-simulation/examples/falling_ball.jsonl"
        exampleBounceCounter "${PROJECT_SOURCE_DIR}/skills/mse-build-simulation/examples/bounce_counter.lua"
)

# The notices of the third-party code in an exported program (the top-level target mse_notices writes the file): the
# exporter puts the text into every pack and writes it beside an exported program (mse/editor/exporter.h).
mse_embed_files(mse_editorlib NAME exportnotices
    FILES
        thirdPartyNotices "${MSE_NOTICES_FILE}"
)
add_dependencies(mse_editorlib mse_notices)

target_link_libraries(mse_editorlib
    PUBLIC
        mse_engine
        mse_protocol
        msim-core::msim-core
        implot
)
mse_set_warnings(mse_editorlib)

add_executable(msim-editor app/main.cpp)
target_link_libraries(msim-editor PRIVATE mse_editorlib)
mse_set_warnings(msim-editor)
