#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/json.h"
#include "mse/render/mechanismoverlay.h"
#include "mse/render/orbitcamera.h"
#include "mse/render/renderquality.h"
#include "mse/render/scenerenderer.h"
#include "mse/scene/components.h"
#include "mse/sim/jacobian.h"

// The state of the user interface that is not part of the document: which panels are open, the viewport's camera,
// the gizmo, the overlays, the recent files, and what the last frame showed (the items of the panels with their
// rectangles, by name). It is plain data without Dear ImGui: commands (ui.*, view.*) change it, also in a program
// that draws no frames; the panels read it and draw accordingly. Nothing in it belongs to the model file.
namespace mse::editor
{
    enum class PanelId : uint8_t
    {
        HIERARCHY,
        INSPECTOR,
        VIEWPORT,
        ASSETS,
        CONSOLE,
        HISTORY,
        NODES,
        TIMELINE,
        PLOT_1,
        PLOT_2,
        PLOT_3,
        PLOT_4,
        SPECTRUM,
        POINTS,
        GRAPHICS,
        JACOBIAN,
        STATES,
        LIBRARY,
        EXPORT
    };
    inline constexpr uint32_t PanelCount = 19;
    // The plot panels: PLOT_1 and the MaxPlots - 1 values of PanelId after it.
    inline constexpr uint32_t MaxPlots = 4;
    // Most scope blocks that get a plot window (in scene order); the others are listed by scope.list without one.
    inline constexpr uint32_t MaxScopeTabs = 8;

    struct PanelInfo
    {
        // Name in commands and item names: lower case.
        const char* Name = "";
        // Title of the window.
        const char* Title = "";
        // The window's identity for Dear ImGui: "<Title>###<Name>", so that a title can change without losing a
        // saved layout (the layout is kept by this identity).
        const char* Window = "";
        // Open in the default layout.
        bool OpenByDefault = true;
    };

    // The panels in the order of PanelId.
    std::span<const PanelInfo> getPanels();
    // False if there is no panel of that name.
    bool findPanel(std::string_view name, PanelId& panel);
    // A panel the editor had and no longer has, and where its controls are now; false for any other name.
    bool findRemovedPanel(std::string_view name, std::string_view& replacement);

    // --- the viewport's camera ---

    // The camera of the viewport: the engine's orbit camera (mse/render/orbitcamera.h), which the exported
    // program uses too. It is never part of the document.
    using EditorCamera = OrbitCamera;

    // Its limits and the operations on it, under the names the editor has always used.
    using mse::focusCamera;
    using mse::MaxCameraDistance;
    using mse::MaxCameraFieldOfView;
    using mse::MaxCameraPitch;
    using mse::MinCameraDistance;
    using mse::MinCameraFieldOfView;
    using mse::orbitCamera;
    using mse::panCamera;
    using mse::zoomCamera;

    enum class SnapView : uint8_t
    {
        // from +Z: X to the right, Y up
        XY,
        // from -Z: X to the left, Y up
        XY_BACK,
        // from +X: Z to the left, Y up
        YZ,
        // from -X: Z to the right, Y up
        YZ_BACK,
        // from +Y (above): X to the right, Z towards the viewer
        XZ,
        // from -Y (below): X to the right, Z away from the viewer
        XZ_BACK
    };

    // getOrbitRotation, getOrbitPosition, getOrbitViewHeight and makeOrbitView of the viewport's camera.
    inline Quat getCameraRotation(const EditorCamera& camera)
    {
        return getOrbitRotation(camera);
    }
    inline Vec3 getCameraPosition(const EditorCamera& camera)
    {
        return getOrbitPosition(camera);
    }
    inline double getCameraViewHeight(const EditorCamera& camera)
    {
        return getOrbitViewHeight(camera);
    }
    inline RenderView makeEditorView(const EditorCamera& camera, double aspect)
    {
        return makeOrbitView(camera, aspect);
    }
    void snapCamera(EditorCamera& camera, SnapView view);

    // --- gizmo, overlays, display ---

    enum class GizmoOperation : uint8_t
    {
        NONE,
        TRANSLATE,
        ROTATE,
        SCALE
    };

    enum class GizmoSpace : uint8_t
    {
        WORLD,
        LOCAL
    };

    struct GizmoSettings
    {
        GizmoOperation Operation = GizmoOperation::TRANSLATE;
        GizmoSpace Space = GizmoSpace::WORLD;
        bool Snap = false;
        // Steps of a snapped drag: a length, an angle in radians (15 degrees), a factor.
        double TranslateSnap = 0.1;
        double RotateSnap = 0.2617993877991494;
        double ScaleSnap = 0.1;
    };

    // Default opacity of simplified element shapes (joints, points of interest, attachment points) attached to
    // meshed bodies when rendering in Meshes mode (matches DefaultMeshedElementOpacity).
    inline constexpr double DefaultMeshShapesOpacity = 0.0;

    struct ViewportOverlays
    {
        bool Grid = true;
        // The axes of every body.
        bool Axes = true;
        // Joints, drivers, spring-dampers, points of interest, lights and cameras (with the shapes: their shapes; a
        // driver keeps its glyph).
        bool Glyphs = true;
        // With Glyphs: lights and cameras too. Off, the viewport draws the mechanism as the exported program does
        // (which never draws lights and cameras).
        bool SceneGlyphs = true;
        // Lines from a body's origin to the points its joints, spring-dampers and points of interest use; with the
        // shapes, the bodies' bars, plates and blocks.
        bool Links = true;
        // How the mechanism is drawn: MESHES (body meshes + simplified shapes for meshless bodies and mechanism
        // elements), SHAPES (simplified blocky mechanism shapes, suppressing body meshes), WIRES (stick-and-glyph
        // wireframe overlay, suppressing body meshes) or BOTH; never AUTO or OFF here (Axes, Glyphs and Links switch
        // its parts off). Glyphs and Links switch the shapes of the elements and of the bodies as they switch their
        // wires.
        MechanismMode Mechanism = MechanismMode::MESHES;
        // Opacity [0, 1] of simplified element shapes attached to meshed bodies in Meshes mode (0 hides them).
        double MeshShapesOpacity = DefaultMeshShapesOpacity;
        // The outline of the selection.
        bool Outline = true;
        bool Gizmo = true;
        // The paths of the points of interest during a run and a playback: the last TrailSamples samples up to
        // the one shown.
        bool Trails = true;
        uint32_t TrailSamples = 200;
        // The wireframes of the colliders: of the document, during a run where the simulation has them, during a
        // playback at the sample shown. On by default: a scene without colliders shows nothing more for it.
        bool Colliders = true;
        // The points and normals of the contacts during a run and a playback.
        bool Contacts = true;
    };
    // Longest trail, in samples (a polyline per point of interest and frame).
    inline constexpr uint32_t MaxTrailSamples = 5000;

    enum class DebugView : uint8_t
    {
        FINAL,
        AMBIENT_OCCLUSION,
        NORMALS,
        SHADOW_CASCADES,
        ENTITY_IDS
    };

    enum class RotationDisplay : uint8_t
    {
        EULER,
        QUATERNION
    };

    // --- what Properties shows ---

    // The item of the model tree whose page Properties shows besides the entities: the settings, the solver, the
    // parameters or one of them (docs/architecture.md, "The model tree and the non-entity selection").
    enum class InspectedKind : uint8_t
    {
        // the selected entities (or the empty page)
        ENTITY,
        SETTINGS,
        SOLVER,
        PARAMETERS,
        PARAMETER
    };

    // What ui.inspect asked for, with the session's selection serial at that moment (EditorSession::
    // GetSelectionSerial): once a selecting command has run since, the item counts as ENTITY again, so that selecting
    // an entity anywhere shows its page without a panel resetting anything (getInspected). Not saved anywhere.
    struct InspectedItem
    {
        InspectedKind Kind = InspectedKind::ENTITY;
        // PARAMETER: the parameter's name
        std::string Parameter;
        uint64_t SelectionSerial = 0;
    };

    // "entity", "settings", "solver", "parameters", "parameter" (ui.inspect, ui.get).
    std::string_view getInspectedKindName(InspectedKind kind);
    bool parseInspectedKind(std::string_view name, InspectedKind& kind);

    // --- the node editor's view ---

    // Which part of the node canvas the node editor shows: the canvas point at the top left corner of the panel's
    // drawing area, and the size of a canvas unit in pixels. Positions of nodes are document data (the NodeLayout
    // component); this is not.
    struct NodeEditorView
    {
        double PanX = -30.0;
        double PanY = -30.0;
        double Zoom = 1.0;
    };
    inline constexpr double MinNodeZoom = 0.1;
    inline constexpr double MaxNodeZoom = 4.0;
    // Largest coordinate of the canvas that commands accept for the view and for nodes.
    inline constexpr double MaxNodeCoordinate = 1e9;

    // --- the Jacobian visualizer's view ---

    enum class JacobianColorMode : uint8_t
    {
        ACTIVITY,
        VALUE,
        DELTA,
        SPARSITY
    };

    struct JacobianCell
    {
        SimMatrixKind Matrix = SimMatrixKind::JACOBIAN;
        uint32_t Row = 0;
        uint32_t Col = 0;
        bool operator==(const JacobianCell&) const = default;
    };

    // Most matrix cells selected simultaneously for time-history plotting.
    inline constexpr uint32_t MaxJacobianSelectedCells = 16;
    // Zoom factor bounds for the Matrices heatmap cells.
    inline constexpr double DefaultJacobianZoom = 1.0;
    inline constexpr double MinJacobianZoom = 0.2;
    inline constexpr double MaxJacobianZoom = 4.0;

    struct JacobianView
    {
        SimMatrixKind ActiveMatrix = SimMatrixKind::JACOBIAN;
        JacobianColorMode Mode = JacobianColorMode::ACTIVITY;
        double Zoom = DefaultJacobianZoom;
        bool HideGround = false;
        bool HideZeroRows = false;
        bool ShowPlot = false;
        // Selected (matrix, row, col) entries to plot; bounded by MaxJacobianSelectedCells.
        std::vector<JacobianCell> SelectedCells;
    };

    // "activity", "value", "delta", "sparsity" (jacobian.set_view).
    std::string_view jacobianColorModeName(JacobianColorMode mode);
    bool findJacobianColorMode(std::string_view name, JacobianColorMode& mode);

    // --- simulation state snapshots panel view ---

    struct StatePanelView
    {
        // Selected snapshot UUID; nil selects the built-in "Model definition" state.
        Uuid SelectedState;
        // When true, the viewport renders a non-destructive preview of SelectedState while idle.
        bool PreviewInViewport = false;
    };

    // --- what a frame showed ---

    // A rectangle in pixels of the frame, origin top left.
    struct UiRect
    {
        float X0 = 0.0f;
        float Y0 = 0.0f;
        float X1 = 0.0f;
        float Y1 = 0.0f;
    };

    // Something a panel showed in the last frame, by a stable name ("hierarchy/crank", "inspector/Body/mass",
    // "menu/File/Save"): what injected input aims at and what a test asks for.
    struct UiItem
    {
        std::string Name;
        UiRect Rect;
        // Inside its window's visible area (not scrolled away or clipped completely).
        bool Visible = true;
        bool Enabled = true;
        // What the item shows, where that is text or a value; may be empty.
        std::string Text;
    };

    // Most items a frame records; more are dropped (and counted). A scene of thousands of entities shows only the
    // rows that are on screen.
    inline constexpr uint32_t MaxUiItems = 4096;
    // Longest item name and text kept, in bytes.
    inline constexpr uint32_t MaxUiItemText = 256;
    inline constexpr uint32_t MaxRecentFiles = 10;
    // Size of the user interface's text: the default and the range ui.set_options accepts (the numbers of
    // mse/app/uifont.h, which this header - plain data without Dear ImGui - does not include; the layer checks
    // that they agree).
    inline constexpr double DefaultFontSize = 14.0;
    inline constexpr double MinFontSize = 10.0;
    inline constexpr double MaxFontSize = 32.0;
    // The UI scale: all sizes of the user interface and its text are multiplied by it (and by the display's own
    // scale); the default and the range ui.set_options accepts.
    inline constexpr double DefaultUiScale = 1.0;
    inline constexpr double MinUiScale = 0.75;
    inline constexpr double MaxUiScale = 2.0;
    // The version of the saved layout of the windows (layout.ini): a layout of another version is not loaded. 2: the
    // window identities "<Title>###<name>" of the look-and-feel round; 1 (or none): the titles before it.
    inline constexpr int64_t LayoutVersion = 2;
    // Lines the console's command line remembers.
    inline constexpr uint32_t MaxConsoleHistory = 64;

    struct UiState
    {
        UiState();

        std::array<bool, PanelCount> PanelOpen = {};
        // Requests the user interface serves in its next frame and then clears.
        bool FocusRequested = false;
        PanelId FocusPanel = PanelId::VIEWPORT;
        // A scope's tab to bring to the front (scope.focus): 1 to MaxScopeTabs, 0 for none.
        uint32_t FocusScope = 0;
        // Scope blocks whose live plot window is open (scope.set_open, scope.focus): document-scoped (not saved in
        // preferences), bounded by MaxScopeTabs.
        std::vector<Uuid> OpenScopes;
        bool ResetLayout = false;
        // Frame the document in the viewport at the next frame (set when the document was replaced).
        bool FrameDocument = true;
        bool PaletteOpen = false;

        EditorCamera Camera;
        GizmoSettings Gizmo;
        ViewportOverlays Overlays;
        DebugView Debug = DebugView::FINAL;
        // The renderer's quality (mse/render/renderquality.h): the viewport's settings, its resolution scale, and the
        // window's frame cap and vsync. A preference (view.set_quality).
        RenderQuality Quality;
        RotationDisplay Rotation = RotationDisplay::EULER;
        // What Properties shows besides the selected entities (ui.inspect).
        InspectedItem Inspected;
        // Size of the user interface's text in pixels (MinFontSize ... MaxFontSize); a preference.
        double FontSize = DefaultFontSize;
        // The UI scale (MinUiScale ... MaxUiScale); a preference.
        double UiScale = DefaultUiScale;
        NodeEditorView Nodes;
        JacobianView Jacobian;
        // One-shot request to bring the Jacobian cell history plot window to the front (jacobian.set_view).
        bool FocusJacobianPlot = false;
        StatePanelView States;
        // Newest first; no file twice; at most MaxRecentFiles.
        std::vector<std::string> RecentFiles;

        // The last frame: its number (0: none was drawn yet), its size, the items it showed, how many it dropped,
        // and where the viewport's picture was (Visible false: the viewport panel was not shown).
        uint64_t Frame = 0;
        uint32_t FrameWidth = 0;
        uint32_t FrameHeight = 0;
        std::vector<UiItem> Items;
        uint32_t DroppedItems = 0;
        bool ViewportVisible = false;
        UiRect ViewportRect;
        // The size of the viewport's picture in pixels as the last frame drew it (the panel's size times the
        // resolution scale; 0 before one did) and the samples per pixel it was shaded with.
        uint32_t ViewportPictureWidth = 0;
        uint32_t ViewportPictureHeight = 0;
        uint32_t ViewportSamples = 0;
    };

    // nullptr if the last frame showed no item of that name.
    const UiItem* findUiItem(const UiState& state, std::string_view name);
    // Puts a file at the front of the recent files.
    void addRecentFile(UiState& state, const std::string& path);
    // Whether a scope block's live plot window is open, and opening or closing it (returns true if the state changed;
    // bounded by MaxScopeTabs).
    bool isScopeOpen(const UiState& ui, const Uuid& entity);
    bool setScopeOpen(UiState& ui, const Uuid& entity, bool open);

    // "translate", "world", "final", "euler", "xy", ... as commands and the preferences write them.
    std::string_view getGizmoOperationName(GizmoOperation operation);
    std::string_view getGizmoSpaceName(GizmoSpace space);
    std::string_view getDebugViewName(DebugView view);
    std::string_view getRotationDisplayName(RotationDisplay display);
    std::string_view getSnapViewName(SnapView view);
    // Every debug view, in the order of the names the commands offer (view.set_overlays, view.get).
    std::span<const DebugView> getDebugViews();
    bool parseGizmoOperation(std::string_view name, GizmoOperation& operation);
    bool parseGizmoSpace(std::string_view name, GizmoSpace& space);
    bool parseDebugView(std::string_view name, DebugView& view);
    bool parseRotationDisplay(std::string_view name, RotationDisplay& display);
    bool parseSnapView(std::string_view name, SnapView& view);
    // The viewport's mechanism mode: "meshes", "shapes", "wires" or "both" (getMechanismModeName); false for any
    // other name, and `mode` is then not changed.
    bool parseViewportMechanism(std::string_view name, MechanismMode& mode);

    // --- preferences ---

    // The part of the state that is kept between runs: open panels, gizmo, overlays, the graphics quality, the display
    // of rotations, recent files. The camera is not kept (it belongs to the document on screen).
    Json preferencesToJson(const UiState& state);
    // Takes what the object holds; members it does not know, and values of the wrong form or out of range, are
    // skipped and named in `warnings` (a damaged preferences file must not keep the editor from starting).
    void preferencesFromJson(const Json& json, UiState& state, std::vector<std::string>& warnings);

    // The directory of the user's preferences: `given` if not empty; else the environment's MSE_CONFIG_DIR; else,
    // unless `headless`, $XDG_CONFIG_HOME/msim-editor or $HOME/.config/msim-editor. Empty: no preferences are read
    // or written (the default of a headless run, and of "--no-config").
    std::string resolveConfigDirectory(const std::string& given, bool disabled, bool headless);
    // Reads <directory>/preferences.json into the state and <directory>/layout.ini into `layout`. A missing file is
    // not an error (the defaults stay); a file that cannot be read gives a warning. A layout saved by another layout
    // version than LayoutVersion (preferences without "layout_version" are version 1) is not taken: `layout` stays
    // empty, the default layout is built, and `notes` says so (once: the next save writes the version).
    void loadPreferences(const std::string& directory, UiState& state, std::string& layout, std::vector<std::string>& warnings, std::vector<std::string>* notes = nullptr);
    // Writes both files (the directory is created). Returns false and sets `error` if that fails.
    bool savePreferences(const std::string& directory, const UiState& state, const std::string& layout, std::string& error);
}
