#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <array>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "uicontext.h"
#include "ui/widgets.h"

#include "mse/app/application.h"
#include "mse/core/log.h"
#include "mse/editor/gizmo.h"
#include "mse/editor/nodegraph.h"
#include "mse/editor/plots.h"
#include "mse/editor/sceneoverlay.h"
#include "mse/render/overlay.h"
#include "mse/render/rendertarget.h"
#include "mse/render/scenerenderer.h"
#include "mse/sim/jacobian.h"

// The panels of the editor (private to the editor library). Each is a window that reads the session through the
// UiContext, records its items by name and asks for commands; none writes to the scene or the session.
// Item names: "<panel>" for the window, "<panel>/<what>" inside it (docs/architecture.md lists the scheme).
namespace mse::editor
{
    // The model tree (docs/architecture.md, "The model tree and the non-entity selection"): a root row for the document with the rows Settings,
    // Solver and Parameters (one row per parameter), then the ground entity outside the folders (with its parts and
    // attachment points nested beneath it), then the folders Bodies, Joints, Forces, Drivers, Sensors, Signals,
    // Scripts and Scene, each entity in the folder of its kind (by its components), nested under the nearest
    // ancestor in the same folder, in scene order. Folders are views: the document holds no entity for them. Rows
    // carry the kind's icon, a detail and badges; folders their counts. Selection (selection.set, ui.inspect for the
    // settings rows), creation by folder, rename in place, context menus per row kind, drag to reorder within a folder
    // and to re-parent, keys, and a filter that keeps the structure. The rows are built when the document changes or
    // a row is opened or closed, never per frame (bounded by the entities, the parameters and the Script components
    // plus 12), and drawn through a list clipper: a frame records the rows on screen and every selected row.
    class HierarchyPanel
    {
        public:
        void Draw(UiContext& context, bool& open);
        // Starts renaming the entity in place in the next frame (the menu and F2 ask for it).
        void StartRename(const Uuid& entity);
        // The entries of the create menu (a body, a joint of each type, a block of each kind, ...) with item names
        // "<prefix><kind>", for a root entity: the menu Model > Add draws them.
        void DrawCreateEntries(UiContext& context, const std::string& prefix);

        enum class Folder : uint8_t
        {
            BODIES,
            JOINTS,
            FORCES,
            DRIVERS,
            SENSORS,
            SIGNALS,
            SCRIPTS,
            SCENE,
            // outside the folders: the ground entity (with its attachment points, parts and groups)
            GROUND,
            // not in a folder: the document's rows and folded sources
            NONE
        };

        private:
        enum class RowKind : uint8_t
        {
            DOCUMENT,
            SETTINGS,
            SOLVER,
            PARAMETERS,
            PARAMETER,
            FOLDER,
            ENTITY,
            // a Scripts row of an entity of another kind that has a Script
            ALIAS,
            // the "signals (n)" row under the row of an entity whose signal ports have folded sources (the sources'
            // rows below it)
            SIGNALS,
            // the diagram's groups (docs/architecture.md, "Groups"): the row "Diagram groups" and a row per group
            GROUPS,
            GROUP
        };

        struct Row
        {
            RowKind Kind = RowKind::ENTITY;
            Folder In = Folder::NONE;
            uint32_t Depth = 0;
            // the row it is nested under; -1: none
            int32_t Parent = -1;
            Uuid Id;
            std::string Parameter;
            // a group's row: its name, and the entities whose nodes it holds
            std::string Group;
            std::vector<Uuid> Members;
            std::string Item;
            std::string Label;
            std::string Detail;
            // what the filter also matches: the kind's words ("body", "revolute", "gain")
            std::string Words;
            // the key of its open state
            std::string Key;
            ui::Icon Glyph = ui::Icon::NONE;
            ImU32 IconColor = 0;
            // ERROR, WARNING, BOUND, HIDDEN, SCRIPT, COLLIDER, GROUP: at most 7
            std::vector<ui::Badge> Badges;
            std::string BadgeText;
            bool HasChildren = false;
            bool Ground = false;
            bool Body = false;
            // an attachment point or a part of a body (a mesh, collider ... below it): in Bodies because of its body
            bool Part = false;
            // counted in its folder's count (an entity of the folder's kind)
            bool Counted = false;
            // a folder: the number of entities of its kind
            uint32_t Count = 0;
        };

        void Rebuild(UiContext& context);
        void UpdateShown(const UiContext& context);
        bool IsOpen(const Row& row) const;
        void SetOpen(const Row& row, bool open);
        void DrawRow(UiContext& context, uint32_t index, bool selected, bool dimmed);
        void DrawContextMenu(UiContext& context);
        void HandleKeys(UiContext& context);
        void HandleDrop(UiContext& context, uint32_t index, bool strip);
        void Select(UiContext& context, uint32_t index, bool add);
        // Whether the row is marked as selected: its entity is, or it is the page Properties shows.
        bool IsRowSelected(const UiContext& context, const Row& row) const;
        void DrawCreateMenu(UiContext& context, const std::string& prefix, const Uuid& parent, uint32_t groups, bool flat);
        // The folder an entity's row is in, or NONE.
        Folder FolderOf(const Uuid& entity) const;
        int32_t FindRow(const Uuid& entity) const;

        std::string mFilter;
        bool mFocusFilter = false;
        Uuid mRenaming;
        std::string mRenamingParameter;
        std::string mRenamingGroup;
        // The tooltips of the GROUP badges ("in the diagram group '<name>'"), by group: the rows' badges point into them
        // (a node-based map: rebuilt with the rows, bounded by the groups).
        std::unordered_map<std::string, std::string> mGroupTooltips;
        // Frames since the renaming started (it stops counting at a few).
        uint32_t mRenameFrames = 0;
        // The rows of the whole tree (bounded: entities + parameters + Script components + 12) and the ones shown (open
        // ancestors, the filter), rebuilt when the document, the selection, an open state or the filter changes.
        std::vector<Row> mRows;
        std::vector<uint32_t> mShown;
        const Scene* mRowsScene = nullptr;
        uint64_t mRowsSerial = ~0ull;
        std::string mShownFilter;
        bool mShownDirty = true;
        // The keys of the rows whose open state is not their default (every row open, Parameters closed),
        // pruned of keys that are gone at every rebuild: bounded by the rows.
        std::unordered_set<std::string> mToggled;
        // A change of the selection scrolls its first row into view.
        uint64_t mSeenSelectionSerial = ~0ull;
        int32_t mScrollTo = -1;
        // The row the context menu was opened on (its key), and its index when it was opened.
        int32_t mContextRow = -1;
        std::string mContextKey;
        bool mOpenContext = false;
        // The path the rows were built for (the root row shows its file name).
        std::filesystem::path mRowsPath;
        // What is selected, refreshed when the document or the selection changes (not per row and frame), and the
        // page Properties shows, once per frame.
        std::unordered_set<Uuid> mSelected;
        uint64_t mSelectedSerial = ~0ull;
        InspectedItem mInspected;
        // The row the keys move from (its key): the row clicked or moved to last.
        std::string mCursorKey;
        // Per folder while the filter is on: the matching entities of the folder's kind.
        std::array<uint32_t, 8> mMatching = {};
        // The height of a row with its strip, as the list clipper measured it (0: not yet).
        float mRowStride = 0.0f;
        // The row of each entity (rebuilt with the rows).
        std::unordered_map<Uuid, uint32_t> mRowOf;
    };

    // Properties (docs/architecture.md, "Properties: pages, rows, labels"): the page of what the model tree selects (getInspected) -
    // the selected entities' components from the reflection table, with display labels, groups, unit suffixes and
    // reset buttons, a collapsed Identity section, a menu per component (reset to defaults, copy, show all fields,
    // remove) and a + menu of components to add; or the Settings, Solver, Parameters or one parameter's page, whose
    // items keep the names of the panels they replace (system/..., solver/...).
    class InspectorPanel
    {
        public:
        void Draw(UiContext& context, bool& open);

        // What names a parameter: a binding, a parameter block or an actuator, an expression (entity and words).
        struct ParameterUse
        {
            Uuid Entity;
            std::string What;
        };

        private:
        struct Target
        {
            // The entities the edit goes to (nil alone: the settings).
            std::vector<Uuid> Entities;
            const ComponentInfo* Component = nullptr;
            // The component of the first entity, and whether all entities agree on each field's value.
            const void* Instance = nullptr;
            std::vector<const void*> Instances;
            // When true (single entity editing Visual before attaching it), SetField runs component.add with the field.
            bool AutoAttach = false;
        };

        enum class EntityTab : uint8_t
        {
            PROPERTIES,
            SIMPLIFIED
        };

        void DrawEntityPage(UiContext& context, const std::vector<Entity>& entities);
        void DrawSimplifiedTab(UiContext& context, const std::vector<Entity>& entities);
        void DrawIdentity(UiContext& context, Entity entity);
        void DrawSettingsPage(UiContext& context, bool solver);
        void DrawParametersPage(UiContext& context);
        void DrawParameterPage(UiContext& context, const std::string& name);
        // The fields of a component as property rows: the untitled group, then each group under its subheader;
        // fields of another kind only with "Show all fields". `readOnly`: shown, not edited (Identity's).
        void DrawFields(UiContext& context, const Target& target, const std::string& prefix, bool readOnly);
        void DrawField(UiContext& context, const Target& target, const FieldInfo& field, const std::string& prefix, bool readOnly);
        void SetField(UiContext& context, const Target& target, const FieldInfo& field, Json value, const std::string& merge);
        // A field back to its default (the row's reset button): field.reset, selection.set_field or settings.set.
        void ResetField(UiContext& context, const Target& target, const FieldInfo& field);
        bool IsShowingAll(const ComponentInfo& component) const;
        // A block's Outputs rows, a scope block's live plot window toggle, and a mechanism node's Signals section
        // (docs/architecture.md, "Properties: pages, rows, labels"): the ports shown, each row a node.show_port.
        // Graph: the diagram's graph of the document, built again when it changes.
        void DrawScopeOptions(UiContext& context, Entity entity);
        void DrawBlockOutputs(UiContext& context, Entity entity);
        void DrawSignals(UiContext& context, Entity entity);
        const NodeGraph& Graph(UiContext& context);
        NodeGraph mGraph;
        const Scene* mGraphScene = nullptr;
        uint64_t mGraphSerial = ~0ull;
        // The properties whose elements the Signals section shows (at most MaxSignalPorts).
        std::vector<std::string> mOpenSignals;

        // The drag on a field's label: the item, its merge token and the value it started from.
        std::string mDragItem;
        std::string mDragToken;
        double mDragStart = 0.0;
        float mDragPixels = 0.0f;
        // The color or slider being changed: one merge token while it stays active.
        std::string mActiveItem;
        std::string mActiveToken;
        // What a field's text could not be read as: shown under the field until it is edited again.
        std::string mErrorItem;
        std::string mErrorText;
        // The row of a property list being added.
        std::string mNewPropertyName;
        std::string mNewPropertyValue;
        // Active multiline Lua code editor buffer for Block.script_code (up to 16384 bytes + NUL).
        std::string mCodeEditItem;
        std::string mCodeEditStart;
        std::vector<char> mCodeEditBuffer;
        std::vector<char> mCodeScratchBuffer;
        // The components whose fields of another kind are shown ("Show all fields"; at most the table's components).
        std::vector<std::string> mShowAll;
        // The + menu's filter.
        std::string mAddFilter;
        // Active tab on eligible entity pages (Properties vs Simplified).
        EntityTab mEntityTab = EntityTab::PROPERTIES;
        // The uses of the parameters asked for, kept while the document is unchanged (at most one entry per
        // parameter of the settings).
        const std::vector<ParameterUse>& ParameterUses(UiContext& context, const std::string& name);
        std::unordered_map<std::string, std::vector<ParameterUse>> mUses;
        const Scene* mUsesScene = nullptr;
        uint64_t mUsesSerial = ~0ull;
        // The validation issues of the document (the scene's and the collision world's), refreshed when the
        // document changes.
        void RefreshIssues(UiContext& context);
        std::vector<SceneIssue> mIssues;
        uint64_t mIssueSerial = ~0ull;
        const Scene* mIssueScene = nullptr;
    };

    // The scene, drawn into a target of the panel's size and shown as an image: camera, picking, gizmo.
    class ViewportPanel
    {
        public:
        ViewportPanel(Application& application, EditorSession& session);
        ~ViewportPanel();

        void Draw(UiContext& context, bool& open);
        // Draws the scene into the panel's target (Layer::OnRender). Nothing is drawn while the panel is hidden,
        // or when nothing changed since the picture was drawn.
        void Render(const UiContext& context);

        // The picture of the last frame that drew one, in its own size (the panel's times the resolution scale).
        bool Capture(Image& image, std::string& error);
        // (x, y): a pixel of the panel's picture as it is shown (the panel's size); the picking buffer is read at the
        // pixel of the drawn picture under it.
        bool Pick(uint32_t x, uint32_t y, PickResult& result, std::string& error, const Scene* shownScene = nullptr);
        // Number of frames in which the scene was drawn (not skipped as unchanged).
        uint64_t GetRenderedFrames() const;
        SceneRenderer* GetRenderer();
        // Draw in every frame, also when nothing changed.
        void SetContinuous(bool continuous);

        private:
        // The picture for a panel of width x height pixels: round(scale * size), clamped to the picture's bounds.
        bool EnsureTarget(uint32_t width, uint32_t height, double scale);
        // The floating toolbar over the picture (origin and size: the picture's rectangle).
        void DrawToolbar(UiContext& context, const ImVec2& origin, const ImVec2& size);
        // Bottom-right gravity direction indicator over the viewport picture.
        void DrawGravityHud(UiContext& context, const ImVec2& origin, const ImVec2& size);
        void HandleInput(UiContext& context, const ImVec2& origin, const ImVec2& size);
        void DrawGizmo(UiContext& context, const ImVec2& origin, const ImVec2& size);
        // A number that changes when what the picture shows changes.
        uint64_t ComputeStateKey(const UiContext& context) const;

        Application& mApplication;
        EditorSession& mSession;
        std::unique_ptr<RenderTarget> mTarget;
        std::unique_ptr<SceneRenderer> mRenderer;
        OverlayBatch mOverlay;
        // The mechanism's shapes of the last picture (buildSceneShapes; bounded by the scene).
        std::vector<GeneratedDraw> mShapes;
        // What the collision overlay of the last picture said about colliders it could not draw.
        std::string mColliderMessage;
        bool mFailed = false;
        bool mVisible = false;
        // The picture's size (the target's) and the panel's size it is shown at.
        uint32_t mWidth = 0;
        uint32_t mHeight = 0;
        uint32_t mPanelWidth = 0;
        uint32_t mPanelHeight = 0;
        uint64_t mRenderedFrames = 0;
        uint64_t mDrawnKey = 0;
        bool mHasPicture = false;
        bool mContinuous = false;
        // Whether the last frame showed a simulation run (its start is when the view is brought to the model).
        bool mRunWasShown = false;
        // The gizmo's drag.
        GizmoDrag mDrag;
        std::string mDragToken;
        // A press on the picture that may become a click (a pick) if the pointer does not move.
        bool mPressPending = false;
        ImVec2 mPressPosition = ImVec2(0.0f, 0.0f);
    };

    // The node editor: the model as nodes (entities) and links (their references to each other), drawn on Dear
    // ImGui's draw lists - the project's own canvas, so that nodes, pins and links are named items, positions are
    // doubles of the document, and the view is state behind node.set_view. A node is created by entity.create,
    // moved by node.move (a drag is one step of undo), linked by a drag from an output pin onto a node
    // (node.link; onto a node of the wrong kind: refused with the reason shown), unlinked by the handle in the
    // middle of a link (node.unlink). The selection is the session's.
    class NodeEditorPanel
    {
        public:
        void Draw(UiContext& context, bool& open);

        private:
        struct DraggedNode
        {
            Uuid Id;
            // a parameter's node: its parameter (Id nil)
            std::string Parameter;
            // where it stood when the drag began
            double X = 0.0;
            double Y = 0.0;
            // its group when the drag began, and that group's frame then while it was expanded (a Shift-drag out of it
            // takes the node out of the group: docs/architecture.md, "Groups")
            std::string Group;
            bool Framed = false;
            double FrameX0 = 0.0;
            double FrameY0 = 0.0;
            double FrameX1 = 0.0;
            double FrameY1 = 0.0;
        };
        void DrawCreateMenu(UiContext& context);
        // A scope's node: its screen with the last part of its curves (at most MaxScopePreviewPoints each, from the
        // results cache), and the item "<node>/preview" that says what it shows.
        void DrawScopePreview(UiContext& context, ImDrawList* draw, const GraphNode& node, const ImVec2& min, const ImVec2& max, const std::string& name, bool visible);
        // The fields of the one selected entity that can be shown as pins (node.expose), as a menu.
        void DrawFieldsMenu(UiContext& context, const Uuid& id);
        // The quick-connect menu's entries for the port it starts from (docs/architecture.md, "Quick-connect"), each one command.
        void DrawQuickMenu(UiContext& context);
        // Opens the quick-connect menu at the canvas point x, y for a link from the port `port` of `from` (and, for a
        // body's port dropped on another body's, that one: `to`, `toPort`).
        void OpenQuickMenu(const GraphNode& from, const std::string& port, const GraphNode* to, const std::string& toPort, double x, double y);
        // The list of a mechanism node's signals that its "signals" row opens (docs/architecture.md, "Signal ports and folded sources"): every property and
        // its elements as a checkbox, node.show_port; a linked port checked and disabled.
        void DrawSignalsMenu(UiContext& context);

        // The graph of the document, built again when the document changes.
        NodeGraph mGraph;
        const Scene* mGraphScene = nullptr;
        uint64_t mGraphSerial = ~0ull;
        // A press on a node, and the drag it may become.
        bool mPressed = false;
        bool mDragging = false;
        bool mPressWasSelected = false;
        Uuid mPressNode;
        std::string mPressParameter;
        ImVec2 mPressPosition = ImVec2(0.0f, 0.0f);
        std::string mDragToken;
        std::vector<DraggedNode> mDragNodes;  // bounded by MaxGraphNodes
        float mDragLastX = 0.0f;
        float mDragLastY = 0.0f;
        // A link being dragged from a port: the node it starts from (an entity, or a parameter's node) and the
        // port's name, and where the press was (a release there is a click, no drop).
        bool mLinking = false;
        Uuid mLinkNode;
        std::string mLinkParameter;
        std::string mLinkPort;
        ImVec2 mLinkPress = ImVec2(0.0f, 0.0f);
        // The quick-connect menu (a link released on empty canvas, or a body's port on another body's): the port it
        // starts from, the second body's port (empty: none) and the canvas point the new node goes to.
        Uuid mQuickNode;
        std::string mQuickParameter;
        std::string mQuickPort;
        Uuid mQuickTo;
        std::string mQuickToPort;
        double mQuickX = 0.0;
        double mQuickY = 0.0;
        bool mQuickOpen = false;
        std::string mQuickFilter;
        // The element the Take row chose of a whole vector port (0: all of it; docs/architecture.md, "Quick-connect").
        uint32_t mQuickTake = 0;
        // A box selection being dragged on the empty canvas: where it began.
        bool mBoxing = false;
        bool mBoxMoved = false;
        ImVec2 mBoxStart = ImVec2(0.0f, 0.0f);
        // Found with the graph: each node's input pin names (getInputPinNames) and, per port, the names of what it is
        // linked to (", "-separated; empty: free) - so that a frame draws without a scan of the links per port.
        std::vector<std::vector<std::string>> mInputNames;  // bounded by MaxGraphNodes x MaxNodeInputs
        std::vector<std::vector<std::string>> mPortLinks;  // bounded by the graph's ports
        // The entities with a validation error (their nodes' red border), found when the document changed.
        std::vector<Uuid> mErrorEntities;  // bounded by MaxSceneIssues
        // The value of an exposed field being edited in place (the popup at its pin): the entity and the key.
        Uuid mValueEntity;
        std::string mValueKey;
        // A drag that moves the canvas: the button (-1: none), where it began and the view then.
        int32_t mPanButton = -1;
        bool mPanMoved = false;
        ImVec2 mPanPosition = ImVec2(0.0f, 0.0f);
        double mPanX = 0.0;
        double mPanY = 0.0;
        // Where the node of the create menu goes (a right click), or nowhere in particular (the Add button).
        bool mCreateAtPointer = false;
        double mCreateX = 0.0;
        double mCreateY = 0.0;
        // Why the last link was not made, and for how many frames it still shows.
        std::string mMessage;
        uint32_t mMessageFrames = 0;
        // A press on a ground symbol (the ground it stands for): a click selects the ground, a drag reconnects the
        // element.
        Uuid mSymbolGround;
        // The node whose "signals" row's list is open.
        Uuid mSignalsNode;
        // Groups (docs/architecture.md, "Groups"): the group being renamed on its header and the frames since that began; a press on
        // a collapsed group's node or an expanded group's header (a click selects its members, a drag moves it) and the
        // group's place then; the group whose menu is open; the node (an entity's, or the folded source at a port) whose
        // menu is open; what a right press was on (its release without a drag opens that menu).
        void DrawGroupMenu(UiContext& context);
        void DrawNodeMenu(UiContext& context);
        // node.group of the nodes of these entities (those that are nodes of the diagram, not folded), and the name field
        // opened on the new group's header (its name the first free "group", "group 2", ..., as node.group gives it).
        void GroupSelection(UiContext& context, const std::vector<Uuid>& entities);
        std::string mRenamingGroup;
        uint32_t mGroupRenameFrames = 0;
        std::string mPressGroup;
        double mPressGroupX = 0.0;
        double mPressGroupY = 0.0;
        std::string mMenuGroup;
        Uuid mMenuNode;
        std::string mRightGroup;
        Uuid mRightNode;
        // Cached ordered samples from BlockRun::ScopeRing per scope node (refreshed only when WriteCount changes).
        struct ScopeRingCache
        {
            Uuid Entity;
            const ScopeRing* Source = nullptr;
            uint64_t WriteCount = ~0ull;
            std::vector<double> Times;
            std::vector<double> Flat;
            std::vector<std::vector<double>> Channels;
        };
        std::vector<ScopeRingCache> mScopeRingCaches;
    };

    // The timeline of the playback: first, back, play/pause, forward, last, stop, the sample and the speed as
    // fields, loop and trails, a line that says what is shown, and the scrub bar. Everything is a playback.*
    // command (the trails: view.set_overlays).
    class TimelinePanel
    {
        public:
        void Draw(UiContext& context, bool& open);
    };

    // The sample the scrub bar shows for a pointer at x: the bar runs from `left` (the first sample) to `right`
    // (the last), and the nearest sample is taken.
    uint32_t getScrubSample(float x, float left, float right, uint32_t samples);

    // Adds the trails of the points of interest to an overlay batch: for every point of the session's results a
    // polyline through its last `overlays.TrailSamples` recorded positions up to sample `last`.
    // Adds the wireframes of the colliders and the markers of the contacts to an overlay batch: every line of
    // `collision` as a line of the batch, on top of the scene. A collider's lines belong to its entity (a click
    // picks it) and take the selection's color when it or an ancestor is selected (`selected`: sorted entities
    // of `scene`); a contact point also gets a dot of a fixed size in pixels, so that it shows at every zoom.
    void buildColliderOverlay(const ColliderOverlayData& collision, const Scene& scene, const RenderView& view, uint32_t width, uint32_t height, const std::vector<Entity>& selected, OverlayBatch& batch, double pixelScale = 1.0);
    void buildTrailOverlay(EditorSession& session, const ViewportOverlays& overlays, const RenderView& view, uint32_t width, uint32_t height, uint32_t last, OverlayBatch& batch, double pixelScale = 1.0);

    // A plot panel: one of the session's plots (plots.h), drawn with ImPlot. The selectors, switches and buttons
    // execute plot.* commands; the curves are drawn with the points decimatePoints leaves (bounded per frame),
    // computed again only when the data, the range or the width changed.
    class PlotPanel
    {
        public:
        void Draw(UiContext& context, bool& open, uint32_t index);
        // Points the last frame drew for all curves together.
        uint32_t GetDrawnPoints() const;

        private:
        struct DrawnCurve
        {
            uint64_t Key = 0;
            std::vector<double> X;  // bounded by MaxDrawnPoints
            std::vector<double> Y;
        };
        // The signal chosen for the next curve, the expression typed for one, the file name of an export.
        std::string mAddSignal;
        std::string mExpression;
        std::string mPath;
        // The limits that show all data, and what they were computed for.
        double mFitLimits[4] = {0.0, 1.0, 0.0, 1.0};
        uint64_t mFitKey = 0;
        std::vector<DrawnCurve> mDrawn;  // bounded by MaxPlotCurves + MaxHeldCurves
        std::vector<double> mScratch;  // bounded by the results' samples
        uint32_t mDrawnPoints = 0;
        // The merge token of the limits the user is dragging, and the frame of its last change: changes that
        // follow each other within LimitsMergeFrames frames are one step of undo.
        std::string mLimitsToken;
        uint64_t mLimitsFrame = 0;
    };

    // A scope block's live plot window (plots.h, ScopeDefinition): closed by default, opened through scope.set_open or
    // scope.focus; its inputs' channels over the last span seconds of the session's results, through the results cache,
    // decimated to the picture's width - live during a run. At most MaxScopeTabs scopes in scene order, docked with the
    // plots when opened; a window of its own named "Scope: <name>" (items "scope<n>/..."). It has no controls: the
    // scope is edited as a block.
    class ScopePanel
    {
        public:
        // `dock`: where the window docks when it first appears (the plots' dock), or 0.
        void Draw(UiContext& context, bool& open, uint32_t index, const ScopeDefinition& scope, ImGuiID dock);

        private:
        // What the plot showed last, kept while its inputs are the same (the series' storage and sizes, the window,
        // the picture's width): the curves' drawn points and the values' range, so that a paused run's tab costs
        // nothing per frame that grows with the recording (rule 20).
        uint64_t mKey = 0;
        uint32_t mColumns = 0;
        std::vector<std::vector<double>> mCurvesX;  // per curve: at most MaxDrawnPoints
        std::vector<std::vector<double>> mCurvesY;
        double mLow = 0.0;
        double mHigh = 1.0;
        bool mAny = false;
        // Cached ordered samples from BlockRun::ScopeRing while live-plotting without full recording.
        const ScopeRing* mRingSource = nullptr;
        uint64_t mRingWriteCount = ~0ull;
        std::vector<double> mRingTimes;
        std::vector<double> mRingFlat;
        std::vector<std::vector<double>> mRingChannels;
    };

    // The frequency analysis: the spectrum of a signal over a range of time (spectrum.set), amplitude and phase,
    // with sampling rate, resolution and peak, or the reason why there is none.
    class SpectrumPanel
    {
        public:
        void Draw(UiContext& context, bool& open);

        private:
        SpectrumResult mResult;
        uint64_t mKey = 0;
    };

    // The table of the points of interest at the sample shown (the playback's, else the newest): position,
    // velocity and acceleration with their units; a row selects the point's entity; CSV of the table and of the
    // selected point's history (points.export_csv).
    class PointsPanel
    {
        public:
        void Draw(UiContext& context, bool& open);

        private:
        std::string mPath;
    };

    // Unified computational Matrices inspector (PanelId::JACOBIAN, docked alongside Viewport and Diagram).
    // Displays live/recorded Jacobian (Cq), Mass (M), Augmented KKT (A), Generalized Forces (Q), Constraint RHS, and
    // System RHS & Solution tables with heatmaps, spectral/norm diagnostics, bidirectional selection, and multi-matrix
    // click-to-graph cell plotting.
    class JacobianPanel
    {
        public:
        void Draw(UiContext& context, bool& open, ImGuiID centerDock);

        private:
        std::string mFilter;
        std::string mCsvPath = "jacobian";
        bool mOpenCsvPopup = false;
        SimMatrixKind mLastActiveMatrix = SimMatrixKind::JACOBIAN;
        float mScrollX = 0.0f;
        float mScrollY = 0.0f;
        bool mPanning = false;
        ImVec2 mPanStartMouse = ImVec2(0.0f, 0.0f);
        float mPanStartScrollX = 0.0f;
        float mPanStartScrollY = 0.0f;
        bool mDraggingMinimap = false;
        bool mHasAnchor = false;
        JacobianCell mAnchorCell;
        bool mHasContextCell = false;
        JacobianCell mContextCell;
        std::unordered_set<Uuid> mSelectedEntities;
        uint64_t mSelectionSerial = ~0ull;
        std::vector<uint32_t> mVisibleRows;
        std::vector<uint32_t> mVisibleCols;
        std::vector<double> mColMaxAbs;
        std::vector<double> mColMaxDelta;
        // Cached SVD/norm matrix diagnostics, recomputed only when snapshot data, matrix kind, or HideGround changes.
        SimMatrixMetrics mMetrics;
        SimMatrixKind mMetricsKind = SimMatrixKind::JACOBIAN;
        const SimJacobianModel* mMetricsModel = nullptr;
        bool mMetricsFromRecording = false;
        uint32_t mMetricsSample = 0;
        bool mMetricsHasPrevious = false;
        uint64_t mMetricsGeneration = ~0ull;
        uint64_t mMetricsSceneChange = ~0ull;
        bool mMetricsHideGround = false;
        uint64_t mMetricsValueCount = 0;
        bool mHasMetrics = false;
    };

    // Lower-docked live signal graph for selected Jacobian cells (docked with Plot 1..4 when ShowPlot is true and at
    // least one cell is selected). Decimates curves through ResultsCache (rule 20).
    class JacobianPlotPanel
    {
        public:
        void Draw(UiContext& context, bool& open, ImGuiID plotDock);

        private:
        uint64_t mKey = 0;
        uint32_t mColumns = 0;
        std::vector<std::vector<double>> mCurvesX;  // bounded by MaxJacobianSelectedCells x MaxDrawnPoints
        std::vector<std::vector<double>> mCurvesY;
        double mLow = 0.0;
        double mHigh = 1.0;
        bool mAny = false;
    };

    // Simulation state snapshots panel (PanelId::STATES, docked in the center tab bar alongside Viewport, Diagram,
    // and Jacobian). Provides master-detail snapshot management, editable per-body pose/velocity tables, live assembly
    // checks, viewport preview toggling, and a lazy bounded on-demand GPU thumbnail cache (zero GPU cost until drawn).
    class StatesPanel
    {
        public:
        StatesPanel();
        ~StatesPanel();
        StatesPanel(const StatesPanel&) = delete;
        StatesPanel& operator=(const StatesPanel&) = delete;

        void Draw(UiContext& context, bool& open, ImGuiID centerDock);
        void RenderThumbnails(UiContext& context, Application& application, uint64_t frame);
        void ReleaseGpuResources(DeviceManager& deviceManager);

        private:
        struct Impl;
        std::unique_ptr<Impl> mImpl;
    };

    // The console: the log with its filters, and a line that executes commands by name with JSON parameters.
    class ConsolePanel
    {
        public:
        explicit ConsolePanel(std::shared_ptr<MemoryLogSink> sink);
        void Draw(UiContext& context, bool& open);
        uint32_t GetShownCount() const;

        private:
        std::shared_ptr<MemoryLogSink> mSink;
        bool mShowLevel[5] = {true, true, true, true, true};
        bool mAutoScroll = true;
        uint32_t mShownCount = 0;
        // What the command line answered last (a result or an error), and the lines entered (newest last).
        std::string mAnswer;
        bool mAnswerIsError = false;
        std::vector<std::string> mEntered;  // bounded by MaxConsoleHistory
    };

    // What the model check (checkModel, as sim.validate) says about the document: computed when the document changed,
    // not per frame. The toolbar's run buttons, the status chip, the status bar and the issues popup read it.
    struct ModelStatus
    {
        // Most issues kept for the issues popup.
        static constexpr uint32_t MaxStatusIssues = 200;

        void Refresh(const UiContext& context);

        bool Valid = false;
        int32_t DegreesOfFreedom = 0;
        uint32_t Errors = 0;
        uint32_t Warnings = 0;
        std::string FirstIssue;
        std::string Explanation;
        std::vector<SceneIssue> Issues;  // bounded by MaxStatusIssues
        // The document and its change count the status was computed for.
        const Scene* DocumentScene = nullptr;
        uint64_t Serial = ~0ull;
    };

    // What a click on the toolbar asks the layer for: the actions that go through its dialogs.
    enum class ToolbarRequest : uint8_t
    {
        NONE,
        NEW,
        OPEN,
        SAVE
    };

    // The window's main toolbar and status bar (side bars of the main viewport: the dock space takes the rest), and
    // the popup with the model's issues. They carry the run strip's items (run/play, run/state, run/time, ...).
    class WindowBars
    {
        public:
        // `height`: the toolbar's height in pixels (the theme's, scaled).
        ToolbarRequest DrawToolbar(UiContext& context, float height);
        // `frameSeconds`: the frame's time step, shown at the right end.
        void DrawStatusBar(UiContext& context, float height, double frameSeconds);
        void OpenIssues();
        // Model > Validate: runs sim.validate (the complete check: the model msim-core builds, the blocks' plan, the
        // colliders, the scripts) and opens the issues list with what it answers instead of the status's quick check.
        void Validate(UiContext& context);
        void DrawIssues(UiContext& context);
        // Brings the status up to date with the document (the toolbar does it every frame; shortcuts ask before).
        void RefreshStatus(const UiContext& context);
        const ModelStatus& GetStatus() const;

        private:
        ModelStatus mStatus;
        bool mOpenIssues = false;
        // What sim.validate answered, shown by the issues list while the document is unchanged since.
        bool mAwaitingValidation = false;
        bool mHasValidation = false;
        ModelStatus mValidation;
    };

    class LibraryPanel
    {
        public:
        void Draw(UiContext& context, bool& open, ImGuiID leftDock = 0);

        private:
        std::string mFilter;
        uint32_t mInsertCount = 0;
    };

    // Docked Export tab (PanelId::EXPORT, left dock alongside Model and Library): configures and runs
    // export.runtime, export.library, and export.pack through CommandRegistry with narrow-column-safe layout.
    class ExportPanel
    {
        public:
        enum class TargetMode : uint8_t
        {
            RUNTIME = 0,
            LIBRARY,
            PACK
        };

        void Draw(UiContext& context, bool& open, ImGuiID leftDock, bool& browseRequested);
        void SyncFromSession(const EditorSession& session, bool forceReset = false);
        void SetOutputPath(const std::string& path);

        private:
        std::string DefaultPathForMode(const std::filesystem::path& docPath, const std::string& baseName, TargetMode mode) const;
        void UpdateAutoPath(const std::filesystem::path& docPath);

        TargetMode mTarget = TargetMode::RUNTIME;
        std::filesystem::path mLastDocPath;
        const Scene* mLastScene = nullptr;
        bool mInitialized = false;
        bool mPathEdited = false;
        bool mTitleEdited = false;
        bool mIdentifierEdited = false;

        // Target & Output
        std::string mName = "scene";
        std::string mPath;
        std::string mRuntimeBinary;
        bool mOverwrite = false;

        // Execution & Real-Time
        std::string mSpeed = "1.0";
        bool mStartPaused = false;
        bool mLoop = false;
        bool mInfinite = false;
        bool mRecord = true;
        bool mAllowExternalOutputs = false;

        // Visualization & Controls
        bool mVisualization = true;
        std::string mTitle = "scene";
        std::string mWidth = "1280";
        std::string mHeight = "720";
        bool mFullscreen = false;
        bool mVSync = true;
        std::string mQuality = "high";
        std::string mMechanism = "auto";
        bool mControls = true;
        bool mHud = true;
        bool mAllowCameraControl = true;

        // C/C++ Library & CMake
        std::string mIdentifier = "scene";
        std::string mLinkage = "static";
        std::string mCxxStandard = "20";
        bool mEmbedPack = true;
        bool mGenerateCmake = true;
        bool mGenerateCppWrapper = true;
        bool mGenerateExample = true;
        bool mBundleSdk = true;

        // Advanced
        std::string mScriptInstructions = "10000000";
        std::string mScriptMemoryMb = "64";
        std::string mInclude;
        bool mAllowMissing = false;
        bool mManifest = true;
        bool mNotices = true;

        // Result & status
        bool mAwaitingExport = false;
        bool mResultFailed = false;
        std::string mResultText;
    };

    class AssetPanel
    {
        public:
        void Draw(UiContext& context, bool& open);
        // Looks at the files of the assets in use and asks for asset.reload of those that changed on disk; called
        // once per frame, it checks every 30th.
        void PollChanges(UiContext& context);

        private:
        struct Entry
        {
            std::string Path;
            std::string Kind;
        };
        void Refresh(const EditorSession& session);

        std::vector<Entry> mEntries;  // bounded by MaxEntries
        std::filesystem::path mDirectory;
        std::string mShownDirectory;
        uint64_t mRefreshFrame = 0;
        bool mListed = false;
        std::string mImportPath;
        // The files watched: path and time of the last change seen.
        std::vector<std::pair<std::string, std::filesystem::file_time_type>> mWatched;  // bounded by MaxEntries
        uint64_t mPollCounter = 0;
    };

    // The selected entities that exist and have no selected ancestor, in the selection's order: what Delete destroys
    // (entity.destroy takes the descendants with an entity; a selected child would be destroyed twice).
    std::vector<Uuid> getSelectionRoots(const Scene& scene, const std::vector<Uuid>& selection);
    // Asks for one entity.destroy of the entities (in their order: the first as "entity", the others as "entities"),
    // so that Delete of a selection is one step of undo and a folded source that the first destroy removes with its
    // reader is no error when it is selected too (docs/architecture.md, "Signal ports and folded sources"). Nothing
    // for an empty list.
    void runDestroy(UiContext& context, const std::vector<Uuid>& entities);
    void drawHistoryPanel(UiContext& context, bool& open);
    // Edit > Preferences > Graphics: the graphics quality (view.get_quality, view.set_quality).
    void drawGraphicsPanel(UiContext& context, bool& open);
}
