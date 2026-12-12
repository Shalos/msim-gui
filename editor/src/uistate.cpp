#include "uistate.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <optional>

#include "mse/core/fileio.h"

namespace mse::editor
{
    namespace
    {
        constexpr std::array<PanelInfo, PanelCount> Panels = {{
            {"hierarchy", "Model", "Model###hierarchy", true},
            {"inspector", "Properties", "Properties###inspector", true},
            {"viewport", "Viewport", "Viewport###viewport", true},
            {"assets", "Assets", "Assets###assets", true},
            {"console", "Console", "Console###console", true},
            {"history", "History", "History###history", true},
            {"nodes", "Diagram", "Diagram###nodes", true},
            {"timeline", "Timeline", "Timeline###timeline", true},
            {"plot1", "Plot 1", "Plot 1###plot1", true},
            {"plot2", "Plot 2", "Plot 2###plot2", false},
            {"plot3", "Plot 3", "Plot 3###plot3", false},
            {"plot4", "Plot 4", "Plot 4###plot4", false},
            {"spectrum", "Spectrum", "Spectrum###spectrum", true},
            {"points", "Sensors", "Sensors###points", true},
            {"graphics", "Graphics", "Graphics###graphics", false},
            {"jacobian", "Matrices", "Matrices###jacobian", true},
            {"states", "States", "States###states", true},
            {"library", "Library", "Library###library", true},
            {"export", "Export", "Export###export", true},
        }};
        // The panels that were removed, and where their controls are (ui.set_panel and ui.focus answer with it).
        struct RemovedPanel
        {
            const char* Name;
            const char* Replacement;
        };
        constexpr RemovedPanel RemovedPanels[] = {{"run", "the run controls are in the main toolbar (run/play, run/pause, run/step, run/stop, run/reset, run/speed) and the state in its status chip (run/state) and the status bar (run/time, run/steps, run/dof, run/issue, run/warnings, run/failure)"},
                                                  {"system", "the settings are a page of Properties: ui.inspect {\"item\":\"settings\"} (the parameters: {\"item\":\"parameters\"}); the model tree's rows Settings and Parameters show them, their items keep the names system/..."},
                                                  {"solver", "the solver's settings are a page of Properties: ui.inspect {\"item\":\"solver\"}; the model tree's row Solver shows it, its items keep the names solver/..."}};

        // The preferences file is small; a larger one is not ours.
        constexpr uint64_t MaxPreferencesBytes = 1024ull * 1024;
        constexpr uint64_t MaxLayoutBytes = 4ull * 1024 * 1024;

        struct NamedValue
        {
            const char* Name;
            uint8_t Value;
        };

        constexpr NamedValue OperationNames[] = {{"none", 0}, {"translate", 1}, {"rotate", 2}, {"scale", 3}};
        constexpr NamedValue SpaceNames[] = {{"world", 0}, {"local", 1}};
        constexpr NamedValue DebugNames[] = {{"final", 0}, {"ambient_occlusion", 1}, {"normals", 2}, {"shadow_cascades", 3}, {"entity_ids", 4}};
        // The debug views of DebugNames, in its order: the one list the names, the parser and getDebugViews share.
        constexpr std::array<DebugView, sizeof(DebugNames) / sizeof(DebugNames[0])> DebugViews = []()
        {
            std::array<DebugView, sizeof(DebugNames) / sizeof(DebugNames[0])> views = {};
            for(uint32_t i = 0; i < views.size(); ++i)
            {
                views[i] = static_cast<DebugView>(DebugNames[i].Value);
            }
            return views;
        }();
        constexpr NamedValue RotationNames[] = {{"euler", 0}, {"quaternion", 1}};
        constexpr NamedValue InspectedNames[] = {{"entity", 0}, {"settings", 1}, {"solver", 2}, {"parameters", 3}, {"parameter", 4}};
        constexpr NamedValue SnapNames[] = {{"xy", 0}, {"xy_back", 1}, {"yz", 2}, {"yz_back", 3}, {"xz", 4}, {"xz_back", 5}};
        constexpr NamedValue JacobianColorModeNames[] = {{"activity", 0}, {"value", 1}, {"delta", 2}, {"sparsity", 3}};

        template <uint64_t N>
        std::string_view nameOf(const NamedValue (&names)[N], uint8_t value)
        {
            for(const NamedValue& entry : names)
            {
                if(entry.Value == value)
                {
                    return entry.Name;
                }
            }
            return "";
        }

        template <uint64_t N, typename E>
        bool parseName(const NamedValue (&names)[N], std::string_view name, E& value)
        {
            for(const NamedValue& entry : names)
            {
                if(name == entry.Name)
                {
                    value = static_cast<E>(entry.Value);
                    return true;
                }
            }
            return false;
        }

        void readBool(const Json& json, const char* key, bool& value, std::vector<std::string>& warnings)
        {
            const Json* member = jsonFind(json, key);
            if(member != nullptr && !jsonToBool(*member, value))
            {
                warnings.push_back(std::string(key) + ": expected true or false");
            }
        }

        // A number inside (min, max], else a warning and the value stays.
        void readStep(const Json& json, const char* key, double& value, std::vector<std::string>& warnings)
        {
            const Json* member = jsonFind(json, key);
            if(member == nullptr)
            {
                return;
            }
            double number = 0.0;
            if(!jsonToDouble(*member, number) || !(number > 0.0) || !(number <= 1e9))
            {
                warnings.push_back(std::string(key) + ": expected a number above 0");
                return;
            }
            value = number;
        }
    }

    std::string_view getInspectedKindName(InspectedKind kind)
    {
        return nameOf(InspectedNames, static_cast<uint8_t>(kind));
    }

    bool parseInspectedKind(std::string_view name, InspectedKind& kind)
    {
        return parseName(InspectedNames, name, kind);
    }

    std::string_view jacobianColorModeName(JacobianColorMode mode)
    {
        return nameOf(JacobianColorModeNames, static_cast<uint8_t>(mode));
    }

    bool findJacobianColorMode(std::string_view name, JacobianColorMode& mode)
    {
        return parseName(JacobianColorModeNames, name, mode);
    }

    std::span<const PanelInfo> getPanels()
    {
        return Panels;
    }

    bool findPanel(std::string_view name, PanelId& panel)
    {
        for(uint32_t i = 0; i < PanelCount; ++i)
        {
            if(name == Panels[i].Name)
            {
                panel = static_cast<PanelId>(i);
                return true;
            }
        }
        return false;
    }

    bool findRemovedPanel(std::string_view name, std::string_view& replacement)
    {
        for(const RemovedPanel& removed : RemovedPanels)
        {
            if(name == removed.Name)
            {
                replacement = removed.Replacement;
                return true;
            }
        }
        return false;
    }

    void snapCamera(EditorCamera& camera, SnapView view)
    {
        constexpr double Pi = 3.141592653589793;
        switch(view)
        {
        case SnapView::XY:
            camera.Yaw = 0.0;
            camera.Pitch = 0.0;
            break;
        case SnapView::XY_BACK:
            camera.Yaw = Pi;
            camera.Pitch = 0.0;
            break;
        case SnapView::YZ:
            camera.Yaw = 0.5 * Pi;
            camera.Pitch = 0.0;
            break;
        case SnapView::YZ_BACK:
            camera.Yaw = -0.5 * Pi;
            camera.Pitch = 0.0;
            break;
        case SnapView::XZ:
            camera.Yaw = 0.0;
            camera.Pitch = MaxCameraPitch;
            break;
        case SnapView::XZ_BACK:
            camera.Yaw = 0.0;
            camera.Pitch = -MaxCameraPitch;
            break;
        }
    }

    UiState::UiState()
    {
        for(uint32_t i = 0; i < PanelCount; ++i)
        {
            PanelOpen[i] = Panels[i].OpenByDefault;
        }
    }

    const UiItem* findUiItem(const UiState& state, std::string_view name)
    {
        for(const UiItem& item : state.Items)
        {
            if(item.Name == name)
            {
                return &item;
            }
        }
        return nullptr;
    }

    void addRecentFile(UiState& state, const std::string& path)
    {
        if(path.empty())
        {
            return;
        }
        std::erase(state.RecentFiles, path);
        state.RecentFiles.insert(state.RecentFiles.begin(), path);
        if(state.RecentFiles.size() > MaxRecentFiles)
        {
            state.RecentFiles.resize(MaxRecentFiles);
        }
    }

    bool isScopeOpen(const UiState& ui, const Uuid& entity)
    {
        return !entity.IsNil() && std::find(ui.OpenScopes.begin(), ui.OpenScopes.end(), entity) != ui.OpenScopes.end();
    }

    bool setScopeOpen(UiState& ui, const Uuid& entity, bool open)
    {
        if(entity.IsNil())
        {
            return false;
        }
        const auto found = std::find(ui.OpenScopes.begin(), ui.OpenScopes.end(), entity);
        if(open)
        {
            if(found != ui.OpenScopes.end() || ui.OpenScopes.size() >= MaxScopeTabs)
            {
                return false;
            }
            ui.OpenScopes.push_back(entity);
            return true;
        }
        if(found == ui.OpenScopes.end())
        {
            return false;
        }
        ui.OpenScopes.erase(found);
        return true;
    }

    std::string_view getGizmoOperationName(GizmoOperation operation)
    {
        return nameOf(OperationNames, static_cast<uint8_t>(operation));
    }

    std::string_view getGizmoSpaceName(GizmoSpace space)
    {
        return nameOf(SpaceNames, static_cast<uint8_t>(space));
    }

    std::string_view getDebugViewName(DebugView view)
    {
        return nameOf(DebugNames, static_cast<uint8_t>(view));
    }

    std::string_view getRotationDisplayName(RotationDisplay display)
    {
        return nameOf(RotationNames, static_cast<uint8_t>(display));
    }

    std::string_view getSnapViewName(SnapView view)
    {
        return nameOf(SnapNames, static_cast<uint8_t>(view));
    }

    std::span<const DebugView> getDebugViews()
    {
        return DebugViews;
    }

    bool parseGizmoOperation(std::string_view name, GizmoOperation& operation)
    {
        return parseName(OperationNames, name, operation);
    }

    bool parseGizmoSpace(std::string_view name, GizmoSpace& space)
    {
        return parseName(SpaceNames, name, space);
    }

    bool parseDebugView(std::string_view name, DebugView& view)
    {
        return parseName(DebugNames, name, view);
    }

    bool parseRotationDisplay(std::string_view name, RotationDisplay& display)
    {
        return parseName(RotationNames, name, display);
    }

    bool parseSnapView(std::string_view name, SnapView& view)
    {
        return parseName(SnapNames, name, view);
    }

    bool parseViewportMechanism(std::string_view name, MechanismMode& mode)
    {
        for(const MechanismMode candidate : {MechanismMode::MESHES, MechanismMode::SHAPES, MechanismMode::WIRES, MechanismMode::BOTH})
        {
            if(name == getMechanismModeName(candidate))
            {
                mode = candidate;
                return true;
            }
        }
        return false;
    }

    Json preferencesToJson(const UiState& state)
    {
        Json json = Json::object();
        json["version"] = 1;
        Json panels = Json::object();
        for(uint32_t i = 0; i < PanelCount; ++i)
        {
            panels[Panels[i].Name] = state.PanelOpen[i];
        }
        json["panels"] = std::move(panels);
        Json gizmo = Json::object();
        gizmo["operation"] = std::string(getGizmoOperationName(state.Gizmo.Operation));
        gizmo["space"] = std::string(getGizmoSpaceName(state.Gizmo.Space));
        gizmo["snap"] = state.Gizmo.Snap;
        gizmo["translate_snap"] = state.Gizmo.TranslateSnap;
        gizmo["rotate_snap"] = state.Gizmo.RotateSnap;
        gizmo["scale_snap"] = state.Gizmo.ScaleSnap;
        json["gizmo"] = std::move(gizmo);
        Json overlays = Json::object();
        overlays["grid"] = state.Overlays.Grid;
        overlays["axes"] = state.Overlays.Axes;
        overlays["glyphs"] = state.Overlays.Glyphs;
        overlays["scene_glyphs"] = state.Overlays.SceneGlyphs;
        overlays["links"] = state.Overlays.Links;
        overlays["mechanism"] = std::string(getMechanismModeName(state.Overlays.Mechanism));
        overlays["mesh_shapes_opacity"] = state.Overlays.MeshShapesOpacity;
        overlays["outline"] = state.Overlays.Outline;
        overlays["gizmo"] = state.Overlays.Gizmo;
        overlays["trails"] = state.Overlays.Trails;
        overlays["trail_samples"] = state.Overlays.TrailSamples;
        overlays["colliders"] = state.Overlays.Colliders;
        overlays["contacts"] = state.Overlays.Contacts;
        json["overlays"] = std::move(overlays);
        json["quality"] = qualityToJson(state.Quality);
        json["rotation_display"] = std::string(getRotationDisplayName(state.Rotation));
        json["font_size"] = state.FontSize;
        json["ui_scale"] = state.UiScale;
        json["layout_version"] = LayoutVersion;
        Json recent = Json::array();
        for(const std::string& file : state.RecentFiles)
        {
            recent.push_back(file);
        }
        json["recent_files"] = std::move(recent);
        return json;
    }

    void preferencesFromJson(const Json& json, UiState& state, std::vector<std::string>& warnings)
    {
        if(!json.is_object())
        {
            warnings.push_back("the preferences are not a JSON object");
            return;
        }
        if(const Json* panels = jsonFind(json, "panels"); panels != nullptr && panels->is_object())
        {
            for(uint32_t i = 0; i < PanelCount; ++i)
            {
                readBool(*panels, Panels[i].Name, state.PanelOpen[i], warnings);
            }
        }
        if(const Json* gizmo = jsonFind(json, "gizmo"); gizmo != nullptr && gizmo->is_object())
        {
            std::string text;
            if(const Json* member = jsonFind(*gizmo, "operation"); member != nullptr && !(jsonToString(*member, text) && parseGizmoOperation(text, state.Gizmo.Operation)))
            {
                warnings.push_back("gizmo.operation: not an operation");
            }
            if(const Json* member = jsonFind(*gizmo, "space"); member != nullptr && !(jsonToString(*member, text) && parseGizmoSpace(text, state.Gizmo.Space)))
            {
                warnings.push_back("gizmo.space: not a space");
            }
            readBool(*gizmo, "snap", state.Gizmo.Snap, warnings);
            readStep(*gizmo, "translate_snap", state.Gizmo.TranslateSnap, warnings);
            readStep(*gizmo, "rotate_snap", state.Gizmo.RotateSnap, warnings);
            readStep(*gizmo, "scale_snap", state.Gizmo.ScaleSnap, warnings);
        }
        if(const Json* overlays = jsonFind(json, "overlays"); overlays != nullptr && overlays->is_object())
        {
            readBool(*overlays, "grid", state.Overlays.Grid, warnings);
            readBool(*overlays, "axes", state.Overlays.Axes, warnings);
            readBool(*overlays, "glyphs", state.Overlays.Glyphs, warnings);
            readBool(*overlays, "scene_glyphs", state.Overlays.SceneGlyphs, warnings);
            readBool(*overlays, "links", state.Overlays.Links, warnings);
            if(const Json* mechanism = jsonFind(*overlays, "mechanism"))
            {
                std::string name;
                MechanismMode mode = state.Overlays.Mechanism;
                if(jsonToString(*mechanism, name) && parseViewportMechanism(name, mode))
                {
                    state.Overlays.Mechanism = mode;
                }
                else
                {
                    warnings.push_back("overlays.mechanism: not meshes, shapes, wires or both");
                }
            }
            if(const Json* meshOpacity = jsonFind(*overlays, "mesh_shapes_opacity"))
            {
                double opacity = 0.0;
                if(jsonToDouble(*meshOpacity, opacity) && std::isfinite(opacity) && opacity >= 0.0 && opacity <= 1.0)
                {
                    state.Overlays.MeshShapesOpacity = opacity;
                }
                else
                {
                    warnings.push_back("overlays.mesh_shapes_opacity: expected a number from 0 to 1");
                }
            }
            readBool(*overlays, "outline", state.Overlays.Outline, warnings);
            readBool(*overlays, "gizmo", state.Overlays.Gizmo, warnings);
            readBool(*overlays, "trails", state.Overlays.Trails, warnings);
            readBool(*overlays, "colliders", state.Overlays.Colliders, warnings);
            readBool(*overlays, "contacts", state.Overlays.Contacts, warnings);
            if(const Json* samples = jsonFind(*overlays, "trail_samples"))
            {
                int64_t count = 0;
                if(jsonToInt(*samples, count) && count >= 2 && count <= static_cast<int64_t>(MaxTrailSamples))
                {
                    state.Overlays.TrailSamples = static_cast<uint32_t>(count);
                }
                else
                {
                    warnings.push_back("overlays.trail_samples: expected an integer from 2 to " + std::to_string(MaxTrailSamples));
                }
            }
        }
        if(const Json* quality = jsonFind(json, "quality"))
        {
            //a damaged member keeps its default, and the others are taken
            std::vector<QualityIssue> issues;
            if(!qualityFromJson(*quality, state.Quality, issues))
            {
                warnings.push_back("quality: not an object");
            }
            for(const QualityIssue& issue : issues)
            {
                warnings.push_back("quality." + issue.Member + ": " + issue.Message);
            }
        }
        if(const Json* size = jsonFind(json, "font_size"))
        {
            double value = 0.0;
            if(jsonToDouble(*size, value) && value >= MinFontSize && value <= MaxFontSize)
            {
                state.FontSize = value;
            }
            else
            {
                warnings.push_back("font_size: expected a number from 10 to 32");
            }
        }
        if(const Json* scale = jsonFind(json, "ui_scale"))
        {
            double value = 0.0;
            if(jsonToDouble(*scale, value) && value >= MinUiScale && value <= MaxUiScale)
            {
                state.UiScale = value;
            }
            else
            {
                warnings.push_back("ui_scale: expected a number from 0.75 to 2");
            }
        }
        if(const Json* rotation = jsonFind(json, "rotation_display"))
        {
            std::string text;
            if(!jsonToString(*rotation, text) || !parseRotationDisplay(text, state.Rotation))
            {
                warnings.push_back("rotation_display: expected 'euler' or 'quaternion'");
            }
        }
        if(const Json* recent = jsonFind(json, "recent_files"); recent != nullptr && recent->is_array())
        {
            state.RecentFiles.clear();
            for(const Json& entry : *recent)
            {
                std::string file;
                if(state.RecentFiles.size() < MaxRecentFiles && jsonToString(entry, file) && !file.empty() && file.size() <= 4096 && std::find(state.RecentFiles.begin(), state.RecentFiles.end(), file) == state.RecentFiles.end())
                {
                    state.RecentFiles.push_back(file);
                }
            }
        }
    }

    std::string resolveConfigDirectory(const std::string& given, bool disabled, bool headless)
    {
        if(disabled)
        {
            return {};
        }
        if(!given.empty())
        {
            return given;
        }
        if(const char* fromEnvironment = std::getenv("MSE_CONFIG_DIR"); fromEnvironment != nullptr && fromEnvironment[0] != '\0')
        {
            return fromEnvironment;
        }
        if(headless)
        {
            return {};
        }
        if(const char* xdg = std::getenv("XDG_CONFIG_HOME"); xdg != nullptr && xdg[0] != '\0')
        {
            return (std::filesystem::path(xdg) / "msim-editor").string();
        }
        if(const char* home = std::getenv("HOME"); home != nullptr && home[0] != '\0')
        {
            return (std::filesystem::path(home) / ".config" / "msim-editor").string();
        }
#ifdef _WIN32
        if(const char* appData = std::getenv("APPDATA"); appData != nullptr && appData[0] != '\0')
        {
            return (std::filesystem::path(appData) / "msim-editor").string();
        }
        if(const char* localAppData = std::getenv("LOCALAPPDATA"); localAppData != nullptr && localAppData[0] != '\0')
        {
            return (std::filesystem::path(localAppData) / "msim-editor").string();
        }
        if(const char* userProfile = std::getenv("USERPROFILE"); userProfile != nullptr && userProfile[0] != '\0')
        {
            return (std::filesystem::path(userProfile) / ".config" / "msim-editor").string();
        }
#endif
        return {};
    }

    void loadPreferences(const std::string& directory, UiState& state, std::string& layout, std::vector<std::string>& warnings, std::vector<std::string>* notes)
    {
        //the layout's version: what preferences.json says (none: version 1, the layout before the window identities)
        int64_t layoutVersion = 1;
        layout.clear();
        if(directory.empty())
        {
            return;
        }
        std::error_code code;
        const std::filesystem::path preferences = std::filesystem::path(directory) / "preferences.json";
        if(std::filesystem::is_regular_file(preferences, code))
        {
            if(std::filesystem::file_size(preferences, code) > MaxPreferencesBytes)
            {
                warnings.push_back(preferences.string() + ": too large to be a preferences file; not read");
            }
            else if(const std::optional<std::string> text = readTextFile(preferences))
            {
                std::string error;
                if(const std::optional<Json> json = parseJson(*text, error))
                {
                    preferencesFromJson(*json, state, warnings);
                    if(const Json* version = json->is_object() ? jsonFind(*json, "layout_version") : nullptr)
                    {
                        jsonToInt(*version, layoutVersion);
                    }
                }
                else
                {
                    warnings.push_back(preferences.string() + ": " + error);
                    //a damaged file says nothing about the layout's version: the layout beside it is kept
                    layoutVersion = LayoutVersion;
                }
            }
            else
            {
                warnings.push_back(preferences.string() + ": cannot be read");
            }
        }
        const std::filesystem::path layoutFile = std::filesystem::path(directory) / "layout.ini";
        if(std::filesystem::is_regular_file(layoutFile, code) && std::filesystem::file_size(layoutFile, code) <= MaxLayoutBytes)
        {
            if(layoutVersion != LayoutVersion)
            {
                //the windows had other identities: their saved places would not be found, and the default layout is
                //what a new version starts with
                if(notes != nullptr)
                {
                    notes->push_back(layoutFile.string() + " is a layout of version " + std::to_string(layoutVersion) + " (this editor's is " + std::to_string(LayoutVersion) + "): it is not loaded, the default layout is used");
                }
            }
            else if(std::optional<std::string> text = readTextFile(layoutFile))
            {
                layout = std::move(*text);
            }
        }
    }

    bool savePreferences(const std::string& directory, const UiState& state, const std::string& layout, std::string& error)
    {
        if(directory.empty())
        {
            error = "there is no preferences directory";
            return false;
        }
        //a recent file's name that is not valid UTF-8 is written with replacement characters: still a valid file
        std::string text;
        formatJson(preferencesToJson(state), JsonStyle::PRETTY, text);
        const std::filesystem::path base(directory);
        if(!writeTextFile(base / "preferences.json", text) || !writeTextFile(base / "layout.ini", layout))
        {
            error = "cannot write the preferences into " + directory;
            return false;
        }
        return true;
    }
}
