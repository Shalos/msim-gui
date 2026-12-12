#include "commandsets.h"

#include <algorithm>
#include <cmath>
#include <optional>

#include "viewmath.h"

#include "mse/core/events.h"
#include "mse/core/keycodes.h"
#include "mse/core/fileio.h"
#include "mse/protocol/base64.h"
#include "mse/render/image.h"

// The commands about the user interface (ui.*), the viewport (view.*) and pictures (render.*). They change the
// session's UiState, never the document. Those that need frames - injected input, screenshots, picking - run them
// through the session's FrameHost and are answered after them; without one they fail with a message.
namespace mse::editor
{
    namespace
    {
        // Longest text ui.type takes in one request (bytes of UTF-8).
        constexpr uint32_t MaxTypedBytes = 4096;
        // Most steps of one ui.drag.
        constexpr uint32_t MaxDragSteps = 120;

        struct KeyName
        {
            const char* Name;
            KeyCode Key;
        };

        constexpr KeyName KeyNames[] = {
            {"enter", KeyCode::ENTER},
            {"escape", KeyCode::ESCAPE},
            {"tab", KeyCode::TAB},
            {"backspace", KeyCode::BACKSPACE},
            {"delete", KeyCode::DELETE},
            {"insert", KeyCode::INSERT},
            {"space", KeyCode::SPACE},
            {"left", KeyCode::LEFT},
            {"right", KeyCode::RIGHT},
            {"up", KeyCode::UP},
            {"down", KeyCode::DOWN},
            {"home", KeyCode::HOME},
            {"end", KeyCode::END},
            {"page_up", KeyCode::PAGE_UP},
            {"page_down", KeyCode::PAGE_DOWN},
            {"minus", KeyCode::MINUS},
            {"equal", KeyCode::EQUAL},
            {"comma", KeyCode::COMMA},
            {"period", KeyCode::PERIOD},
            {"slash", KeyCode::SLASH},
            {"f1", KeyCode::F1},
            {"f2", KeyCode::F2},
            {"f3", KeyCode::F3},
            {"f4", KeyCode::F4},
            {"f5", KeyCode::F5},
            {"f6", KeyCode::F6},
            {"f7", KeyCode::F7},
            {"f8", KeyCode::F8},
            {"f9", KeyCode::F9},
            {"f10", KeyCode::F10},
            {"f11", KeyCode::F11},
            {"f12", KeyCode::F12},
        };

        // "a" ... "z", "0" ... "9" and the names above.
        bool parseKey(const std::string& name, KeyCode& key)
        {
            if(name.size() == 1 && name[0] >= 'a' && name[0] <= 'z')
            {
                key = static_cast<KeyCode>(static_cast<uint16_t>(KeyCode::A) + static_cast<uint16_t>(name[0] - 'a'));
                return true;
            }
            if(name.size() == 1 && name[0] >= '0' && name[0] <= '9')
            {
                key = static_cast<KeyCode>(static_cast<uint16_t>(KeyCode::D0) + static_cast<uint16_t>(name[0] - '0'));
                return true;
            }
            for(const KeyName& entry : KeyNames)
            {
                if(name == entry.Name)
                {
                    key = entry.Key;
                    return true;
                }
            }
            return false;
        }

        Json vec3Json(const Vec3& v)
        {
            return Json::array({v.x, v.y, v.z});
        }

        Json matrixJson(const Mat4& m)
        {
            Json json = Json::array();
            for(int32_t column = 0; column < 4; ++column)
            {
                for(int32_t row = 0; row < 4; ++row)
                {
                    json.push_back(m[column][row]);
                }
            }
            return json;
        }

        Json rectJson(const UiRect& rect)
        {
            Json json = Json::object();
            json["x"] = static_cast<double>(rect.X0);
            json["y"] = static_cast<double>(rect.Y0);
            json["width"] = static_cast<double>(rect.X1 - rect.X0);
            json["height"] = static_cast<double>(rect.Y1 - rect.Y0);
            return json;
        }

        // A parameter that is an array of `count` finite numbers.
        bool readNumbers(CommandContext& context, std::string_view key, uint32_t count, double* values)
        {
            const Json* json = context.Find(key);
            if(json == nullptr || !json->is_array() || json->size() != count)
            {
                return context.FailParam(key, "expected an array of " + std::to_string(count) + " numbers");
            }
            for(uint32_t i = 0; i < count; ++i)
            {
                if(!jsonToDouble((*json)[i], values[i]) || !std::isfinite(values[i]))
                {
                    return context.FailParam(key, "expected an array of " + std::to_string(count) + " finite numbers");
                }
            }
            return true;
        }

        bool readOptionalBool(CommandContext& context, std::string_view key, bool& value, bool& changed)
        {
            if(const Json* json = context.Find(key))
            {
                bool given = value;
                jsonToBool(*json, given);
                changed = changed || given != value;
                value = given;
            }
            return true;
        }

        // An optional number parameter inside [min, max].
        bool readOptionalNumber(CommandContext& context, std::string_view key, double min, double max, double& value, bool& changed)
        {
            const Json* json = context.Find(key);
            if(json == nullptr)
            {
                return true;
            }
            double given = 0.0;
            if(!jsonToDouble(*json, given) || !(given >= min) || !(given <= max))
            {
                return context.FailParam(key, "must be a number from " + formatDouble(min) + " to " + formatDouble(max));
            }
            changed = changed || given != value;
            value = given;
            return true;
        }

        // The program's frame loop, or nullptr after Fail.
        FrameHost* needFrames(CommandContext& context)
        {
            FrameHost* host = context.GetSession().GetFrameHost();
            if(host == nullptr)
            {
                context.FailCode(ErrorNeedsFrames, "this command needs frames, and this program draws none (no graphics device)");
            }
            return host;
        }

        bool runFrames(CommandContext& context, FrameHost& host, uint32_t count)
        {
            std::string error;
            if(!host.RunFrames(count, error))
            {
                return context.Fail(error.empty() ? "the frames could not be drawn" : error);
            }
            return true;
        }

        // The modifier keys a "modifiers" parameter names, as events (left keys).
        bool readModifiers(CommandContext& context, std::vector<KeyCode>& keys)
        {
            const Json* json = context.Find("modifiers");
            if(json == nullptr)
            {
                return true;
            }
            for(const Json& entry : *json)
            {
                std::string name;
                jsonToString(entry, name);
                const KeyCode key = name == "ctrl" ? KeyCode::LEFT_CONTROL : name == "shift" ? KeyCode::LEFT_SHIFT
                                                                         : name == "alt"     ? KeyCode::LEFT_ALT
                                                                                             : KeyCode::LEFT_SUPER;
                if(std::find(keys.begin(), keys.end(), key) == keys.end())
                {
                    keys.push_back(key);
                }
            }
            return true;
        }

        void postModifiers(FrameHost& host, const std::vector<KeyCode>& keys, bool pressed)
        {
            for(KeyCode key : keys)
            {
                host.PostEvent(Event::KeyChange(key, pressed));
            }
        }

        MouseButton readButton(CommandContext& context)
        {
            const std::string name = context.GetString("button", "left");
            return name == "right" ? MouseButton::RIGHT : name == "middle" ? MouseButton::MIDDLE
                                                                           : MouseButton::LEFT;
        }

        // A point of the frame given either by the name of an item of the last frame (its center, plus "offset")
        // or by pixel coordinates. `itemKey`: the parameter that may name the item; `xKey`, `yKey`: the
        // coordinates.
        bool resolvePoint(CommandContext& context, const Json* target, std::string_view path, float& x, float& y)
        {
            const UiState& ui = context.GetSession().GetUi();
            if(target == nullptr)
            {
                return context.FailParam(path, "is required: the name of an item, or [x, y] in pixels of the frame");
            }
            if(target->is_string())
            {
                std::string name;
                jsonToString(*target, name);
                const UiItem* item = findUiItem(ui, name);
                if(item == nullptr)
                {
                    return context.FailParam(path, "the last frame showed no item '" + name.substr(0, 96) + "'; ui.items lists what it showed");
                }
                if(!item->Visible)
                {
                    return context.FailParam(path, "the item '" + name.substr(0, 96) + "' is not visible (scrolled away, or its panel is hidden)");
                }
                x = 0.5f * (item->Rect.X0 + item->Rect.X1);
                y = 0.5f * (item->Rect.Y0 + item->Rect.Y1);
                return true;
            }
            double numbers[2] = {};
            if(!target->is_array() || target->size() != 2 || !jsonToDouble((*target)[0], numbers[0]) || !jsonToDouble((*target)[1], numbers[1]) || !std::isfinite(numbers[0]) || !std::isfinite(numbers[1]))
            {
                return context.FailParam(path, "expected the name of an item, or [x, y] in pixels of the frame");
            }
            x = static_cast<float>(numbers[0]);
            y = static_cast<float>(numbers[1]);
            return true;
        }

        bool applyOffset(CommandContext& context, float& x, float& y)
        {
            if(context.Find("offset") != nullptr)
            {
                double offset[2] = {};
                if(!readNumbers(context, "offset", 2, offset))
                {
                    return false;
                }
                x += static_cast<float>(offset[0]);
                y += static_cast<float>(offset[1]);
            }
            return true;
        }

        void frameResult(CommandContext& context)
        {
            context.Result()["frame"] = context.GetSession().GetUi().Frame;
        }

        // --- ui.* ---

        bool uiGet(CommandContext& context)
        {
            const EditorSession& session = context.GetSession();
            const UiState& ui = session.GetUi();
            Json& result = context.Result();
            result["frames_available"] = session.GetFrameHost() != nullptr;
            result["frame"] = ui.Frame;
            result["width"] = ui.FrameWidth;
            result["height"] = ui.FrameHeight;
            Json panels = Json::array();
            for(uint32_t i = 0; i < PanelCount; ++i)
            {
                Json panel = Json::object();
                panel["name"] = getPanels()[i].Name;
                panel["title"] = getPanels()[i].Title;
                panel["open"] = ui.PanelOpen[i];
                panels.push_back(std::move(panel));
            }
            result["panels"] = std::move(panels);
            result["palette_open"] = ui.PaletteOpen;
            result["rotation_display"] = std::string(getRotationDisplayName(ui.Rotation));
            result["font_size"] = ui.FontSize;
            result["ui_scale"] = ui.UiScale;
            Json recent = Json::array();
            for(const std::string& file : ui.RecentFiles)
            {
                recent.push_back(file);
            }
            result["recent_files"] = std::move(recent);
            result["config_directory"] = session.GetConfigDirectory().empty() ? Json(nullptr) : Json(session.GetConfigDirectory());
            const InspectedItem inspected = getInspected(session);
            Json item = Json::object();
            item["item"] = std::string(getInspectedKindName(inspected.Kind));
            item["parameter"] = inspected.Kind == InspectedKind::PARAMETER ? Json(inspected.Parameter) : Json(nullptr);
            result["inspected"] = std::move(item);
            return true;
        }

        // What Properties shows besides the entities: the settings, the solver, the parameters or one of them. UI
        // state: no history, the document stays unmodified.
        bool uiInspect(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            InspectedKind kind = InspectedKind::ENTITY;
            parseInspectedKind(context.GetString("item"), kind);
            std::string parameter;
            if(const Json* given = context.Find("parameter"); given != nullptr && !given->is_null())
            {
                jsonToString(*given, parameter);
            }
            if(kind == InspectedKind::PARAMETER)
            {
                const PropertyList& parameters = session.GetScene().GetSettings().Parameters;
                const bool known = std::any_of(parameters.begin(), parameters.end(), [&parameter](const Property& property)
                                               {
                                                   return property.Name == parameter;
                                               });
                if(context.Find("parameter") == nullptr)
                {
                    return context.FailParam("parameter", "is required with the item parameter");
                }
                if(!known)
                {
                    std::string names;
                    for(uint64_t i = 0; i < parameters.size() && i < 20; ++i)
                    {
                        names += (names.empty() ? "" : ", ") + parameters[i].Name;
                    }
                    return context.FailParam("parameter", "the settings have no parameter '" + parameter.substr(0, 64) + "'" + (names.empty() ? std::string("; they have none") : "; they have " + names));
                }
            }
            else
            {
                parameter.clear();
            }
            const InspectedItem before = getInspected(session);
            session.GetUi().Inspected = InspectedItem{kind, parameter, session.GetSelectionSerial()};
            const InspectedItem after = getInspected(session);
            Json& result = context.Result();
            result["item"] = std::string(getInspectedKindName(after.Kind));
            result["parameter"] = after.Kind == InspectedKind::PARAMETER ? Json(after.Parameter) : Json(nullptr);
            result["changed"] = before.Kind != after.Kind || before.Parameter != after.Parameter;
            return true;
        }

        // A panel that was removed: refused with where its controls are now.
        bool refuseRemovedPanel(CommandContext& context)
        {
            std::string_view replacement;
            if(findRemovedPanel(context.GetString("panel"), replacement))
            {
                return context.FailAt("panel", ErrorPanelRemoved, "the panel '" + context.GetString("panel") + "' was removed: " + std::string(replacement));
            }
            //the schema's list of names lets no other name through; were it to, it is refused, not ignored
            return context.FailParam("panel", "unknown panel '" + context.GetString("panel") + "'");
        }

        bool uiSetPanel(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            PanelId panel = PanelId::VIEWPORT;
            if(!findPanel(context.GetString("panel"), panel))
            {
                return refuseRemovedPanel(context);
            }
            bool open = true;
            jsonToBool(*context.Find("open"), open);
            bool& state = ui.PanelOpen[static_cast<uint32_t>(panel)];
            context.Result()["changed"] = state != open;
            state = open;
            return true;
        }

        bool uiFocus(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            PanelId panel = PanelId::VIEWPORT;
            if(!findPanel(context.GetString("panel"), panel))
            {
                return refuseRemovedPanel(context);
            }
            ui.PanelOpen[static_cast<uint32_t>(panel)] = true;
            ui.FocusRequested = true;
            ui.FocusPanel = panel;
            return true;
        }

        bool uiResetLayout(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            for(uint32_t i = 0; i < PanelCount; ++i)
            {
                ui.PanelOpen[i] = getPanels()[i].OpenByDefault;
            }
            ui.OpenScopes.clear();
            ui.FocusScope = 0;
            ui.Jacobian.ActiveMatrix = SimMatrixKind::JACOBIAN;
            ui.Jacobian.ShowPlot = false;
            ui.Jacobian.SelectedCells.clear();
            ui.FocusJacobianPlot = false;
            ui.States.SelectedState = Uuid();
            ui.States.PreviewInViewport = false;
            ui.ResetLayout = true;
            return true;
        }

        bool uiSetOptions(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            //every value checked before any is set: a refused call changes nothing
            if(context.Find("font_size") != nullptr)
            {
                const double size = context.GetNumber("font_size");
                if(!(size >= MinFontSize && size <= MaxFontSize))
                {
                    return context.FailParam("font_size", "expected a number from 10 to 32");
                }
            }
            if(context.Find("ui_scale") != nullptr)
            {
                const double scale = context.GetNumber("ui_scale");
                if(!(scale >= MinUiScale && scale <= MaxUiScale))
                {
                    return context.FailParam("ui_scale", "expected a number from 0.75 to 2");
                }
            }
            bool changed = false;
            if(const Json* rotation = context.Find("rotation_display"))
            {
                std::string name;
                jsonToString(*rotation, name);
                RotationDisplay display = ui.Rotation;
                parseRotationDisplay(name, display);
                changed = changed || display != ui.Rotation;
                ui.Rotation = display;
            }
            readOptionalBool(context, "palette_open", ui.PaletteOpen, changed);
            if(context.Find("font_size") != nullptr)
            {
                const double size = context.GetNumber("font_size");
                changed = changed || size != ui.FontSize;
                ui.FontSize = size;
            }
            if(context.Find("ui_scale") != nullptr)
            {
                const double scale = context.GetNumber("ui_scale");
                changed = changed || scale != ui.UiScale;
                ui.UiScale = scale;
            }
            context.Result()["changed"] = changed;
            return true;
        }

        bool uiSavePreferences(CommandContext& context)
        {
            const EditorSession& session = context.GetSession();
            if(session.GetConfigDirectory().empty())
            {
                return context.Fail("this run keeps no preferences: start msim-editor with --config-dir DIR (a headless run has none by default)");
            }
            FrameHost* host = session.GetFrameHost();
            std::string error;
            if(!savePreferences(session.GetConfigDirectory(), session.GetUi(), host != nullptr ? host->GetLayout() : std::string(), error))
            {
                return context.Fail(error);
            }
            context.Result()["directory"] = session.GetConfigDirectory();
            return true;
        }

        bool uiFrames(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            if(host == nullptr)
            {
                return false;
            }
            const int64_t count = context.GetInteger("count", 1);
            if(count < 1 || count > MaxFramesPerRequest)
            {
                return context.FailParam("count", "must be from 1 to " + std::to_string(MaxFramesPerRequest));
            }
            if(!runFrames(context, *host, static_cast<uint32_t>(count)))
            {
                return false;
            }
            frameResult(context);
            return true;
        }

        bool uiItems(CommandContext& context)
        {
            const UiState& ui = context.GetSession().GetUi();
            if(ui.Frame == 0)
            {
                return context.FailCode(ErrorNeedsFrames, context.GetSession().GetFrameHost() != nullptr ? "no frame was drawn yet: execute ui.frames first" : "this command needs frames, and this program draws none (no graphics device)");
            }
            const std::string prefix = context.GetString("prefix");
            bool visibleOnly = false;
            if(const Json* flag = context.Find("visible_only"))
            {
                jsonToBool(*flag, visibleOnly);
            }
            Json items = Json::array();
            for(const UiItem& item : ui.Items)
            {
                if(item.Name.compare(0, prefix.size(), prefix) != 0 || (visibleOnly && !item.Visible))
                {
                    continue;
                }
                Json json = rectJson(item.Rect);
                json["name"] = item.Name;
                json["visible"] = item.Visible;
                json["enabled"] = item.Enabled;
                json["text"] = item.Text;
                items.push_back(std::move(json));
            }
            context.Result()["items"] = std::move(items);
            context.Result()["dropped"] = ui.DroppedItems;
            frameResult(context);
            return true;
        }

        bool uiMouseMove(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            float x = 0.0f;
            float y = 0.0f;
            if(host == nullptr || !resolvePoint(context, context.Find("to"), "to", x, y) || !applyOffset(context, x, y))
            {
                return false;
            }
            host->PostEvent(Event::MouseMove(x, y));
            if(!runFrames(context, *host, 2))
            {
                return false;
            }
            frameResult(context);
            return true;
        }

        bool uiMouseButton(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            if(host == nullptr)
            {
                return false;
            }
            bool pressed = true;
            jsonToBool(*context.Find("pressed"), pressed);
            host->PostEvent(Event::MouseButtonChange(readButton(context), pressed));
            if(!runFrames(context, *host, 2))
            {
                return false;
            }
            frameResult(context);
            return true;
        }

        bool uiClick(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            float x = 0.0f;
            float y = 0.0f;
            std::vector<KeyCode> modifiers;
            if(host == nullptr || !resolvePoint(context, context.Find("at"), "at", x, y) || !applyOffset(context, x, y) || !readModifiers(context, modifiers))
            {
                return false;
            }
            const int64_t count = context.GetInteger("count", 1);
            if(count < 1 || count > 2)
            {
                return context.FailParam("count", "must be 1 or 2");
            }
            const MouseButton button = readButton(context);
            //one event per frame, as a hand would produce them: the pointer arrives, the button goes down, up
            postModifiers(*host, modifiers, true);
            host->PostEvent(Event::MouseMove(x, y));
            bool ok = runFrames(context, *host, 1);
            for(int64_t i = 0; ok && i < count; ++i)
            {
                host->PostEvent(Event::MouseButtonChange(button, true));
                ok = runFrames(context, *host, 1);
                //released also after a failure, so that no button stays down in the user interface
                host->PostEvent(Event::MouseButtonChange(button, false));
                ok = ok && runFrames(context, *host, 1);
            }
            postModifiers(*host, modifiers, false);
            //what the click caused is drawn, and the list of items is that of the new state
            ok = ok && runFrames(context, *host, 2);
            if(!ok)
            {
                return false;
            }
            Json at = Json::array({static_cast<double>(x), static_cast<double>(y)});
            context.Result()["at"] = std::move(at);
            frameResult(context);
            return true;
        }

        bool uiDrag(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            float x0 = 0.0f;
            float y0 = 0.0f;
            std::vector<KeyCode> modifiers;
            if(host == nullptr || !resolvePoint(context, context.Find("from"), "from", x0, y0) || !readModifiers(context, modifiers))
            {
                return false;
            }
            float x1 = x0;
            float y1 = y0;
            if(context.Find("to") != nullptr)
            {
                if(!resolvePoint(context, context.Find("to"), "to", x1, y1))
                {
                    return false;
                }
            }
            else if(context.Find("by") != nullptr)
            {
                double by[2] = {};
                if(!readNumbers(context, "by", 2, by))
                {
                    return false;
                }
                x1 += static_cast<float>(by[0]);
                y1 += static_cast<float>(by[1]);
            }
            else
            {
                return context.FailParam("to", "give 'to' (an item or [x, y]) or 'by' ([dx, dy])");
            }
            const int64_t steps = context.GetInteger("steps", 8);
            if(steps < 1 || steps > MaxDragSteps)
            {
                return context.FailParam("steps", "must be from 1 to " + std::to_string(MaxDragSteps));
            }
            bool release = true;
            if(const Json* flag = context.Find("release"))
            {
                jsonToBool(*flag, release);
            }
            const MouseButton button = readButton(context);
            postModifiers(*host, modifiers, true);
            host->PostEvent(Event::MouseMove(x0, y0));
            bool ok = runFrames(context, *host, 1);
            host->PostEvent(Event::MouseButtonChange(button, true));
            ok = ok && runFrames(context, *host, 1);
            for(int64_t i = 1; ok && i <= steps; ++i)
            {
                const float t = static_cast<float>(i) / static_cast<float>(steps);
                host->PostEvent(Event::MouseMove(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t));
                ok = runFrames(context, *host, 1);
            }
            if(release || !ok)
            {
                host->PostEvent(Event::MouseButtonChange(button, false));
                ok = runFrames(context, *host, 1) && ok;
            }
            postModifiers(*host, modifiers, false);
            ok = ok && runFrames(context, *host, 2);
            if(!ok)
            {
                return false;
            }
            context.Result()["from"] = Json::array({static_cast<double>(x0), static_cast<double>(y0)});
            context.Result()["to"] = Json::array({static_cast<double>(x1), static_cast<double>(y1)});
            frameResult(context);
            return true;
        }

        bool uiScroll(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            if(host == nullptr)
            {
                return false;
            }
            if(context.Find("at") != nullptr)
            {
                float x = 0.0f;
                float y = 0.0f;
                if(!resolvePoint(context, context.Find("at"), "at", x, y))
                {
                    return false;
                }
                host->PostEvent(Event::MouseMove(x, y));
                if(!runFrames(context, *host, 1))
                {
                    return false;
                }
            }
            const double dx = context.GetNumber("dx", 0.0);
            const double dy = context.GetNumber("dy", 0.0);
            if(!std::isfinite(dx) || !std::isfinite(dy) || std::fabs(dx) > 1000.0 || std::fabs(dy) > 1000.0)
            {
                return context.FailParam("dy", "the scroll offsets must be between -1000 and 1000");
            }
            host->PostEvent(Event::MouseScroll(static_cast<float>(dx), static_cast<float>(dy)));
            if(!runFrames(context, *host, 2))
            {
                return false;
            }
            frameResult(context);
            return true;
        }

        bool uiKey(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            std::vector<KeyCode> modifiers;
            if(host == nullptr || !readModifiers(context, modifiers))
            {
                return false;
            }
            const std::string name = context.GetString("key");
            KeyCode key = KeyCode::UNKNOWN;
            if(!parseKey(name, key))
            {
                return context.FailParam("key", "there is no key '" + name.substr(0, 32) + "': use a letter, a digit, or a name such as enter, escape, tab, delete, left, f2");
            }
            const std::string action = context.GetString("action", "tap");
            bool ok = true;
            if(action != "release")
            {
                postModifiers(*host, modifiers, true);
                host->PostEvent(Event::KeyChange(key, true));
                ok = runFrames(context, *host, 1);
            }
            if(action != "press")
            {
                host->PostEvent(Event::KeyChange(key, false));
                postModifiers(*host, modifiers, false);
                ok = runFrames(context, *host, 1) && ok;
            }
            ok = ok && runFrames(context, *host, 2);
            if(!ok)
            {
                return false;
            }
            frameResult(context);
            return true;
        }

        bool uiType(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            if(host == nullptr)
            {
                return false;
            }
            const std::string text = context.GetString("text");
            if(text.size() > MaxTypedBytes || !isValidUtf8(text))
            {
                return context.FailParam("text", "must be valid UTF-8 of at most " + std::to_string(MaxTypedBytes) + " bytes");
            }
            //decode UTF-8 (valid by the check above) into code points, one text event each
            uint32_t characters = 0;
            for(uint64_t i = 0; i < text.size();)
            {
                const uint8_t lead = static_cast<uint8_t>(text[i]);
                const uint32_t length = lead < 0x80 ? 1u : lead < 0xe0 ? 2u
                                                       : lead < 0xf0   ? 3u
                                                                       : 4u;
                uint32_t codepoint = length == 1 ? lead : lead & (0xffu >> (length + 1));
                for(uint32_t k = 1; k < length; ++k)
                {
                    codepoint = (codepoint << 6) | (static_cast<uint8_t>(text[i + k]) & 0x3fu);
                }
                host->PostEvent(Event::Text(codepoint));
                i += length;
                ++characters;
            }
            bool ok = runFrames(context, *host, 1);
            bool enter = false;
            if(const Json* flag = context.Find("enter"))
            {
                jsonToBool(*flag, enter);
            }
            if(enter)
            {
                host->PostEvent(Event::KeyChange(KeyCode::ENTER, true));
                ok = runFrames(context, *host, 1) && ok;
                host->PostEvent(Event::KeyChange(KeyCode::ENTER, false));
                ok = runFrames(context, *host, 1) && ok;
            }
            ok = ok && runFrames(context, *host, 2);
            if(!ok)
            {
                return false;
            }
            context.Result()["characters"] = characters;
            frameResult(context);
            return true;
        }

        bool writePicture(CommandContext& context, const Image& image)
        {
            const std::string path = context.GetString("path");
            if(path.empty())
            {
                return context.FailParam("path", "must not be empty");
            }
            if(!image.IsValid() || !writePng(path, image))
            {
                return context.FailAt("path", ErrorFile, "the picture could not be written to '" + path.substr(0, 256) + "'");
            }
            context.Result()["path"] = path;
            context.Result()["width"] = image.Width;
            context.Result()["height"] = image.Height;
            return true;
        }

        // The largest picture file an answer carries (4 MiB; as base64 a third more), and how often a picture is
        // halved to get there: 4096 x 4096 of noise fits after three.
        constexpr uint64_t MaxInlinePictureBytes = 4ull * 1024 * 1024;
        constexpr uint32_t MaxInlineHalvings = 6;

        // Cuts the rectangle of the item `name` out of a captured frame. Returns false after FailParam(parameter).
        bool cropItem(CommandContext& context, const Image& frame, const std::string& name, std::string_view parameter, Image& part)
        {
            //the item as the captured frame showed it
            const UiItem* item = findUiItem(context.GetSession().GetUi(), name);
            if(item == nullptr)
            {
                return context.FailParam(parameter, "the frame showed no item '" + name.substr(0, 96) + "'; ui.items lists what it showed");
            }
            const uint32_t x0 = static_cast<uint32_t>(std::clamp(std::floor(item->Rect.X0), 0.0f, static_cast<float>(frame.Width)));
            const uint32_t y0 = static_cast<uint32_t>(std::clamp(std::floor(item->Rect.Y0), 0.0f, static_cast<float>(frame.Height)));
            const uint32_t x1 = static_cast<uint32_t>(std::clamp(std::ceil(item->Rect.X1), 0.0f, static_cast<float>(frame.Width)));
            const uint32_t y1 = static_cast<uint32_t>(std::clamp(std::ceil(item->Rect.Y1), 0.0f, static_cast<float>(frame.Height)));
            if(x1 <= x0 || y1 <= y0)
            {
                return context.FailParam(parameter, "the item '" + name.substr(0, 96) + "' lies outside the frame");
            }
            part = Image(x1 - x0, y1 - y0);
            for(uint32_t y = y0; y < y1; ++y)
            {
                std::copy_n(frame.Pixels.data() + (static_cast<uint64_t>(y) * frame.Width + x0) * 4, static_cast<uint64_t>(x1 - x0) * 4, part.Pixels.data() + static_cast<uint64_t>(y - y0) * part.Width * 4);
            }
            return true;
        }

        bool uiScreenshot(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            if(host == nullptr)
            {
                return false;
            }
            Image frame;
            std::string error;
            if(!host->CaptureFrame(frame, error) || !frame.IsValid())
            {
                return context.Fail(error.empty() ? "the frame could not be captured" : error);
            }
            const std::string name = context.GetString("item");
            if(name.empty())
            {
                return writePicture(context, frame);
            }
            Image part;
            return cropItem(context, frame, name, "item", part) && writePicture(context, part);
        }

        // Makes a picture at most `width` x `height` pixels by averaging the pixels that fall into each new one
        // (a box filter in linear 8-bit values: what a thumbnail needs). The aspect is kept; a picture that fits
        // is returned as it is. 0 means no limit in that direction.
        Image fitPicture(const Image& source, uint32_t width, uint32_t height)
        {
            double factor = 1.0;
            if(width != 0 && source.Width > width)
            {
                factor = std::min(factor, static_cast<double>(width) / source.Width);
            }
            if(height != 0 && source.Height > height)
            {
                factor = std::min(factor, static_cast<double>(height) / source.Height);
            }
            if(factor >= 1.0)
            {
                return source;
            }
            const uint32_t newWidth = std::max<uint32_t>(1, static_cast<uint32_t>(std::floor(source.Width * factor)));
            const uint32_t newHeight = std::max<uint32_t>(1, static_cast<uint32_t>(std::floor(source.Height * factor)));
            Image fitted(newWidth, newHeight);
            for(uint32_t y = 0; y < newHeight; ++y)
            {
                //the rows and columns of the source that this pixel covers: at least one each
                const uint32_t y0 = static_cast<uint32_t>(static_cast<uint64_t>(y) * source.Height / newHeight);
                const uint32_t y1 = std::max(y0 + 1, static_cast<uint32_t>(static_cast<uint64_t>(y + 1) * source.Height / newHeight));
                for(uint32_t x = 0; x < newWidth; ++x)
                {
                    const uint32_t x0 = static_cast<uint32_t>(static_cast<uint64_t>(x) * source.Width / newWidth);
                    const uint32_t x1 = std::max(x0 + 1, static_cast<uint32_t>(static_cast<uint64_t>(x + 1) * source.Width / newWidth));
                    uint64_t sums[4] = {0, 0, 0, 0};
                    for(uint32_t sy = y0; sy < y1; ++sy)
                    {
                        const uint8_t* row = source.GetPixel(x0, sy);
                        for(uint32_t sx = 0; sx < x1 - x0; ++sx)
                        {
                            for(uint32_t channel = 0; channel < 4; ++channel)
                            {
                                sums[channel] += row[sx * 4 + channel];
                            }
                        }
                    }
                    const uint64_t count = static_cast<uint64_t>(y1 - y0) * (x1 - x0);
                    uint8_t* pixel = fitted.GetPixel(x, y);
                    for(uint32_t channel = 0; channel < 4; ++channel)
                    {
                        pixel[channel] = static_cast<uint8_t>((sums[channel] + count / 2) / count);
                    }
                }
            }
            return fitted;
        }

        bool agentScreenshot(CommandContext& context)
        {
            const std::string target = context.GetString("target", "frame");
            const std::string path = context.GetString("path");
            bool inlined = false;
            if(const Json* flag = context.Find("inline"))
            {
                jsonToBool(*flag, inlined);
            }
            if(path.empty() && !inlined)
            {
                return context.FailParam("path", "give the file to write, or \"inline\": true to get the picture in the answer");
            }
            const int64_t maxWidth = context.GetInteger("max_width", 0);
            const int64_t maxHeight = context.GetInteger("max_height", 0);
            if(maxWidth < 0 || maxWidth > 16384)
            {
                return context.FailParam("max_width", "must be between 0 (no limit) and 16384");
            }
            if(maxHeight < 0 || maxHeight > 16384)
            {
                return context.FailParam("max_height", "must be between 0 (no limit) and 16384");
            }
            const int64_t maxBytes = context.GetInteger("max_bytes", static_cast<int64_t>(MaxInlinePictureBytes));
            if(maxBytes < 1024 || maxBytes > static_cast<int64_t>(MaxInlinePictureBytes))
            {
                return context.FailParam("max_bytes", "must be between 1024 and " + std::to_string(MaxInlinePictureBytes));
            }
            const uint64_t byteLimit = static_cast<uint64_t>(maxBytes);
            FrameHost* host = needFrames(context);
            if(host == nullptr)
            {
                return false;
            }
            EditorSession& session = context.GetSession();
            const CommandRegistry& registry = context.GetRegistry();
            std::string item = target;
            if(target.size() == 5 && target.rfind("plot", 0) == 0 && target[4] >= '1' && target[4] <= '9')
            {
                //a plot as its panel draws it: the panel is brought forward and laid out first
                Json focus = Json::object();
                focus["panel"] = target;
                const CommandOutcome focused = registry.Execute(session, "ui.focus", focus);
                if(focused.Status != CommandStatus::OK)
                {
                    return context.FailParam("target", focused.Error);
                }
                item = target + "/plot";
            }
            //frames first: a panel that was just opened or brought forward is laid out, and the viewport has drawn
            if(!runFrames(context, *host, 3))
            {
                return false;
            }
            Image picture;
            std::string error;
            if(target == "viewport")
            {
                if(!host->CaptureViewport(picture, error))
                {
                    return context.Fail(error.empty() ? "the viewport's picture could not be captured" : error);
                }
            }
            else
            {
                Image frame;
                if(!host->CaptureFrame(frame, error) || !frame.IsValid())
                {
                    return context.Fail(error.empty() ? "the frame could not be captured" : error);
                }
                if(target == "frame")
                {
                    picture = std::move(frame);
                }
                else if(!cropItem(context, frame, item, "target", picture))
                {
                    return false;
                }
            }
            if(!picture.IsValid())
            {
                return context.Fail("the picture is empty");
            }
            const uint32_t sourceWidth = picture.Width;
            const uint32_t sourceHeight = picture.Height;
            picture = fitPicture(picture, static_cast<uint32_t>(maxWidth), static_cast<uint32_t>(maxHeight));
            std::optional<std::vector<uint8_t>> png = encodePng(picture);
            //a picture in the answer is bounded: halved until its file fits (at most MaxInlineHalvings times)
            for(uint32_t halving = 0; inlined && png.has_value() && png->size() > byteLimit && halving < MaxInlineHalvings && picture.Width > 1 && picture.Height > 1; ++halving)
            {
                picture = fitPicture(picture, picture.Width / 2, picture.Height / 2);
                png = encodePng(picture);
            }
            if(!png.has_value() || (inlined && png->size() > byteLimit))
            {
                return context.Fail("the picture could not be encoded within " + std::to_string(byteLimit) + " bytes: ask for a smaller one (max_width)");
            }
            if(!path.empty() && !writeBinaryFile(path, *png))
            {
                return context.FailAt("path", ErrorFile, "the picture could not be written to '" + path.substr(0, 256) + "'");
            }
            Json& result = context.Result();
            result["target"] = target;
            result["path"] = path.empty() ? Json(nullptr) : Json(path);
            result["width"] = picture.Width;
            result["height"] = picture.Height;
            result["source_width"] = sourceWidth;
            result["source_height"] = sourceHeight;
            result["mime"] = "image/png";
            result["bytes"] = png->size();
            if(inlined)
            {
                result["data"] = protocol::encodeBase64(*png);
            }
            return true;
        }

        bool renderScreenshot(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            if(host == nullptr)
            {
                return false;
            }
            Image picture;
            std::string error;
            if(!host->CaptureViewport(picture, error))
            {
                return context.Fail(error.empty() ? "the viewport's picture could not be captured" : error);
            }
            return writePicture(context, picture);
        }

        // --- view.* ---

        // Width over height of the viewport's picture; 1 while no frame has shown it.
        double viewportAspect(const UiState& ui)
        {
            const double width = static_cast<double>(ui.ViewportRect.X1 - ui.ViewportRect.X0);
            const double height = static_cast<double>(ui.ViewportRect.Y1 - ui.ViewportRect.Y0);
            return ui.ViewportVisible && width > 0.0 && height > 0.0 ? width / height : 1.0;
        }

        Json cameraJson(const EditorCamera& camera)
        {
            Json json = Json::object();
            json["target"] = vec3Json(camera.Target);
            json["yaw"] = camera.Yaw;
            json["pitch"] = camera.Pitch;
            json["distance"] = camera.Distance;
            json["projection"] = camera.Orthographic ? "orthographic" : "perspective";
            json["field_of_view"] = camera.FieldOfView;
            json["position"] = vec3Json(getCameraPosition(camera));
            json["view_height"] = getCameraViewHeight(camera);
            return json;
        }

        bool viewGet(CommandContext& context)
        {
            const UiState& ui = context.GetSession().GetUi();
            Json& result = context.Result();
            result["camera"] = cameraJson(ui.Camera);
            const double aspect = viewportAspect(ui);
            const RenderView view = makeEditorView(ui.Camera, aspect);
            result["aspect"] = aspect;
            result["view_matrix"] = matrixJson(view.View);
            result["projection_matrix"] = matrixJson(view.Projection);
            Json gizmo = Json::object();
            gizmo["operation"] = std::string(getGizmoOperationName(ui.Gizmo.Operation));
            gizmo["space"] = std::string(getGizmoSpaceName(ui.Gizmo.Space));
            gizmo["snap"] = ui.Gizmo.Snap;
            gizmo["translate_snap"] = ui.Gizmo.TranslateSnap;
            gizmo["rotate_snap"] = ui.Gizmo.RotateSnap;
            gizmo["scale_snap"] = ui.Gizmo.ScaleSnap;
            result["gizmo"] = std::move(gizmo);
            Json overlays = Json::object();
            overlays["grid"] = ui.Overlays.Grid;
            overlays["axes"] = ui.Overlays.Axes;
            overlays["glyphs"] = ui.Overlays.Glyphs;
            overlays["scene_glyphs"] = ui.Overlays.SceneGlyphs;
            overlays["links"] = ui.Overlays.Links;
            overlays["mechanism"] = std::string(getMechanismModeName(ui.Overlays.Mechanism));
            overlays["mesh_shapes_opacity"] = ui.Overlays.MeshShapesOpacity;
            overlays["outline"] = ui.Overlays.Outline;
            overlays["gizmo"] = ui.Overlays.Gizmo;
            overlays["trails"] = ui.Overlays.Trails;
            overlays["trail_samples"] = ui.Overlays.TrailSamples;
            overlays["colliders"] = ui.Overlays.Colliders;
            overlays["contacts"] = ui.Overlays.Contacts;
            result["overlays"] = std::move(overlays);
            //what the viewport draws of the collision world, as its picture has it
            EditorSession& session = context.GetSession();
            const ColliderOverlayData& collision = session.GetColliderOverlay().Get(session, ui.Overlays.Colliders, ui.Overlays.Contacts);
            Json collisionJson = Json::object();
            collisionJson["source"] = std::string(getColliderOverlaySourceName(collision.Source));
            collisionJson["colliders"] = collision.Colliders;
            collisionJson["skipped"] = collision.Skipped;
            collisionJson["contacts"] = collision.Contacts;
            collisionJson["collider_lines"] = static_cast<uint32_t>(collision.ColliderLines.size());
            collisionJson["contact_lines"] = static_cast<uint32_t>(collision.ContactLines.size());
            collisionJson["truncated"] = collision.Truncated;
            collisionJson["message"] = collision.Message;
            result["collision"] = std::move(collisionJson);
            result["debug_view"] = std::string(getDebugViewName(ui.Debug));
            result["viewport"] = ui.ViewportVisible ? rectJson(ui.ViewportRect) : Json(nullptr);
            return true;
        }

        bool viewSetCamera(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            EditorCamera camera = ui.Camera;
            bool changed = false;
            if(context.Find("target") != nullptr)
            {
                double target[3] = {};
                if(!readNumbers(context, "target", 3, target))
                {
                    return false;
                }
                const Vec3 given(target[0], target[1], target[2]);
                changed = changed || given != camera.Target;
                camera.Target = given;
            }
            if(!readOptionalNumber(context, "yaw", -1e6, 1e6, camera.Yaw, changed) || !readOptionalNumber(context, "pitch", -MaxCameraPitch, MaxCameraPitch, camera.Pitch, changed)
               || !readOptionalNumber(context, "distance", MinCameraDistance, MaxCameraDistance, camera.Distance, changed)
               || !readOptionalNumber(context, "field_of_view", MinCameraFieldOfView, MaxCameraFieldOfView, camera.FieldOfView, changed))
            {
                return false;
            }
            if(const Json* projection = context.Find("projection"))
            {
                std::string name;
                jsonToString(*projection, name);
                const bool orthographic = name == "orthographic";
                changed = changed || orthographic != camera.Orthographic;
                camera.Orthographic = orthographic;
            }
            ui.Camera = camera;
            //the camera was placed on purpose: the next frame does not frame the document over it
            ui.FrameDocument = false;
            context.Result()["changed"] = changed;
            context.Result()["camera"] = cameraJson(ui.Camera);
            return true;
        }

        bool viewOrbit(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            const double yaw = context.GetNumber("yaw", 0.0);
            const double pitch = context.GetNumber("pitch", 0.0);
            if(!std::isfinite(yaw) || !std::isfinite(pitch) || std::fabs(yaw) > 1e6 || std::fabs(pitch) > 1e6)
            {
                return context.FailParam("yaw", "the angles must be finite");
            }
            orbitCamera(ui.Camera, yaw, pitch);
            ui.FrameDocument = false;
            context.Result()["camera"] = cameraJson(ui.Camera);
            return true;
        }

        bool viewPan(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            const double right = context.GetNumber("right", 0.0);
            const double up = context.GetNumber("up", 0.0);
            if(!std::isfinite(right) || !std::isfinite(up) || std::fabs(right) > 1e12 || std::fabs(up) > 1e12)
            {
                return context.FailParam("right", "the distances must be finite and at most 1e12");
            }
            panCamera(ui.Camera, right, up);
            ui.FrameDocument = false;
            context.Result()["camera"] = cameraJson(ui.Camera);
            return true;
        }

        bool viewZoom(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            const double factor = context.GetNumber("factor", 1.0);
            if(!(factor >= 1e-6) || !(factor <= 1e6))
            {
                return context.FailParam("factor", "must be from 1e-6 to 1e6");
            }
            zoomCamera(ui.Camera, factor);
            ui.FrameDocument = false;
            context.Result()["camera"] = cameraJson(ui.Camera);
            return true;
        }

        bool viewSnap(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            SnapView view = SnapView::XY;
            parseSnapView(context.GetString("view"), view);
            snapCamera(ui.Camera, view);
            if(const Json* projection = context.Find("projection"))
            {
                std::string name;
                jsonToString(*projection, name);
                ui.Camera.Orthographic = name == "orthographic";
            }
            ui.FrameDocument = false;
            context.Result()["camera"] = cameraJson(ui.Camera);
            return true;
        }

        bool viewFocus(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            UiState& ui = session.GetUi();
            const Scene& scene = session.GetScene();
            std::vector<Entity> entities;
            if(const Json* list = context.Find("entities"))
            {
                for(uint64_t i = 0; i < list->size(); ++i)
                {
                    Entity entity = NullEntity;
                    if(!context.ResolveEntity((*list)[i], "entities[" + std::to_string(i) + "]", entity))
                    {
                        return false;
                    }
                    entities.push_back(entity);
                }
            }
            else
            {
                for(const Uuid& id : session.GetSelection())
                {
                    if(const Entity entity = scene.FindEntity(id); entity != NullEntity)
                    {
                        entities.push_back(entity);
                    }
                }
            }
            const FocusSphere sphere = computeFocusSphere(scene, session.GetAssets(), entities);
            //"if_needed": only a view that shows the entities small or not at all is changed (viewmath.h has the
            //rule); the picture's size is that of the last frame's viewport, 16:9 where no frame showed one
            FramingNeed need = FramingNeed::OUT_OF_VIEW;
            bool ifNeeded = false;
            if(const Json* given = context.Find("if_needed"); given != nullptr && jsonToBool(*given, ifNeeded) && ifNeeded)
            {
                double width = 1600.0;
                double height = 900.0;
                if(ui.ViewportVisible && ui.ViewportRect.X1 - ui.ViewportRect.X0 >= 1.0f && ui.ViewportRect.Y1 - ui.ViewportRect.Y0 >= 1.0f)
                {
                    width = static_cast<double>(ui.ViewportRect.X1 - ui.ViewportRect.X0);
                    height = static_cast<double>(ui.ViewportRect.Y1 - ui.ViewportRect.Y0);
                }
                need = getFramingNeed(ui.Camera, sphere, width, height);
            }
            const bool framed = sphere.Valid && need != FramingNeed::FINE;
            if(framed)
            {
                focusCamera(ui.Camera, sphere.Center, sphere.Radius);
            }
            ui.FrameDocument = false;
            context.Result()["found"] = sphere.Valid;
            context.Result()["framed"] = framed;
            context.Result()["need"] = !ifNeeded ? "asked" : need == FramingNeed::FINE ? "fine"
                                                         : need == FramingNeed::SMALL  ? "small"
                                                                                       : "out_of_view";
            context.Result()["camera"] = cameraJson(ui.Camera);
            return true;
        }

        bool viewSetGizmo(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            GizmoSettings gizmo = ui.Gizmo;
            bool changed = false;
            std::string name;
            if(const Json* operation = context.Find("operation"))
            {
                jsonToString(*operation, name);
                GizmoOperation given = gizmo.Operation;
                parseGizmoOperation(name, given);
                changed = changed || given != gizmo.Operation;
                gizmo.Operation = given;
            }
            if(const Json* space = context.Find("space"))
            {
                jsonToString(*space, name);
                GizmoSpace given = gizmo.Space;
                parseGizmoSpace(name, given);
                changed = changed || given != gizmo.Space;
                gizmo.Space = given;
            }
            readOptionalBool(context, "snap", gizmo.Snap, changed);
            if(!readOptionalNumber(context, "translate_snap", 1e-9, 1e9, gizmo.TranslateSnap, changed) || !readOptionalNumber(context, "rotate_snap", 1e-9, 3.141592653589793, gizmo.RotateSnap, changed)
               || !readOptionalNumber(context, "scale_snap", 1e-9, 1e9, gizmo.ScaleSnap, changed))
            {
                return false;
            }
            ui.Gizmo = gizmo;
            context.Result()["changed"] = changed;
            return true;
        }

        bool viewSetOverlays(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            bool changed = false;
            readOptionalBool(context, "grid", ui.Overlays.Grid, changed);
            readOptionalBool(context, "axes", ui.Overlays.Axes, changed);
            readOptionalBool(context, "glyphs", ui.Overlays.Glyphs, changed);
            readOptionalBool(context, "scene_glyphs", ui.Overlays.SceneGlyphs, changed);
            readOptionalBool(context, "links", ui.Overlays.Links, changed);
            if(const Json* mechanism = context.Find("mechanism"))
            {
                std::string name;
                jsonToString(*mechanism, name);
                MechanismMode mode = ui.Overlays.Mechanism;
                parseViewportMechanism(name, mode);
                changed = changed || mode != ui.Overlays.Mechanism;
                ui.Overlays.Mechanism = mode;
            }
            if(const Json* meshOpacity = context.Find("mesh_shapes_opacity"))
            {
                double opacity = 0.0;
                if(!jsonToDouble(*meshOpacity, opacity) || !std::isfinite(opacity) || opacity < 0.0 || opacity > 1.0)
                {
                    return context.FailParam("mesh_shapes_opacity", "expected a number from 0 to 1");
                }
                changed = changed || ui.Overlays.MeshShapesOpacity != opacity;
                ui.Overlays.MeshShapesOpacity = opacity;
            }
            readOptionalBool(context, "outline", ui.Overlays.Outline, changed);
            readOptionalBool(context, "gizmo", ui.Overlays.Gizmo, changed);
            if(context.Find("trail_samples") != nullptr)
            {
                const int64_t samples = context.GetInteger("trail_samples");
                if(samples < 2 || samples > static_cast<int64_t>(MaxTrailSamples))
                {
                    return context.FailParam("trail_samples", "expected an integer from 2 to " + std::to_string(MaxTrailSamples));
                }
                changed = changed || ui.Overlays.TrailSamples != static_cast<uint32_t>(samples);
                ui.Overlays.TrailSamples = static_cast<uint32_t>(samples);
            }
            readOptionalBool(context, "trails", ui.Overlays.Trails, changed);
            readOptionalBool(context, "colliders", ui.Overlays.Colliders, changed);
            readOptionalBool(context, "contacts", ui.Overlays.Contacts, changed);
            if(const Json* debug = context.Find("debug_view"))
            {
                std::string name;
                jsonToString(*debug, name);
                DebugView view = ui.Debug;
                parseDebugView(name, view);
                changed = changed || view != ui.Debug;
                ui.Debug = view;
            }
            context.Result()["changed"] = changed;
            return true;
        }

        bool viewGetQuality(CommandContext& context)
        {
            const UiState& ui = context.GetSession().GetUi();
            Json& result = context.Result();
            result["quality"] = qualityToJson(ui.Quality);
            result["preset"] = std::string(getQualityPresetName(findQualityPreset(ui.Quality)));
            //the device's counts once there is a device: the request raised to the next count it offers
            const FrameHost* host = context.GetSession().GetFrameHost();
            const uint32_t supported = host != nullptr ? host->GetSampleCounts() : 0u;
            result["samples"] = supported != 0 ? Json(raiseSampleCount(getRequestedSamples(ui.Quality.Aa), supported)) : Json(nullptr);
            Json counts = Json::array();
            for(uint32_t count = 1; count <= 8; count <<= 1)
            {
                if((supported & count) != 0)
                {
                    counts.push_back(count);
                }
            }
            result["supported_samples"] = supported != 0 ? std::move(counts) : Json(nullptr);
            if(ui.ViewportVisible && ui.ViewportPictureWidth != 0)
            {
                Json picture = Json::object();
                picture["width"] = ui.ViewportPictureWidth;
                picture["height"] = ui.ViewportPictureHeight;
                picture["samples"] = ui.ViewportSamples;
                result["picture"] = std::move(picture);
            }
            else
            {
                result["picture"] = nullptr;
            }
            return true;
        }

        bool viewSetQuality(CommandContext& context)
        {
            UiState& ui = context.GetSession().GetUi();
            // the preset first, then the settings given; a value that cannot be taken changes nothing
            RenderQuality quality = ui.Quality;
            std::vector<QualityIssue> issues;
            qualityFromJson(context.GetParams(), quality, issues);
            if(!issues.empty())
            {
                return context.FailParam(issues.front().Member, issues.front().Message);
            }
            context.Result()["changed"] = !(quality == ui.Quality);
            ui.Quality = quality;
            context.Result()["quality"] = qualityToJson(quality);
            return true;
        }

        // The viewport's picture as the last frame showed it, or Fail.
        bool needViewport(CommandContext& context, UiRect& rect)
        {
            const UiState& ui = context.GetSession().GetUi();
            if(ui.Frame == 0 || !ui.ViewportVisible || !(ui.ViewportRect.X1 > ui.ViewportRect.X0) || !(ui.ViewportRect.Y1 > ui.ViewportRect.Y0))
            {
                return context.FailCode(ErrorNeedsFrames, context.GetSession().GetFrameHost() == nullptr ? "this command needs frames, and this program draws none (no graphics device)" : "the last frame did not show the viewport: open the panel 'viewport' and execute ui.frames");
            }
            rect = ui.ViewportRect;
            return true;
        }

        bool viewProject(CommandContext& context)
        {
            UiRect rect;
            double point[3] = {};
            if(!needViewport(context, rect) || !readNumbers(context, "point", 3, point))
            {
                return false;
            }
            const UiState& ui = context.GetSession().GetUi();
            const double width = static_cast<double>(rect.X1 - rect.X0);
            const double height = static_cast<double>(rect.Y1 - rect.Y0);
            const ViewportTransform transform = makeViewportTransform(makeEditorView(ui.Camera, width / height), width, height);
            double x = 0.0;
            double y = 0.0;
            double depth = 0.0;
            const bool inFront = projectToViewport(transform, Vec3(point[0], point[1], point[2]), x, y, depth);
            Json& result = context.Result();
            result["in_front"] = inFront;
            result["inside"] = inFront && x >= 0.0 && x <= width && y >= 0.0 && y <= height && depth >= 0.0 && depth <= 1.0;
            result["x"] = inFront ? Json(static_cast<double>(rect.X0) + x) : Json(nullptr);
            result["y"] = inFront ? Json(static_cast<double>(rect.Y0) + y) : Json(nullptr);
            result["depth"] = inFront ? Json(depth) : Json(nullptr);
            return true;
        }

        bool viewPick(CommandContext& context)
        {
            FrameHost* host = needFrames(context);
            UiRect rect;
            double at[2] = {};
            if(host == nullptr || !needViewport(context, rect) || !readNumbers(context, "at", 2, at))
            {
                return false;
            }
            const double x = at[0] - static_cast<double>(rect.X0);
            const double y = at[1] - static_cast<double>(rect.Y0);
            if(x < 0.0 || y < 0.0 || x >= static_cast<double>(rect.X1 - rect.X0) || y >= static_cast<double>(rect.Y1 - rect.Y0))
            {
                return context.FailParam("at", "the point is outside the viewport's picture (view.get gives its rectangle)");
            }
            PickResult pick;
            std::string error;
            if(!host->Pick(static_cast<uint32_t>(x), static_cast<uint32_t>(y), pick, error))
            {
                return context.Fail(error.empty() ? "the viewport could not be read" : error);
            }
            const Scene& scene = context.GetSession().GetScene();
            const Entity entity = pick.Hit ? scene.FindEntity(pick.Entity) : NullEntity;
            context.Result()["entity"] = pick.Hit ? Json(pick.Entity.ToString()) : Json(nullptr);
            context.Result()["name"] = entity != NullEntity ? Json(scene.GetName(entity)) : Json(nullptr);
            return true;
        }

        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }
    }

    void registerUiCommands(CommandRegistry& registry)
    {
        const Json panelNames = enumSchema({"hierarchy", "inspector", "viewport", "run", "system", "solver", "assets", "console", "history", "nodes", "timeline", "plot1", "plot2", "plot3", "plot4", "spectrum", "points", "graphics", "jacobian", "states", "library", "export"},
                                           "The panel ('jacobian' is the Matrices inspector). run, system and solver are refused with the error panel_removed: the run controls are in the main toolbar and the status bar, the settings and the solver are pages of Properties (ui.inspect).");
        const Json frameNumber = integerSchema("Number of the last frame drawn.");
        const Json frameOnly = objectSchema({{"frame", frameNumber}});
        const Json changedOnly = objectSchema({{"changed", booleanSchema("False if everything was as asked already.")}});
        const Json modifiers = arraySchema(enumSchema({"ctrl", "shift", "alt", "super"}, "A modifier key."), "Modifier keys held meanwhile.");
        const Json button = enumSchema({"left", "right", "middle"}, "The mouse button; left if not given.");
        const Json point = anySchema("The name of an item of the last frame (its center), or [x, y] in pixels of the frame (origin top left).");
        const Json offset = arraySchema(numberSchema("Pixels."), "[dx, dy] added to the point.");
        const Json vec3 = arraySchema(numberSchema("A coordinate."), "[x, y, z].");
        const Json matrix = arraySchema(numberSchema("An element."), "The 16 elements of a 4x4 matrix, column by column.");
        const Json rect = objectSchema({{"x", numberSchema("Left edge in pixels of the frame.")}, {"y", numberSchema("Top edge.")}, {"width", numberSchema("Width in pixels.")}, {"height", numberSchema("Height in pixels.")}});
        const Json camera = objectSchema({{"target", vec3},
                                          {"yaw", numberSchema("Angle about +Y in radians; 0 looks along -Z.")},
                                          {"pitch", numberSchema("Elevation in radians; positive looks down from above.")},
                                          {"distance", numberSchema("Distance of the eye from the target.")},
                                          {"projection", enumSchema({"perspective", "orthographic"}, "Kind of projection.")},
                                          {"field_of_view", numberSchema("Vertical field of view in radians (perspective; it also sets the height an orthographic view shows).")},
                                          {"position", vec3},
                                          {"view_height", numberSchema("Height of the picture at the target, in world units.")}},
                                         "The viewport's camera.");
        const Json cameraResult = objectSchema({{"camera", camera}});
        std::vector<std::string_view> debugViewNames;
        for(const DebugView view : getDebugViews())
        {
            debugViewNames.push_back(getDebugViewName(view));
        }
        const Json debugView = enumSchema(debugViewNames, "What the viewport shows.");
        const Json picture = objectSchema({{"path", stringSchema("The file that was written.")}, {"width", integerSchema("Width in pixels.")}, {"height", integerSchema("Height in pixels.")}});

        registry.Register({"ui.get",
                           "Returns the state of the user interface: whether this program draws frames, the last frame's number and size, the panels and whether each is open, the display options, the recent files, the preferences directory and what Properties shows.",
                           objectSchema({}),
                           objectSchema({{"frames_available", booleanSchema("False in a program without a graphics device: the commands that need frames fail there.")},
                                         {"frame", frameNumber},
                                         {"width", integerSchema("Width of the frame in pixels; 0 before the first frame.")},
                                         {"height", integerSchema("Height of the frame in pixels.")},
                                         {"panels", arraySchema(objectSchema({{"name", stringSchema("Name in commands and item names.")}, {"title", stringSchema("Title of the window.")}, {"open", booleanSchema("Whether the panel is shown.")}}), "The panels.")},
                                         {"palette_open", booleanSchema("Whether the command palette is open.")},
                                         {"rotation_display", enumSchema({"euler", "quaternion"}, "How the inspector shows rotations.")},
                                         {"font_size", numberSchema("Size of the user interface's text in pixels.")},
                                         {"ui_scale", numberSchema("The UI scale: every size of the user interface and its text is multiplied by it.")},
                                         {"recent_files", arraySchema(stringSchema("A path."), "The files opened or saved last, newest first; at most 10.")},
                                         {"config_directory", anySchema("The directory of the preferences, or null if this run keeps none.")},
                                         {"inspected", objectSchema({{"item", enumSchema({"entity", "settings", "solver", "parameters", "parameter"}, "What Properties shows: the selected entities (entity), or the page ui.inspect chose.")}, {"parameter", anySchema("The parameter of the page parameter, else null.")}})}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           uiGet});
        registry.Register({"ui.set_panel", "Shows or hides a panel.", objectSchema({{"panel", panelNames}, {"open", booleanSchema("True to show the panel.")}}), changedOnly, CommandEffect::SESSION, example(R"({"panel": "history", "open": false})"), uiSetPanel});
        registry.Register({"ui.focus", "Shows a panel and brings it to the front of its dock in the next frame.", objectSchema({{"panel", panelNames}}), objectSchema({}), CommandEffect::SESSION, example(R"({"panel": "inspector"})"), uiFocus});
        registry.Register({"ui.inspect",
                           "Shows a page of Properties that is not an entity's: the settings, the solver, the parameters or one parameter (what the model tree's rows Settings, Solver, Parameters and a parameter's row show). The entity selection stays as it is; the next selecting command - selection.*, an undo or redo of a selection step, a command that creates and selects, a new or opened document - returns Properties to the selected entities. Also without frames; not part of the history or the document.",
                           objectSchema({{"item", enumSchema({"entity", "settings", "solver", "parameters", "parameter"}, "The page: entity (the selected entities, or the empty page without a selection), settings, solver, parameters, or parameter (one parameter: give it).")},
                                         {"parameter", stringSchema("The parameter's name, with the item parameter: one the settings have."), false}}),
                           objectSchema({{"item", stringSchema("The page shown now.")}, {"parameter", anySchema("The parameter of the page parameter, else null.")}, {"changed", booleanSchema("False if Properties showed that page already.")}}),
                           CommandEffect::SESSION,
                           example(R"({"item": "settings"})"),
                           uiInspect});
        registry.Register({"ui.reset_layout", "Opens the default panels and docks all panels where the default layout has them, in the next frame.", objectSchema({}), objectSchema({}), CommandEffect::SESSION, example("{}"), uiResetLayout});
        registry.Register({"ui.set_options",
                           "Sets display options of the user interface: whether the inspector shows a rotation as Euler angles or as a quaternion, whether the command palette is open, the size of the text and the UI scale. The rotation display, the text size and the UI scale are kept in the preferences.",
                           objectSchema({{"rotation_display", enumSchema({"euler", "quaternion"}, "How the inspector shows rotations."), false},
                                         {"palette_open", booleanSchema("Opens or closes the command palette."), false},
                                         {"font_size", numberSchema("Size of the user interface's text in pixels, 10 to 32 (14 by default); it takes effect with the next frame."), false},
                                         {"ui_scale", numberSchema("The UI scale, 0.75 to 2 (1 by default): every size of the user interface and its text is multiplied by it (and by the display's own scale); it takes effect with the next frame."), false}}),
                           changedOnly,
                           CommandEffect::SESSION,
                           example(R"({"rotation_display": "quaternion"})"),
                           uiSetOptions});
        registry.Register({"ui.save_preferences",
                           "Writes the preferences (open panels, gizmo and overlay settings, display options, recent files, the window layout) into the preferences directory now; the windowed editor also does so when it ends. Fails in a run that keeps none.",
                           objectSchema({}),
                           objectSchema({{"directory", stringSchema("The directory that was written.")}}),
                           CommandEffect::SESSION,
                           example("{}"),
                           uiSavePreferences});
        registry.Register({"ui.frames",
                           "Draws frames now and answers after them: what earlier commands changed is laid out and drawn, and a playing simulation advances by 1/60 s of model time per frame in a headless run (times its speed). At most 600 frames and 60 s per request.",
                           objectSchema({{"count", integerSchema("Number of frames, 1 to 600; 1 if not given."), false}}),
                           frameOnly,
                           CommandEffect::SESSION,
                           example(R"({"count": 2})"),
                           uiFrames});
        registry.Register({"ui.items",
                           "Lists what the last frame showed, by stable names with rectangles in pixels of the frame: panels (\"hierarchy\"), rows (\"hierarchy/crank\"), fields (\"inspector/Body/mass\"), menu entries (\"menu/File/Save\"), buttons. Injected input aims at these names. At most 4096 items per frame are recorded.",
                           objectSchema({{"prefix", stringSchema("Only items whose name starts with this."), false}, {"visible_only", booleanSchema("Leave out items that are scrolled away or clipped."), false}}),
                           objectSchema({{"items", arraySchema(objectSchema({{"name", stringSchema("The item's name.")},
                                                                             {"x", numberSchema("Left edge in pixels of the frame.")},
                                                                             {"y", numberSchema("Top edge.")},
                                                                             {"width", numberSchema("Width in pixels.")},
                                                                             {"height", numberSchema("Height in pixels.")},
                                                                             {"visible", booleanSchema("False if the item is scrolled away or clipped.")},
                                                                             {"enabled", booleanSchema("False if the item is greyed out.")},
                                                                             {"text", stringSchema("What the item shows, where that is a text or a value.")}}),
                                                               "The items in the order they were drawn.")},
                                         {"dropped", integerSchema("Items beyond the limit that were not recorded.")},
                                         {"frame", frameNumber}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"prefix": "hierarchy/"})"),
                           uiItems});
        registry.Register({"ui.mouse_move", "Moves the mouse pointer and draws two frames.", objectSchema({{"to", point}, {"offset", offset, false}}), frameOnly, CommandEffect::SESSION, example(R"({"to": [200, 150]})"), uiMouseMove});
        registry.Register({"ui.mouse_button",
                           "Presses or releases a mouse button where the pointer is, and draws two frames. For a whole click or drag use ui.click and ui.drag.",
                           objectSchema({{"pressed", booleanSchema("True to press, false to release.")}, {"button", button, false}}),
                           frameOnly,
                           CommandEffect::SESSION,
                           example(R"({"pressed": false})"),
                           uiMouseButton});
        registry.Register({"ui.click",
                           "Clicks: moves the pointer to an item of the last frame or to a pixel, presses and releases the button (twice for a double click), one event per frame, and answers after the frames that show the effect.",
                           objectSchema({{"at", point}, {"offset", offset, false}, {"button", button, false}, {"count", integerSchema("1, or 2 for a double click."), false}, {"modifiers", modifiers, false}}),
                           objectSchema({{"at", arraySchema(numberSchema("A pixel coordinate."), "Where the click went: [x, y].")}, {"frame", frameNumber}}),
                           CommandEffect::SESSION,
                           example(R"({"at": "hierarchy/crank"})"),
                           uiClick});
        registry.Register({"ui.drag",
                           "Drags: moves the pointer to the start, presses the button, moves to the end in steps of one frame each, releases, and answers after the frames that show the effect.",
                           objectSchema({{"from", point},
                                         {"to", point, false},
                                         {"by", arraySchema(numberSchema("Pixels."), "[dx, dy] from the start, instead of 'to'."), false},
                                         {"steps", integerSchema("Number of moves between start and end, 1 to 120; 8 if not given."), false},
                                         {"button", button, false},
                                         {"modifiers", modifiers, false},
                                         {"release", booleanSchema("False keeps the button down at the end (ui.mouse_button releases it)."), false}}),
                           objectSchema({{"from", arraySchema(numberSchema("A pixel coordinate."), "The start: [x, y].")}, {"to", arraySchema(numberSchema("A pixel coordinate."), "The end: [x, y].")}, {"frame", frameNumber}}),
                           CommandEffect::SESSION,
                           example(R"({"from": "hierarchy/rod", "to": "hierarchy/crank"})"),
                           uiDrag});
        registry.Register({"ui.scroll",
                           "Turns the mouse wheel, after moving the pointer if a place is given.",
                           objectSchema({{"at", point, false}, {"dx", numberSchema("Horizontal offset."), false}, {"dy", numberSchema("Vertical offset; positive scrolls up (in the viewport: zooms in)."), false}}),
                           frameOnly,
                           CommandEffect::SESSION,
                           example(R"({"at": "viewport", "dy": 1})"),
                           uiScroll});
        registry.Register({"ui.key",
                           "Presses and releases a key (or only one of the two), with modifier keys if given.",
                           objectSchema({{"key", stringSchema("A letter a-z, a digit 0-9, or: enter, escape, tab, backspace, delete, insert, space, left, right, up, down, home, end, page_up, page_down, minus, equal, comma, period, slash, f1 ... f12.")},
                                         {"modifiers", modifiers, false},
                                         {"action", enumSchema({"tap", "press", "release"}, "tap (press and release) if not given."), false}}),
                           frameOnly,
                           CommandEffect::SESSION,
                           example(R"({"key": "z", "modifiers": ["ctrl"]})"),
                           uiKey});
        registry.Register({"ui.type",
                           "Types text into the field that has the keyboard (click it first), optionally followed by the enter key.",
                           objectSchema({{"text", stringSchema("The text, at most 4096 bytes.")}, {"enter", booleanSchema("Press enter after the text."), false}}),
                           objectSchema({{"characters", integerSchema("Number of characters typed.")}, {"frame", frameNumber}}),
                           CommandEffect::SESSION,
                           example(R"({"text": "0.25", "enter": true})"),
                           uiType});
        registry.Register({"ui.screenshot",
                           "Draws a frame and writes it as a PNG file: the whole frame, or the rectangle of one item of it (a panel such as \"inspector\", or \"viewport\").",
                           objectSchema({{"path", pathSchema("The file to write.")}, {"item", stringSchema("Name of an item; the whole frame if not given."), false}}),
                           picture,
                           CommandEffect::SESSION,
                           example(R"({"path": "frame.png"})"),
                           uiScreenshot});
        registry.Register({"render.screenshot",
                           "Writes the viewport's picture of the scene as the last frame drew it - without the user interface, in the size it was drawn at (the viewport panel's, times the resolution scale of view.set_quality) - as a PNG file.",
                           objectSchema({{"path", pathSchema("The file to write.")}}),
                           picture,
                           CommandEffect::SESSION,
                           example(R"({"path": "viewport.png"})"),
                           renderScreenshot});

        registry.Register({"agent.screenshot",
                           "Takes a picture for an agent: of the whole frame (target frame), of the viewport's picture of the scene without the user interface (viewport), of a plot as its panel draws it (plot1 ... plot4; the panel is brought forward), or of any item the "
                           "frame shows by name (a panel such as inspector or nodes; ui.items lists the names). Three frames are drawn first. The picture is written as a PNG file (path), returned in the answer as base64 (inline), or both. max_width and "
                           "max_height make it smaller, keeping its shape (pixels are averaged). A picture in the answer is bounded: its PNG is at most 4 MiB (max_bytes lowers that); a larger one is halved in size until it fits, at most 6 times. Look at pictures for what they show; read numbers "
                           "with the commands that return numbers.",
                           objectSchema({{"target", stringSchema("frame (the default), viewport, plot1 ... plot4, or the name of an item."), false},
                                         {"path", pathSchema("The PNG file to write."), false},
                                         {"inline", booleanSchema("Return the picture as base64 in \"data\"."), false},
                                         {"max_width", integerSchema("Largest width in pixels (0 or absent: as drawn)."), false},
                                         {"max_height", integerSchema("Largest height in pixels (0 or absent: as drawn)."), false},
                                         {"max_bytes", integerSchema("With inline: largest PNG in bytes (default and at most 4194304, at least 1024); a larger picture is halved in size, at most 6 times."), false}}),
                           objectSchema({{"target", stringSchema("What was taken.")},
                                         {"path", anySchema("The file that was written, or null.")},
                                         {"width", integerSchema("Width of the picture in pixels.")},
                                         {"height", integerSchema("Height of the picture in pixels.")},
                                         {"source_width", integerSchema("Width as it was drawn.")},
                                         {"source_height", integerSchema("Height as it was drawn.")},
                                         {"mime", stringSchema("image/png.")},
                                         {"bytes", integerSchema("Size of the PNG data.")},
                                         {"data", stringSchema("With inline: the PNG file as base64."), false}}),
                           CommandEffect::SESSION,
                           example(R"({"target": "viewport", "path": "viewport_small.png", "max_width": 320})"),
                           agentScreenshot});

        registry.Register({"view.get",
                           "Returns the viewport's state: the camera with its matrices for the viewport's shape, the gizmo, the overlays, the debug view and where the last frame showed the viewport's picture.",
                           objectSchema({}),
                           objectSchema({{"camera", camera},
                                         {"aspect", numberSchema("Width over height of the viewport's picture; 1 before a frame showed it.")},
                                         {"view_matrix", matrix},
                                         {"projection_matrix", matrix},
                                         {"gizmo", objectSchema({{"operation", enumSchema({"none", "translate", "rotate", "scale"}, "What the gizmo does.")},
                                                                 {"space", enumSchema({"world", "local"}, "The axes it uses.")},
                                                                 {"snap", booleanSchema("Whether drags go in steps.")},
                                                                 {"translate_snap", numberSchema("Step of a translation.")},
                                                                 {"rotate_snap", numberSchema("Step of a rotation in radians.")},
                                                                 {"scale_snap", numberSchema("Step of a scale factor.")}})},
                                         {"overlays", objectSchema({{"grid", booleanSchema("The grid.")},
                                                                    {"axes", booleanSchema("The axes of the bodies.")},
                                                                    {"glyphs", booleanSchema("Joints, drivers, spring-dampers, points of interest, lights and cameras (with the shapes: their shapes; a driver keeps its glyph).")},
                                                                    {"scene_glyphs", booleanSchema("With glyphs: lights and cameras too.")},
                                                                    {"links", booleanSchema("Lines from each body's origin to the points its joints, spring-dampers and points of interest use; with the shapes, the bodies' bars, plates and blocks.")},
                                                                    {"mechanism", enumSchema({"meshes", "shapes", "wires", "both"}, "How the mechanism is drawn: body meshes with fallback shapes ('meshes'), simplified shapes ('shapes'), wireframe links and glyphs ('wires'), or both ('both').")},
                                                                    {"mesh_shapes_opacity", numberSchema("Opacity of simplified element shapes (joints, points of interest, attachment points) attached to meshed bodies in Meshes view, 0 (hidden) to 1 (opaque).")},
                                                                    {"trails", booleanSchema("The paths of the points of interest during a run and a playback.")},
                                                                    {"trail_samples", integerSchema("Length of a trail in samples.")},
                                                                    {"colliders", booleanSchema("The wireframes of the colliders.")},
                                                                    {"contacts", booleanSchema("The points and normals of the contacts during a run and a playback.")},
                                                                    {"outline", booleanSchema("The outline of the selection.")},
                                                                    {"gizmo", booleanSchema("The gizmo.")}})},
                                         {"collision", objectSchema({{"source", enumSchema({"none", "document", "run", "playback"}, "The collision world the wireframes and contact markers come from: the run's while a simulation run exists, one built from the playback's copy during a playback, else one built from the document; none if what is shown has no collider that can be built.")},
                                                                     {"colliders", integerSchema("Colliders of that world.")},
                                                                     {"skipped", integerSchema("Colliders that are not drawn because they cannot be built (physics.validate says why).")},
                                                                     {"contacts", integerSchema("Pairs that touch: at the run's current step, or at the sample a playback shows. 0 for the document, and while the contacts are switched off.")},
                                                                     {"collider_lines", integerSchema("Line segments of the wireframes (0 while the overlay is off).")},
                                                                     {"contact_lines", integerSchema("Line segments of the contact markers: four per contact point (0 while the overlay is off).")},
                                                                     {"truncated", booleanSchema("True if the wireframes were cut at the viewport's limit of lines.")},
                                                                     {"message", stringSchema("Why colliders are missing from the picture; empty if none is.")}})},
                                         {"debug_view", debugView},
                                         {"viewport", anySchema("Rectangle of the viewport's picture in the last frame {x, y, width, height}, or null if it was not shown.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           viewGet});
        registry.Register({"view.set_camera",
                           "Places the viewport's camera. The camera is not part of the document: no view command marks it modified or adds to the history.",
                           objectSchema({{"target", vec3, false},
                                         {"yaw", numberSchema("Angle about +Y in radians."), false},
                                         {"pitch", numberSchema("Elevation in radians, -pi/2 to pi/2."), false},
                                         {"distance", numberSchema("Distance from the target, 1e-6 to 1e12."), false},
                                         {"projection", enumSchema({"perspective", "orthographic"}, "Kind of projection."), false},
                                         {"field_of_view", numberSchema("Vertical field of view in radians, 0.05 to 2.8."), false}}),
                           objectSchema({{"changed", booleanSchema("False if the camera was there already.")}, {"camera", camera}}),
                           CommandEffect::SESSION,
                           example(R"({"target": [0.2, 0.0, 0.0], "yaw": 0.0, "pitch": 0.0, "distance": 1.5, "projection": "orthographic"})"),
                           viewSetCamera});
        registry.Register({"view.orbit", "Turns the camera about its target: yaw about the world's +Y axis, pitch upwards (it stops straight above and below).", objectSchema({{"yaw", numberSchema("Radians."), false}, {"pitch", numberSchema("Radians."), false}}), cameraResult, CommandEffect::SESSION, example(R"({"yaw": 0.3, "pitch": -0.1})"), viewOrbit});
        registry.Register({"view.pan", "Moves the camera and its target in the plane of the picture.", objectSchema({{"right", numberSchema("World units to the right."), false}, {"up", numberSchema("World units upwards."), false}}), cameraResult, CommandEffect::SESSION, example(R"({"right": 0.1, "up": 0.05})"), viewPan});
        registry.Register({"view.zoom", "Multiplies the camera's distance from its target.", objectSchema({{"factor", numberSchema("Below 1 comes closer, above 1 moves away.")}}), cameraResult, CommandEffect::SESSION, example(R"({"factor": 0.5})"), viewZoom});
        registry.Register({"view.snap",
                           "Turns the camera to a view along an axis, keeping target and distance: xy (from +Z: X right, Y up; a planar model's plane), yz (from +X), xz (from above), and their opposites.",
                           objectSchema({{"view", enumSchema({"xy", "xy_back", "yz", "yz_back", "xz", "xz_back"}, "The view.")}, {"projection", enumSchema({"perspective", "orthographic"}, "Also sets the projection."), false}}),
                           cameraResult,
                           CommandEffect::SESSION,
                           example(R"({"view": "xy", "projection": "orthographic"})"),
                           viewSnap});
        registry.Register({"view.focus",
                           "Looks at entities from far enough to show them with their descendants; without a list at the selection, and with nothing selected at the whole scene. The direction of view stays. It never changes the document.",
                           objectSchema({{"entities", arraySchema(entitySchema("An entity."), "The entities to look at; an empty list: the whole scene."), false},
                                         {"if_needed", booleanSchema("Change the view only if it shows the entities small (their sphere's diameter below a quarter of the picture's smaller side) or not at all (its center outside the picture). The user interface asks this way when a simulation run or a playback starts."), false}}),
                           objectSchema({{"found", booleanSchema("False if there was nothing to look at (an empty scene): the camera stays.")},
                                         {"framed", booleanSchema("Whether the camera was moved.")},
                                         {"need", enumSchema({"asked", "fine", "small", "out_of_view"}, "With if_needed: what the view showed before; else \"asked\".")},
                                         {"camera", camera}}),
                           CommandEffect::SESSION,
                           example(R"({"entities": ["rod"]})"),
                           viewFocus});
        registry.Register({"view.set_gizmo",
                           "Sets what the viewport's gizmo does to the selection, in which axes, and whether drags go in steps.",
                           objectSchema({{"operation", enumSchema({"none", "translate", "rotate", "scale"}, "What the gizmo does."), false},
                                         {"space", enumSchema({"world", "local"}, "World axes, or the axes of the entity."), false},
                                         {"snap", booleanSchema("Whether drags go in steps."), false},
                                         {"translate_snap", numberSchema("Step of a translation, above 0."), false},
                                         {"rotate_snap", numberSchema("Step of a rotation in radians, above 0."), false},
                                         {"scale_snap", numberSchema("Step of a scale factor, above 0."), false}}),
                           changedOnly,
                           CommandEffect::SESSION,
                           example(R"({"operation": "rotate", "space": "local", "snap": true})"),
                           viewSetGizmo});
        registry.Register({"view.set_overlays",
                           "Switches what the viewport draws over the scene, and the debug view (the final picture, or one of the renderer's intermediate results).",
                           objectSchema({{"grid", booleanSchema("The grid."), false},
                                         {"axes", booleanSchema("The axes of the bodies."), false},
                                         {"glyphs", booleanSchema("Joints, drivers, spring-dampers, points of interest, lights and cameras (with the shapes: their shapes; a driver keeps its glyph)."), false},
                                         {"scene_glyphs", booleanSchema("With glyphs: lights and cameras too (default true). False: the mechanism as the exported program draws it, which never draws lights and cameras."), false},
                                         {"links", booleanSchema("Lines from each body's origin to the points of its joints, spring-dampers and points of interest; with the shapes, the bodies' bars, plates and blocks."), false},
                                         {"mechanism", enumSchema({"meshes", "shapes", "wires", "both"}, "How the mechanism is drawn: 'meshes' (default) - full CAD/primitive body meshes with lit simplified shapes for bodies without a mesh and for joints, spring-dampers, points of interest and attachment points; 'shapes' (Simplified) - lit simplified blocky shapes for all bodies (hiding body meshes); 'wires' (Wireframe) - stick-and-glyph mechanism overlay (hiding body meshes); 'both' - simplified shapes and wireframe overlay together (hiding body meshes). Drivers keep their glyph in every mode; glyphs and links switch the shapes of the elements and of the bodies off as they switch their wires."), false},
                                         {"mesh_shapes_opacity", numberSchema("Opacity of simplified element shapes (joints, points of interest, attachment points) attached to meshed bodies in Meshes view, 0 (hidden) to 1 (opaque)."), false},
                                         {"trails", booleanSchema("The paths of the points of interest during a run and a playback: the last trail_samples samples up to the one shown."), false},
                                         {"trail_samples", integerSchema("Length of a trail in samples, 2 to 5000."), false},
                                         {"colliders", booleanSchema("The wireframes of the colliders: the document's, a run's where the simulation has them, a playback's at the sample shown."), false},
                                         {"contacts", booleanSchema("The points and normals of the contacts during a run and a playback."), false},
                                         {"outline", booleanSchema("The outline of the selection."), false},
                                         {"gizmo", booleanSchema("The gizmo."), false},
                                         {"debug_view", debugView, false}}),
                           changedOnly,
                           CommandEffect::SESSION,
                           example(R"({"grid": false})"),
                           viewSetOverlays});
        const Json qualitySettings = objectSchema({{"preset", enumSchema({"low", "medium", "high", "ultra", "custom"}, "The preset whose settings these are, or custom.")},
                                                   {"shadows", booleanSchema("Shadows of the lights that cast them.")},
                                                   {"shadow_map_size", integerSchema("Width and height of a shadow map in texels.")},
                                                   {"shadow_cascades", integerSchema("Cascades of the directional light's shadow, 1 to 4.")},
                                                   {"shadow_filter", enumSchema({"hard", "soft", "soft_wide"}, "A shadow's edge: sharp, the penumbra of the light's size up to 24 texels, or up to 48.")},
                                                   {"shadow_blocker_taps", integerSchema("Taps of the blocker search, 1 to 32.")},
                                                   {"shadow_filter_taps", integerSchema("Taps of the shadow filter, 1 to 32.")},
                                                   {"ambient_occlusion", booleanSchema("Ambient occlusion where the scene's Environment asks for it.")},
                                                   {"ao_quality", enumSchema({"low", "medium", "high"}, "Slices and steps of the ambient occlusion: 1 x 4, 2 x 4, 3 x 6.")},
                                                   {"anti_aliasing", enumSchema({"off", "fxaa", "msaa2", "msaa4", "msaa8"}, "None, FXAA, or multisampling with 2, 4 or 8 samples (raised to the next count the device offers).")},
                                                   {"resolution_scale", numberSchema("The viewport's picture is drawn at this times the panel's size, 0.25 to 2, and shown at the panel's size.")},
                                                   {"frame_cap", integerSchema("Frames per second at most with a window, 0 (none) to 1000; headless frames are never capped.")},
                                                   {"vsync", booleanSchema("The window waits for the display's refresh.")}});
        registry.Register({"view.get_quality",
                           "Returns the graphics quality (a preference, not part of the document): the preset or custom, every setting, the samples per pixel MSAA gets on this device, and the viewport's picture as the last frame drew it.",
                           objectSchema({}),
                           objectSchema({{"quality", qualitySettings},
                                         {"preset", enumSchema({"low", "medium", "high", "ultra", "custom"}, "The preset of the settings, or custom.")},
                                         {"samples", anySchema("Samples per pixel the viewport is drawn with: the anti-aliasing's request raised to the next count the device offers (MSAA 2x is 4x on a device without 2x); null before the graphics device exists.")},
                                         {"supported_samples", anySchema("The sample counts the device offers, as a list; null before the graphics device exists.")},
                                         {"picture", anySchema("The viewport's picture as the last frame drew it {width, height, samples}: the panel's size times the resolution scale; null if no frame showed the viewport.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           viewGetQuality});
        registry.Register({"view.set_quality",
                           "Sets the graphics quality: a preset (low, medium, high - the default -, ultra) and/or any single setting, applied after the preset. A preference: it is kept with the preferences, never in the model. A value that cannot be taken changes nothing.",
                           objectSchema({{"preset", enumSchema({"low", "medium", "high", "ultra"}, "Start from this preset's settings."), false},
                                         {"shadows", booleanSchema("Shadows of the lights that cast them."), false},
                                         {"shadow_map_size", integerSchema("Width and height of a shadow map in texels: a power of two from 256 to 8192."), false},
                                         {"shadow_cascades", integerSchema("Cascades of the directional light's shadow, 1 to 4."), false},
                                         {"shadow_filter", enumSchema({"hard", "soft", "soft_wide"}, "A shadow's edge: sharp, the penumbra of the light's size up to 24 texels, or up to 48 (for larger maps)."), false},
                                         {"shadow_blocker_taps", integerSchema("Taps of the blocker search, 1 to 32."), false},
                                         {"shadow_filter_taps", integerSchema("Taps of the shadow filter, 1 to 32."), false},
                                         {"ambient_occlusion", booleanSchema("Ambient occlusion where the scene's Environment asks for it (off: never)."), false},
                                         {"ao_quality", enumSchema({"low", "medium", "high"}, "Slices and steps of the ambient occlusion: 1 x 4, 2 x 4, 3 x 6."), false},
                                         {"anti_aliasing", enumSchema({"off", "fxaa", "msaa2", "msaa4", "msaa8"}, "None, FXAA of the finished picture, or multisampling (MSAA) with 2, 4 or 8 samples per pixel - raised to the next count the device offers; FXAA is off with MSAA."), false},
                                         {"resolution_scale", numberSchema("Draw the viewport's picture at this times the panel's size (0.25 to 2); it is shown at the panel's size."), false},
                                         {"frame_cap", integerSchema("Frames per second at most with a window, 0 (none) to 1000; headless frames are never capped."), false},
                                         {"vsync", booleanSchema("The window waits for the display's refresh (the swapchain is made again when this changes)."), false}}),
                           objectSchema({{"changed", booleanSchema("False if the quality was as asked already.")}, {"quality", qualitySettings}}),
                           CommandEffect::SESSION,
                           example(R"({"preset": "ultra", "frame_cap": 120})"),
                           viewSetQuality});
        registry.Register({"view.project",
                           "Returns the pixel of the frame at which the viewport shows a point of the world: where to click to hit it.",
                           objectSchema({{"point", vec3}}),
                           objectSchema({{"in_front", booleanSchema("False for a point behind the eye of a perspective view; the other members are then null.")},
                                         {"inside", booleanSchema("True if the point lies inside the viewport's picture.")},
                                         {"x", anySchema("Pixel column in the frame.")},
                                         {"y", anySchema("Pixel row in the frame.")},
                                         {"depth", anySchema("Depth from 0 (near plane) to 1 (far plane).")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"point": [0.25, 0.0, 0.0]})"),
                           viewProject});
        registry.Register({"view.pick",
                           "Returns the entity whose mesh or glyph the last frame showed at a pixel of the viewport: what a click there selects.",
                           objectSchema({{"at", arraySchema(numberSchema("A pixel coordinate."), "[x, y] in pixels of the frame, inside the viewport's picture.")}}),
                           objectSchema({{"entity", anySchema("Identifier of the entity, or null if nothing is there.")}, {"name", anySchema("Its name, or null.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"at": [400, 300]})"),
                           viewPick});
    }
}
