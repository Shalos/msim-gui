#include "icons.h"

#include <array>
#include <string>

namespace mse::editor::ui
{
    namespace
    {
        // Enumerator, concept, Lucide name, code point (package lucide-static 1.68.0, font/codepoints.json).
        constexpr IconInfo Icons[] = {
            {Icon::NEW, "NEW", "file-plus", 0xE0C9},
            {Icon::OPEN, "OPEN", "folder-open", 0xE247},
            {Icon::SAVE, "SAVE", "save", 0xE14D},
            {Icon::EXPORT, "EXPORT", "package", 0xE129},
            {Icon::IMPORT, "IMPORT", "file-input", 0xE0C5},
            {Icon::UNDO, "UNDO", "undo-2", 0xE2A1},
            {Icon::REDO, "REDO", "redo-2", 0xE2A0},
            {Icon::DUPLICATE, "DUPLICATE", "copy", 0xE09E},
            {Icon::DELETE, "DELETE", "trash-2", 0xE18E},
            {Icon::RENAME, "RENAME", "pencil", 0xE1F9},
            {Icon::RESET_VALUE, "RESET_VALUE", "rotate-ccw", 0xE148},
            {Icon::PALETTE, "PALETTE", "command", 0xE09A},
            {Icon::SELECT, "SELECT", "mouse-pointer-2", 0xE1C3},
            {Icon::MOVE, "MOVE", "move", 0xE121},
            {Icon::ROTATE, "ROTATE", "rotate-3d", 0xE2EA},
            {Icon::SCALE, "SCALE", "scaling", 0xE2EC},
            {Icon::WORLD, "WORLD", "globe", 0xE0E8},
            {Icon::LOCAL, "LOCAL", "box", 0xE061},
            {Icon::SNAP, "SNAP", "magnet", 0xE2B5},
            {Icon::FOCUS, "FOCUS", "scan", 0xE257},
            {Icon::CAMERA_VIEW, "CAMERA_VIEW", "video", 0xE1A5},
            {Icon::GRID, "GRID", "grid-3x3", 0xE0E9},
            {Icon::AXES, "AXES", "axis-3d", 0xE2FE},
            {Icon::LAYERS, "LAYERS", "layers", 0xE529},
            {Icon::SHAPES, "SHAPES", "shapes", 0xE4B3},
            {Icon::WIRES, "WIRES", "spline", 0xE38B},
            {Icon::VISIBLE, "VISIBLE", "eye", 0xE0BA},
            {Icon::HIDDEN, "HIDDEN", "eye-off", 0xE0BB},
            {Icon::DEBUG_VIEW, "DEBUG_VIEW", "bug", 0xE20C},
            {Icon::FIT, "FIT", "maximize", 0xE112},
            {Icon::ZOOM_IN, "ZOOM_IN", "zoom-in", 0xE1B6},
            {Icon::ZOOM_OUT, "ZOOM_OUT", "zoom-out", 0xE1B7},
            {Icon::ORTHOGRAPHIC, "ORTHOGRAPHIC", "square", 0xE167},
            {Icon::PLAY, "PLAY", "play", 0xE13C},
            {Icon::PAUSE, "PAUSE", "pause", 0xE12E},
            {Icon::STEP, "STEP", "step-forward", 0xE3EA},
            {Icon::STOP, "STOP", "square", 0xE167},
            {Icon::RESET_RUN, "RESET_RUN", "rotate-ccw", 0xE148},
            {Icon::SPEED, "SPEED", "gauge", 0xE1BF},
            {Icon::FIRST, "FIRST", "skip-back", 0xE15F},
            {Icon::LAST, "LAST", "skip-forward", 0xE160},
            {Icon::BACK, "BACK", "step-back", 0xE3E9},
            {Icon::LOOP, "LOOP", "repeat", 0xE146},
            {Icon::TRAILS, "TRAILS", "route", 0xE53E},
            {Icon::TIME, "TIME", "clock", 0xE087},
            {Icon::TIMER, "TIMER", "timer", 0xE1E0},
            {Icon::FOLDER, "FOLDER", "folder", 0xE0D7},
            {Icon::FOLDER_OPEN, "FOLDER_OPEN", "folder-open", 0xE247},
            {Icon::SETTINGS, "SETTINGS", "settings", 0xE154},
            {Icon::SOLVER, "SOLVER", "cpu", 0xE0A9},
            {Icon::PARAMETERS, "PARAMETERS", "variable", 0xE473},
            {Icon::PARAMETER, "PARAMETER", "pi", 0xE472},
            {Icon::UNITS, "UNITS", "ruler", 0xE14B},
            {Icon::GRAVITY, "GRAVITY", "arrow-down-to-line", 0xE455},
            {Icon::BODY, "BODY", "box", 0xE061},
            {Icon::GROUND, "GROUND", "anchor", 0xE03F},
            {Icon::POINT, "POINT", "map-pin", 0xE111},
            {Icon::JOINT_REVOLUTE, "JOINT_REVOLUTE", "circle-dot", 0xE345},
            {Icon::JOINT_PRISMATIC, "JOINT_PRISMATIC", "move-horizontal", 0xE1C6},
            {Icon::JOINT_FIXED, "JOINT_FIXED", "lock", 0xE10B},
            {Icon::JOINT_SPHERICAL, "JOINT_SPHERICAL", "globe", 0xE0E8},
            {Icon::JOINT_CYLINDRICAL, "JOINT_CYLINDRICAL", "cylinder", 0xE525},
            {Icon::JOINT_UNIVERSAL, "JOINT_UNIVERSAL", "plus", 0xE13D},
            {Icon::JOINT_DISTANCE, "JOINT_DISTANCE", "ruler", 0xE14B},
            {Icon::JOINT, "JOINT", "link", 0xE102},
            {Icon::SPRING_DAMPER, "SPRING_DAMPER", "waves", 0xE283},
            {Icon::DRIVER, "DRIVER", "cog", 0xE30B},
            {Icon::SENSOR, "SENSOR", "crosshair", 0xE0AC},
            {Icon::SIGNALS, "SIGNALS", "workflow", 0xE425},
            {Icon::BLOCK, "BLOCK", "square-function", 0xE22D},
            {Icon::BLOCK_GAIN, "BLOCK_GAIN", "triangle-right", 0xE4ED},
            {Icon::BLOCK_SUM, "BLOCK_SUM", "sigma", 0xE201},
            {Icon::BLOCK_INTEGRATOR, "BLOCK_INTEGRATOR", "square-function", 0xE22D},
            {Icon::BLOCK_SCOPE, "BLOCK_SCOPE", "activity", 0xE038},
            {Icon::BLOCK_CONSTANT, "BLOCK_CONSTANT", "hash", 0xE0EF},
            {Icon::BLOCK_ACTUATOR, "BLOCK_ACTUATOR", "zap", 0xE1B4},
            {Icon::SCRIPT, "SCRIPT", "file-code", 0xE0C3},
            {Icon::SCENE, "SCENE", "clapperboard", 0xE29B},
            {Icon::LIGHT, "LIGHT", "lightbulb", 0xE1C2},
            {Icon::CAMERA, "CAMERA", "camera", 0xE064},
            {Icon::ENVIRONMENT, "ENVIRONMENT", "image", 0xE0F6},
            {Icon::MESH, "MESH", "shapes", 0xE4B3},
            {Icon::COLLIDER, "COLLIDER", "shield", 0xE158},
            {Icon::VISUAL, "VISUAL", "palette", 0xE1DD},
            {Icon::MATERIAL, "MATERIAL", "paint-bucket", 0xE2E6},
            {Icon::PANEL_VIEWPORT, "PANEL_VIEWPORT", "box", 0xE061},
            {Icon::PANEL_DIAGRAM, "PANEL_DIAGRAM", "workflow", 0xE425},
            {Icon::PANEL_CONSOLE, "PANEL_CONSOLE", "terminal", 0xE181},
            {Icon::PANEL_HISTORY, "PANEL_HISTORY", "history", 0xE1F5},
            {Icon::PANEL_ASSETS, "PANEL_ASSETS", "folder-tree", 0xE33C},
            {Icon::PANEL_PLOT, "PANEL_PLOT", "chart-line", 0xE2A5},
            {Icon::PANEL_SPECTRUM, "PANEL_SPECTRUM", "audio-waveform", 0xE55B},
            {Icon::PANEL_GRAPHICS, "PANEL_GRAPHICS", "monitor", 0xE11D},
            {Icon::PANEL_PROPERTIES, "PANEL_PROPERTIES", "sliders-horizontal", 0xE29A},
            {Icon::PANEL_TREE, "PANEL_TREE", "list-tree", 0xE408},
            {Icon::ADD, "ADD", "plus", 0xE13D},
            {Icon::REMOVE, "REMOVE", "minus", 0xE11C},
            {Icon::CLOSE, "CLOSE", "x", 0xE1B2},
            {Icon::MORE, "MORE", "ellipsis-vertical", 0xE0B7},
            {Icon::CHEVRON_RIGHT, "CHEVRON_RIGHT", "chevron-right", 0xE06F},
            {Icon::CHEVRON_DOWN, "CHEVRON_DOWN", "chevron-down", 0xE06D},
            {Icon::SEARCH, "SEARCH", "search", 0xE151},
            {Icon::FILTER, "FILTER", "funnel", 0xE0DC},
            {Icon::GRIP, "GRIP", "grip-vertical", 0xE0EB},
            {Icon::LINK, "LINK", "link", 0xE102},
            {Icon::UNLINK, "UNLINK", "unlink", 0xE19C},
            {Icon::PIN, "PIN", "pin", 0xE259},
            {Icon::OK, "OK", "circle-check", 0xE226},
            {Icon::WARNING, "WARNING", "triangle-alert", 0xE193},
            {Icon::ERROR, "ERROR", "circle-x", 0xE084},
            {Icon::INFO, "INFO", "info", 0xE0F9},
            {Icon::RUNNING, "RUNNING", "loader-circle", 0xE10A},
            {Icon::HELP, "HELP", "circle-help", 0xE082},
            {Icon::KEYBOARD, "KEYBOARD", "keyboard", 0xE284},
            {Icon::CSV, "CSV", "sheet", 0xE157},
            {Icon::IMAGE, "IMAGE", "image", 0xE0F6},
            {Icon::DEGREES_OF_FREEDOM, "DEGREES_OF_FREEDOM", "move-3d", 0xE2E5},
            {Icon::BOUND, "BOUND", "link-2", 0xE103},
            {Icon::PERSPECTIVE, "PERSPECTIVE", "box", 0xE061},
            {Icon::REFRESH, "REFRESH", "refresh-cw", 0xE145},
            {Icon::RELOAD, "RELOAD", "folder-sync", 0xE4C9},
            {Icon::CLEAR, "CLEAR", "eraser", 0xE28F},
            {Icon::EQUAL_AXES, "EQUAL_AXES", "ratio", 0xE4E8},
            {Icon::LOG_X, "LOG_X", "arrow-left-right", 0xE24A},
            {Icon::LOG_Y, "LOG_Y", "arrow-up-down", 0xE37D},
            {Icon::AUTO_LAYOUT, "AUTO_LAYOUT", "layout-grid", 0xE0FF},
            {Icon::LAYOUT_SELECTION, "LAYOUT_SELECTION", "wand-sparkles", 0xE357},
            {Icon::FIELDS, "FIELDS", "list-plus", 0xE23F},
            {Icon::TABLE, "TABLE", "table-2", 0xE2F9},
            {Icon::GROUP, "GROUP", "group", 0xE464},
            {Icon::INFINITE_PLAY, "INFINITE_PLAY", "infinity", 0xE1E7},
            {Icon::RECORD, "RECORD", "circle-dot", 0xE345},
        };
        constexpr uint32_t IconCount = sizeof(Icons) / sizeof(Icons[0]);
        static_assert(IconCount == static_cast<uint32_t>(Icon::RECORD), "one row per enumerator");
        constexpr bool inOrder()
        {
            for(uint32_t i = 0; i < IconCount; ++i)
            {
                if(static_cast<uint32_t>(Icons[i].Id) != i + 1)
                {
                    return false;
                }
            }
            return true;
        }
        static_assert(inOrder(), "the rows in the order of the enumeration");

        // The UTF-8 of every code point, made once: a glyph is 3 bytes for the basic multilingual plane.
        const std::array<std::string, IconCount + 1>& glyphs()
        {
            static const std::array<std::string, IconCount + 1> texts = []()
            {
                std::array<std::string, IconCount + 1> made;
                for(const IconInfo& info : Icons)
                {
                    const uint32_t c = info.CodePoint;
                    std::string text;
                    if(c < 0x80)
                    {
                        text += static_cast<char>(c);
                    }
                    else if(c < 0x800)
                    {
                        text += static_cast<char>(0xC0 | (c >> 6));
                        text += static_cast<char>(0x80 | (c & 0x3F));
                    }
                    else if(c < 0x10000)
                    {
                        text += static_cast<char>(0xE0 | (c >> 12));
                        text += static_cast<char>(0x80 | ((c >> 6) & 0x3F));
                        text += static_cast<char>(0x80 | (c & 0x3F));
                    }
                    else
                    {
                        text += static_cast<char>(0xF0 | (c >> 18));
                        text += static_cast<char>(0x80 | ((c >> 12) & 0x3F));
                        text += static_cast<char>(0x80 | ((c >> 6) & 0x3F));
                        text += static_cast<char>(0x80 | (c & 0x3F));
                    }
                    made[static_cast<uint32_t>(info.Id)] = std::move(text);
                }
                return made;
            }();
            return texts;
        }
    }

    std::span<const IconInfo> getIcons()
    {
        return Icons;
    }

    std::string_view getIconGlyph(Icon icon)
    {
        const uint32_t index = static_cast<uint32_t>(icon);
        return index <= IconCount ? std::string_view(glyphs()[index]) : std::string_view();
    }

    const char* getIconGlyphText(Icon icon)
    {
        const uint32_t index = static_cast<uint32_t>(icon);
        return index >= 1 && index <= IconCount ? glyphs()[index].c_str() : nullptr;
    }

    std::string_view getIconName(Icon icon)
    {
        const uint32_t index = static_cast<uint32_t>(icon);
        return index >= 1 && index <= IconCount ? Icons[index - 1].Name : std::string_view();
    }

    uint32_t getIconCodePoint(Icon icon)
    {
        const uint32_t index = static_cast<uint32_t>(icon);
        return index >= 1 && index <= IconCount ? Icons[index - 1].CodePoint : 0;
    }
}
