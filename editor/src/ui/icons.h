#pragma once

#include <cstdint>
#include <span>
#include <string_view>

// The editor's icons: one enumerator per concept the user interface shows an icon for, each a glyph of the icon font
// Lucide 1.68.0 (assets/fonts/lucide.ttf, merged into the text fonts by addEditorFonts: an icon is text in the private
// use area). The table of concepts and Lucide names is the design's (docs/architecture.md, "The look: theme, fonts, icons, kit"); a
// Lucide update changes the font file, its license note and the code points here together (icon_test checks every
// code point against the embedded font's character map).
namespace mse::editor::ui
{
    enum class Icon : uint16_t
    {
        NONE,
        NEW,
        OPEN,
        SAVE,
        EXPORT,
        IMPORT,
        UNDO,
        REDO,
        DUPLICATE,
        DELETE,
        RENAME,
        RESET_VALUE,
        PALETTE,
        SELECT,
        MOVE,
        ROTATE,
        SCALE,
        WORLD,
        LOCAL,
        SNAP,
        FOCUS,
        CAMERA_VIEW,
        GRID,
        AXES,
        LAYERS,
        SHAPES,
        WIRES,
        VISIBLE,
        HIDDEN,
        DEBUG_VIEW,
        FIT,
        ZOOM_IN,
        ZOOM_OUT,
        ORTHOGRAPHIC,
        PLAY,
        PAUSE,
        STEP,
        STOP,
        RESET_RUN,
        SPEED,
        FIRST,
        LAST,
        BACK,
        LOOP,
        TRAILS,
        TIME,
        TIMER,
        FOLDER,
        FOLDER_OPEN,
        SETTINGS,
        SOLVER,
        PARAMETERS,
        PARAMETER,
        UNITS,
        GRAVITY,
        BODY,
        GROUND,
        POINT,
        JOINT_REVOLUTE,
        JOINT_PRISMATIC,
        JOINT_FIXED,
        JOINT_SPHERICAL,
        JOINT_CYLINDRICAL,
        JOINT_UNIVERSAL,
        JOINT_DISTANCE,
        JOINT,
        SPRING_DAMPER,
        DRIVER,
        SENSOR,
        SIGNALS,
        BLOCK,
        BLOCK_GAIN,
        BLOCK_SUM,
        BLOCK_INTEGRATOR,
        BLOCK_SCOPE,
        BLOCK_CONSTANT,
        BLOCK_ACTUATOR,
        SCRIPT,
        SCENE,
        LIGHT,
        CAMERA,
        ENVIRONMENT,
        MESH,
        COLLIDER,
        VISUAL,
        MATERIAL,
        PANEL_VIEWPORT,
        PANEL_DIAGRAM,
        PANEL_CONSOLE,
        PANEL_HISTORY,
        PANEL_ASSETS,
        PANEL_PLOT,
        PANEL_SPECTRUM,
        PANEL_GRAPHICS,
        PANEL_PROPERTIES,
        PANEL_TREE,
        ADD,
        REMOVE,
        CLOSE,
        MORE,
        CHEVRON_RIGHT,
        CHEVRON_DOWN,
        SEARCH,
        FILTER,
        GRIP,
        LINK,
        UNLINK,
        PIN,
        OK,
        WARNING,
        ERROR,
        INFO,
        RUNNING,
        HELP,
        KEYBOARD,
        CSV,
        IMAGE,
        DEGREES_OF_FREEDOM,
        BOUND,
        PERSPECTIVE,
        REFRESH,
        RELOAD,
        CLEAR,
        EQUAL_AXES,
        LOG_X,
        LOG_Y,
        AUTO_LAYOUT,
        LAYOUT_SELECTION,
        FIELDS,
        TABLE,
        GROUP,
        INFINITE_PLAY,
        RECORD,
    };

    struct IconInfo
    {
        Icon Id = Icon::NONE;
        // The concept, as the enumerator is called ("NEW").
        std::string_view Concept;
        // Lucide's name ("file-plus") and the code point codepoints.json of the package gives it.
        std::string_view Name;
        uint32_t CodePoint = 0;
    };

    // Every icon but NONE, in the order of the enumeration.
    std::span<const IconInfo> getIcons();
    // The glyph as UTF-8 text (empty for NONE), its Lucide name and its code point (0 for NONE).
    std::string_view getIconGlyph(Icon icon);
    // The same as a null-terminated string (Dear ImGui's menu entries take one); nullptr for NONE.
    const char* getIconGlyphText(Icon icon);
    std::string_view getIconName(Icon icon);
    uint32_t getIconCodePoint(Icon icon);
}
