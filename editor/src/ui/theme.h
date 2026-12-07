#pragma once

#include <cstdint>
#include <span>
#include <string_view>

#include <imgui.h>

#include "icons.h"

// The editor's part of the theme (the engine's is mse/app/theme.h): its fonts - Inter SemiBold for headers and node
// titles, the Lucide icons merged into the text fonts -, the plots' style and colormap, the node canvas's colours and
// the colour and icon of each kind of thing in the model. Private to the editor library.
namespace mse::editor::ui
{
    // Adds Inter SemiBold and merges the icon font into it and into the default font of the current Dear ImGui
    // context (Application added the default font). Called once per context (the editor's layer does). Returns false
    // (logged) if a font cannot be read from the program's data; the editor then draws without icons.
    bool addEditorFonts();
    // How far the icons are moved down against the text they are merged into, in pixels at the default text size (14):
    // a Lucide glyph's middle then stands where the middle of the text's letters is (measured: 2.3 to 2.5 pixels too
    // high without it, in the menus' entries). The widgets that centre an icon in a box take it back (drawIcon).
    inline constexpr float IconGlyphOffset = 2.0f;
    // Inter SemiBold of the current context (with the icons), or nullptr if addEditorFonts was not called for it.
    ImFont* getHeadingFont();
    // The embedded files, byte for byte what assets/fonts holds (for tests).
    std::span<const uint8_t> getHeadingFontData();
    std::span<const uint8_t> getIconFontData();

    // ImPlot's style from the theme's tokens and the colormap "msim" of the eight plot colours, made the default.
    // Called once after ImPlot::CreateContext.
    void applyPlotTheme();
    // The name of the colormap applyPlotTheme adds.
    inline constexpr const char* PlotColormapName = "msim";

    // The colours of the node canvas, from the theme's tokens.
    struct NodeColors
    {
        ImU32 Canvas;
        ImU32 Grid;
        ImU32 Body;
        ImU32 Header;
        ImU32 Border;
        ImU32 Selected;
        ImU32 Error;
        ImU32 Title;
        ImU32 Detail;
        ImU32 LinkPhysical;
        ImU32 LinkSignal;
        ImU32 LinkBinding;
        ImU32 LinkFault;
        // a reference pin, an attachment point's pin, a field's pin, a pin without a target
        ImU32 Pin;
        ImU32 PointPin;
        ImU32 FieldPin;
        ImU32 EmptyPin;
        // a field's value shown at its pin
        ImU32 Value;
        // a block's symbol and a scope's screen
        ImU32 Symbol;
        ImU32 Screen;
        // a link's handle and its cross
        ImU32 Handle;
        ImU32 HandleMark;
        // the row a link is dragged onto
        ImU32 DropRow;
    };
    const NodeColors& getNodeColors();

    // The kind of a thing in the model: the colour of its icon and its node's stripe (the theme's kind.* tokens).
    enum class Kind : uint8_t
    {
        GROUND,
        BODY,
        JOINT,
        FORCE,
        DRIVER,
        SENSOR,
        BLOCK,
        PARAMETER,
        SCRIPT,
        SCENE,
        GROUP
    };
    ImU32 getKindColor(Kind kind);
    // The kind of an entity by the component that makes it what it is ("Body", "Joint", "SpringDamper", "Driver",
    // "PointOfInterest", "Block", "Script"; anything else is SCENE). `ground`: the body is the ground.
    Kind getComponentKind(std::string_view component, bool ground = false);
    ImU32 getKindColor(std::string_view component);
}
