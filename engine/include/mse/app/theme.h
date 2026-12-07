#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

#include <imgui.h>

// The theme of the user interface: every colour and size the editor and the exported program draw with, as named
// tokens defined once (dark only, one accent colour). applyTheme writes them into Dear ImGui's style; the editor's
// own drawing (the node canvas, the plots, its widgets) reads them from here. No panel writes a colour of its own.
namespace mse
{
    // The colour tokens, sRGB, opaque. Names follow the design's tokens: bg.app is BgApp, kind.body KindBody.
    struct ThemeColors
    {
        // backgrounds: behind the dock space and of inactive tabs; panels and the selected tab; the menu bar, the
        // toolbars, the status bar, section and table headers; menus, popups and tooltips; fields (inset, darker
        // than the panel) and a field under the pointer; secondary buttons; a row under the pointer and pressed;
        // the node canvas and the plot area; a node's body and its title row
        ImU32 BgApp;
        ImU32 BgPanel;
        ImU32 BgRaised;
        ImU32 BgPopup;
        ImU32 BgField;
        ImU32 BgFieldHover;
        ImU32 BgButton;
        ImU32 BgButtonHover;
        ImU32 BgButtonActive;
        ImU32 BgHover;
        ImU32 BgPressed;
        ImU32 BgCanvas;
        ImU32 BgNode;
        ImU32 BgNodeHeader;
        // an expanded group's frame on the node canvas (docs/architecture.md, "Groups": bg.canvas mixed 4 % toward white)
        ImU32 BgGroup;
        // separators, panel borders, the canvas grid; popup, node and table borders
        ImU32 BorderSubtle;
        ImU32 BorderStrong;
        // text and the icons of enabled controls; labels, details and units; what cannot be used and placeholders;
        // links and active tools; text on the accent
        ImU32 TextPrimary;
        ImU32 TextSecondary;
        ImU32 TextDisabled;
        ImU32 TextAccent;
        ImU32 TextOnAccent;
        // the one accent: the primary action, the selection's marker, the focused field, check marks
        ImU32 Accent;
        ImU32 AccentHover;
        ImU32 AccentPressed;
        ImU32 AccentSubtle;
        ImU32 StatusError;
        ImU32 StatusWarning;
        ImU32 StatusSuccess;
        // the status chip: background and text per kind
        ImU32 ChipOkBg;
        ImU32 ChipOkText;
        ImU32 ChipRunBg;
        ImU32 ChipRunText;
        ImU32 ChipWarnBg;
        ImU32 ChipWarnText;
        ImU32 ChipErrorBg;
        ImU32 ChipErrorText;
        // a category per kind of thing in the model (icons, node stripes); never selection or focus
        ImU32 KindGround;
        ImU32 KindBody;
        ImU32 KindJoint;
        ImU32 KindForce;
        ImU32 KindDriver;
        ImU32 KindSensor;
        ImU32 KindBlock;
        ImU32 KindParameter;
        ImU32 KindScript;
        ImU32 KindScene;
        // a group of the node diagram (docs/architecture.md, "Groups": the neutral of the kind colours)
        ImU32 KindGroup;
        // links of the node diagram
        ImU32 LinkPhysical;
        ImU32 LinkSignal;
        ImU32 LinkBinding;
        ImU32 LinkFault;
        // the curves of plots and scopes in this order (the plots' colormap), and the plots' grid
        std::array<ImU32, 8> Plot;
        ImU32 PlotGrid;
    };

    // The sizes in pixels at UI scale 1 (getScaledThemeSizes multiplies them by a scale; the fractions stay).
    struct ThemeSizes
    {
        // text: all text, details and units, headers, the console (font sizes in pixels)
        float FontBody;
        float FontSmall;
        float FontHeading;
        float FontMono;
        // icons in toolbars and the tree, and in row buttons, chevrons and badges
        float Icon;
        float IconSmall;
        // rows of trees, lists and menus; fields and buttons with text
        float RowHeight;
        float FrameHeight;
        // the main toolbar, its buttons; buttons of panel toolbars and the viewport's floating toolbar
        float ToolbarHeight;
        float ToolbarButton;
        float PanelToolbarHeight;
        float PanelButton;
        float StatusBarHeight;
        float TransportHeight;
        // gaps
        float Space1;
        float Space2;
        float Space3;
        float Space4;
        float Indent;
        float RadiusSmall;
        float RadiusMedium;
        float BorderWidth;
        float ScrollbarSize;
        // the label column of property rows: a part of the panel's width, within a minimum and a maximum
        float LabelColumnFraction;
        float LabelColumnMin;
        float LabelColumnMax;
    };

    // A foreground token on a background it is drawn on, with the contrast it must reach (WCAG 2.x: 4.5 for text,
    // 3 for icons, lines and curves).
    struct ContrastPair
    {
        std::string_view Foreground;
        std::string_view Background;
        ImU32 ForegroundColor;
        ImU32 BackgroundColor;
        float Minimum;
    };

    // A colour of Dear ImGui's style and the value applyTheme gives it.
    struct ThemeStyleColor
    {
        int32_t Index;
        ImU32 Color;
    };

    const ThemeColors& getThemeColors();
    const ThemeSizes& getThemeSizes();
    // The sizes times `scale` (fonts, heights, gaps, radii; not the fractions).
    ThemeSizes getScaledThemeSizes(float scale);
    // The scale the last applyTheme was given (1 before the first), which the editor's widgets size themselves by.
    float getThemeScale();

    // Sets the current Dear ImGui context's style: every ImGuiCol_ from the tokens (getThemeStyleColors), the style
    // sizes of the theme, all multiplied by `scale` (ScaleAllSizes) and the fonts drawn at their size times `scale`
    // (FontScaleDpi). The text size (FontSizeBase) is kept. Call between frames; does nothing without a context.
    void applyTheme(float scale);
    // Every ImGuiCol_ once, with its value.
    std::span<const ThemeStyleColor> getThemeStyleColors();
    // Every pair of a foreground and a background of the design's contrast table.
    std::span<const ContrastPair> getContrastPairs();
    // The WCAG 2.x contrast ratio (L1 + 0.05) / (L2 + 0.05) of two colours' relative luminances (alpha ignored).
    float getContrastRatio(ImU32 a, ImU32 b);
}
