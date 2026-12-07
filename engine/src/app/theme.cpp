#include "theme.h"

#include <cfloat>
#include <cmath>
#include <vector>

namespace mse
{
    namespace
    {
        // A colour written as the design writes it, 0xRRGGBB, opaque; or with an alpha of 0 to 255.
        constexpr ImU32 rgb(uint32_t value, uint32_t alpha = 255)
        {
            return IM_COL32((value >> 16) & 0xff, (value >> 8) & 0xff, value & 0xff, alpha);
        }

        // The values of the colour tokens (docs/architecture.md, "The look: theme, fonts, icons, kit").
        constexpr ThemeColors Colors = {
            rgb(0x131417),  // BgApp
            rgb(0x1C1E22),  // BgPanel
            rgb(0x24272C),  // BgRaised
            rgb(0x24272C),  // BgPopup
            rgb(0x141518),  // BgField
            rgb(0x1A1C20),  // BgFieldHover
            rgb(0x2A2D33),  // BgButton
            rgb(0x33373E),  // BgButtonHover
            rgb(0x3B4049),  // BgButtonActive
            rgb(0x2C3036),  // BgHover
            rgb(0x343941),  // BgPressed
            rgb(0x17191C),  // BgCanvas
            rgb(0x23262B),  // BgNode
            rgb(0x2A2E34),  // BgNodeHeader
            rgb(0x202225),  // BgGroup
            rgb(0x2B2E34),  // BorderSubtle
            rgb(0x3D424B),  // BorderStrong
            rgb(0xE4E6EA),  // TextPrimary
            rgb(0xA2A8B2),  // TextSecondary
            rgb(0x6B717C),  // TextDisabled
            rgb(0x6AAAF5),  // TextAccent
            rgb(0xFFFFFF),  // TextOnAccent
            rgb(0x2B74D6),  // Accent
            rgb(0x2A6FCC),  // AccentHover
            rgb(0x2563B8),  // AccentPressed
            rgb(0x1F3A5C),  // AccentSubtle
            rgb(0xF0646A),  // StatusError
            rgb(0xE3A33B),  // StatusWarning
            rgb(0x4CC38A),  // StatusSuccess
            rgb(0x1E3A2A),  // ChipOkBg
            rgb(0x8FE0B5),  // ChipOkText
            rgb(0x1F3A5C),  // ChipRunBg
            rgb(0x9CC6F8),  // ChipRunText
            rgb(0x3D2F14),  // ChipWarnBg
            rgb(0xF2C46B),  // ChipWarnText
            rgb(0x45201F),  // ChipErrorBg
            rgb(0xFF9A9C),  // ChipErrorText
            rgb(0x8E949E),  // KindGround
            rgb(0x45B3A8),  // KindBody
            rgb(0xD9935A),  // KindJoint
            rgb(0x86C06A),  // KindForce
            rgb(0xD9B34A),  // KindDriver
            rgb(0xD07FC4),  // KindSensor
            rgb(0xA48AE6),  // KindBlock
            rgb(0x4FC1E9),  // KindParameter
            rgb(0x9AA8B8),  // KindScript
            rgb(0x8E949E),  // KindScene
            rgb(0x8A8F98),  // KindGroup
            rgb(0xA9B0BA),  // LinkPhysical
            rgb(0xA48AE6),  // LinkSignal
            rgb(0x4FC1E9),  // LinkBinding
            rgb(0xF0646A),  // LinkFault
            {rgb(0x5B9BF0), rgb(0xE5A13C), rgb(0x4CC38A), rgb(0xE06C75), rgb(0x56B6C2), rgb(0xC792EA), rgb(0xD8C35A), rgb(0x9AA8B8)},
            rgb(0x2C3036),  // PlotGrid
        };

        // The sizes at UI scale 1 (docs/architecture.md, "The look: theme, fonts, icons, kit").
        constexpr ThemeSizes Sizes = {
            14.0f,  // FontBody
            12.0f,  // FontSmall
            13.0f,  // FontHeading
            13.0f,  // FontMono
            16.0f,  // Icon
            14.0f,  // IconSmall
            24.0f,  // RowHeight
            24.0f,  // FrameHeight
            40.0f,  // ToolbarHeight
            28.0f,  // ToolbarButton
            32.0f,  // PanelToolbarHeight
            24.0f,  // PanelButton
            24.0f,  // StatusBarHeight
            32.0f,  // TransportHeight
            4.0f,  // Space1
            8.0f,  // Space2
            12.0f,  // Space3
            16.0f,  // Space4
            16.0f,  // Indent
            4.0f,  // RadiusSmall
            6.0f,  // RadiusMedium
            1.0f,  // BorderWidth
            10.0f,  // ScrollbarSize
            0.42f,  // LabelColumnFraction
            120.0f,  // LabelColumnMin
            220.0f,  // LabelColumnMax
        };

        // The scrollbar's grab under the pointer and while it is dragged: two steps lighter than border.strong (the
        // design's table gives them as values, not as tokens).
        constexpr ImU32 ScrollbarGrabHovered = rgb(0x4A505A);
        constexpr ImU32 ScrollbarGrabActive = rgb(0x565D68);

        constexpr ImU32 Transparent = IM_COL32(0, 0, 0, 0);

        // Every ImGuiCol_ and its token (the design's table in 1.3).
        const std::vector<ThemeStyleColor>& styleColors()
        {
            static const std::vector<ThemeStyleColor> table = {
                {ImGuiCol_Text, Colors.TextPrimary},
                {ImGuiCol_TextDisabled, Colors.TextDisabled},
                {ImGuiCol_WindowBg, Colors.BgPanel},
                {ImGuiCol_ChildBg, Transparent},
                {ImGuiCol_PopupBg, Colors.BgPopup},
                {ImGuiCol_Border, Colors.BorderSubtle},
                {ImGuiCol_BorderShadow, Transparent},
                {ImGuiCol_FrameBg, Colors.BgField},
                {ImGuiCol_FrameBgHovered, Colors.BgFieldHover},
                {ImGuiCol_FrameBgActive, Colors.BgField},
                {ImGuiCol_TitleBg, Colors.BgApp},
                {ImGuiCol_TitleBgActive, Colors.BgApp},
                {ImGuiCol_TitleBgCollapsed, Colors.BgApp},
                {ImGuiCol_MenuBarBg, Colors.BgRaised},
                {ImGuiCol_ScrollbarBg, Transparent},
                {ImGuiCol_ScrollbarGrab, Colors.BorderStrong},
                {ImGuiCol_ScrollbarGrabHovered, ScrollbarGrabHovered},
                {ImGuiCol_ScrollbarGrabActive, ScrollbarGrabActive},
                {ImGuiCol_CheckMark, Colors.TextOnAccent},
                {ImGuiCol_CheckboxSelectedBg, Colors.Accent},
                {ImGuiCol_SliderGrab, Colors.Accent},
                {ImGuiCol_SliderGrabActive, Colors.AccentPressed},
                {ImGuiCol_Button, Colors.BgButton},
                {ImGuiCol_ButtonHovered, Colors.BgButtonHover},
                {ImGuiCol_ButtonActive, Colors.BgButtonActive},
                {ImGuiCol_Header, Colors.AccentSubtle},
                {ImGuiCol_HeaderHovered, Colors.BgHover},
                {ImGuiCol_HeaderActive, Colors.BgPressed},
                {ImGuiCol_Separator, Colors.BorderSubtle},
                {ImGuiCol_SeparatorHovered, Colors.Accent},
                {ImGuiCol_SeparatorActive, Colors.Accent},
                {ImGuiCol_ResizeGrip, Transparent},
                {ImGuiCol_ResizeGripHovered, Colors.Accent},
                {ImGuiCol_ResizeGripActive, Colors.Accent},
                {ImGuiCol_InputTextCursor, Colors.TextPrimary},
                {ImGuiCol_TabHovered, Colors.BgHover},
                {ImGuiCol_Tab, Colors.BgApp},
                {ImGuiCol_TabSelected, Colors.BgPanel},
                {ImGuiCol_TabSelectedOverline, Colors.Accent},
                {ImGuiCol_TabDimmed, Colors.BgApp},
                {ImGuiCol_TabDimmedSelected, Colors.BgPanel},
                {ImGuiCol_TabDimmedSelectedOverline, Colors.BorderStrong},
                {ImGuiCol_DockingPreview, (Colors.Accent & ~IM_COL32_A_MASK) | (102u << IM_COL32_A_SHIFT)},
                {ImGuiCol_DockingEmptyBg, Colors.BgApp},
                {ImGuiCol_PlotLines, Colors.Plot[0]},
                {ImGuiCol_PlotLinesHovered, Colors.TextAccent},
                {ImGuiCol_PlotHistogram, Colors.Plot[0]},
                {ImGuiCol_PlotHistogramHovered, Colors.TextAccent},
                {ImGuiCol_TableHeaderBg, Colors.BgRaised},
                {ImGuiCol_TableBorderStrong, Colors.BorderStrong},
                {ImGuiCol_TableBorderLight, Colors.BorderSubtle},
                {ImGuiCol_TableRowBg, Transparent},
                {ImGuiCol_TableRowBgAlt, IM_COL32(255, 255, 255, 5)},
                {ImGuiCol_TextLink, Colors.TextAccent},
                {ImGuiCol_TextSelectedBg, (Colors.Accent & ~IM_COL32_A_MASK) | (89u << IM_COL32_A_SHIFT)},
                {ImGuiCol_TreeLines, Colors.BorderSubtle},
                {ImGuiCol_DragDropTarget, Colors.Accent},
                {ImGuiCol_DragDropTargetBg, (Colors.Accent & ~IM_COL32_A_MASK) | (38u << IM_COL32_A_SHIFT)},
                {ImGuiCol_UnsavedMarker, Colors.TextPrimary},
                {ImGuiCol_NavCursor, Colors.Accent},
                {ImGuiCol_NavWindowingHighlight, IM_COL32(255, 255, 255, 179)},
                {ImGuiCol_NavWindowingDimBg, IM_COL32(0, 0, 0, 102)},
                {ImGuiCol_ModalWindowDimBg, IM_COL32(0, 0, 0, 140)},
            };
            return table;
        }

        // The design's contrast table (1.1): each foreground with the backgrounds it is drawn on.
        const std::vector<ContrastPair>& contrastPairs()
        {
            static const std::vector<ContrastPair> table = []()
            {
                constexpr float Text = 4.5f;
                constexpr float Icon = 3.0f;
                struct Named
                {
                    std::string_view Name;
                    ImU32 Color;
                };
                const Named appBg = {"bg.app", Colors.BgApp};
                const Named panel = {"bg.panel", Colors.BgPanel};
                const Named raised = {"bg.raised", Colors.BgRaised};
                const Named field = {"bg.field", Colors.BgField};
                const Named fieldHover = {"bg.field_hover", Colors.BgFieldHover};
                const Named hover = {"bg.hover", Colors.BgHover};
                const Named pressed = {"bg.pressed", Colors.BgPressed};
                const Named popup = {"bg.popup", Colors.BgPopup};
                const Named canvas = {"bg.canvas", Colors.BgCanvas};
                const Named node = {"bg.node", Colors.BgNode};
                const Named nodeHeader = {"bg.node_header", Colors.BgNodeHeader};
                const Named subtle = {"accent.subtle", Colors.AccentSubtle};
                const Named button = {"bg.button", Colors.BgButton};
                const Named buttonHover = {"bg.button_hover", Colors.BgButtonHover};
                const Named buttonActive = {"bg.button_active", Colors.BgButtonActive};
                std::vector<ContrastPair> pairs;
                const auto add = [&pairs](std::string_view name, ImU32 color, float minimum, std::initializer_list<Named> backgrounds)
                {
                    for(const Named& background : backgrounds)
                    {
                        pairs.push_back({name, background.Name, color, background.Color, minimum});
                    }
                };
                add("text.primary", Colors.TextPrimary, Text, {appBg, panel, raised, field, fieldHover, hover, pressed, popup, node, nodeHeader, subtle, button, buttonHover, buttonActive});
                add("text.secondary", Colors.TextSecondary, Text, {appBg, panel, raised, field, hover, popup, node, nodeHeader, subtle, button});
                add("text.disabled", Colors.TextDisabled, Icon, {panel, raised, field});
                add("text.on_accent", Colors.TextOnAccent, Text, {{"accent", Colors.Accent}, {"accent.pressed", Colors.AccentPressed}, {"accent.hover", Colors.AccentHover}});
                add("text.accent", Colors.TextAccent, Text, {panel, raised, field, subtle});
                add("status.error", Colors.StatusError, Text, {panel, raised, field});
                add("status.warning", Colors.StatusWarning, Text, {panel, raised, field});
                add("status.success", Colors.StatusSuccess, Text, {panel, raised});
                add("chip.ok.text", Colors.ChipOkText, Text, {{"chip.ok.bg", Colors.ChipOkBg}});
                add("chip.warn.text", Colors.ChipWarnText, Text, {{"chip.warn.bg", Colors.ChipWarnBg}});
                add("chip.error.text", Colors.ChipErrorText, Text, {{"chip.error.bg", Colors.ChipErrorBg}});
                add("chip.run.text", Colors.ChipRunText, Text, {{"chip.run.bg", Colors.ChipRunBg}});
                const Named kinds[] = {{"kind.ground", Colors.KindGround}, {"kind.body", Colors.KindBody}, {"kind.joint", Colors.KindJoint}, {"kind.force", Colors.KindForce}, {"kind.driver", Colors.KindDriver}, {"kind.sensor", Colors.KindSensor}, {"kind.block", Colors.KindBlock}, {"kind.parameter", Colors.KindParameter}, {"kind.script", Colors.KindScript}, {"kind.scene", Colors.KindScene}, {"kind.group", Colors.KindGroup}};
                for(const Named& kind : kinds)
                {
                    add(kind.Name, kind.Color, Icon, {panel, raised, node, nodeHeader, subtle});
                }
                const Named links[] = {{"link.physical", Colors.LinkPhysical}, {"link.signal", Colors.LinkSignal}, {"link.binding", Colors.LinkBinding}, {"link.fault", Colors.LinkFault}};
                for(const Named& link : links)
                {
                    add(link.Name, link.Color, Icon, {canvas});
                }
                add("accent", Colors.Accent, Icon, {panel, raised, canvas, node, field});
                const std::string_view plotNames[8] = {"plot.1", "plot.2", "plot.3", "plot.4", "plot.5", "plot.6", "plot.7", "plot.8"};
                for(uint32_t i = 0; i < 8; ++i)
                {
                    add(plotNames[i], Colors.Plot[i], Icon, {canvas});
                }
                return pairs;
            }();
            return table;
        }

        float relativeLuminance(ImU32 color)
        {
            const double channels[3] = {static_cast<double>((color >> IM_COL32_R_SHIFT) & 0xff) / 255.0, static_cast<double>((color >> IM_COL32_G_SHIFT) & 0xff) / 255.0, static_cast<double>((color >> IM_COL32_B_SHIFT) & 0xff) / 255.0};
            double linear[3] = {};
            for(uint32_t i = 0; i < 3; ++i)
            {
                //the sRGB transfer function, as WCAG 2.2 defines the relative luminance
                linear[i] = channels[i] <= 0.04045 ? channels[i] / 12.92 : std::pow((channels[i] + 0.055) / 1.055, 2.4);
            }
            return static_cast<float>(0.2126 * linear[0] + 0.7152 * linear[1] + 0.0722 * linear[2]);
        }

        float CurrentScale = 1.0f;
    }

    const ThemeColors& getThemeColors()
    {
        return Colors;
    }

    const ThemeSizes& getThemeSizes()
    {
        return Sizes;
    }

    ThemeSizes getScaledThemeSizes(float scale)
    {
        ThemeSizes sizes = Sizes;
        for(float* size : {&sizes.FontBody, &sizes.FontSmall, &sizes.FontHeading, &sizes.FontMono, &sizes.Icon, &sizes.IconSmall, &sizes.RowHeight, &sizes.FrameHeight, &sizes.ToolbarHeight, &sizes.ToolbarButton, &sizes.PanelToolbarHeight, &sizes.PanelButton, &sizes.StatusBarHeight,
                           &sizes.TransportHeight, &sizes.Space1, &sizes.Space2, &sizes.Space3, &sizes.Space4, &sizes.Indent, &sizes.RadiusSmall, &sizes.RadiusMedium, &sizes.BorderWidth, &sizes.ScrollbarSize, &sizes.LabelColumnMin, &sizes.LabelColumnMax})
        {
            *size *= scale;
        }
        return sizes;
    }

    float getThemeScale()
    {
        return CurrentScale;
    }

    void applyTheme(float scale)
    {
        if(ImGui::GetCurrentContext() == nullptr)
        {
            return;
        }
        ImGuiStyle& current = ImGui::GetStyle();
        ImGuiStyle style;
        //the text's size is a preference of its own (uifont.h), not part of the theme
        style.FontSizeBase = current.FontSizeBase;
        for(const ThemeStyleColor& entry : styleColors())
        {
            style.Colors[entry.Index] = ImGui::ColorConvertU32ToFloat4(entry.Color);
        }
        // the style's sizes (docs/architecture.md, "The look: theme, fonts, icons, kit")
        style.WindowPadding = ImVec2(8.0f, 8.0f);
        style.WindowRounding = 0.0f;
        style.PopupRounding = Sizes.RadiusMedium;
        style.ChildRounding = Sizes.RadiusSmall;
        style.FrameRounding = Sizes.RadiusSmall;
        style.GrabRounding = Sizes.RadiusSmall;
        style.TabRounding = Sizes.RadiusSmall;
        style.ScrollbarRounding = Sizes.RadiusSmall;
        style.MenuItemRounding = Sizes.RadiusSmall;
        style.SelectableRounding = Sizes.RadiusSmall;
        style.WindowBorderSize = 1.0f;
        style.PopupBorderSize = 1.0f;
        style.FrameBorderSize = 0.0f;
        style.ChildBorderSize = 0.0f;
        style.TabBorderSize = 0.0f;
        style.TabBarBorderSize = 1.0f;
        style.TabBarOverlineSize = 2.0f;
        style.FramePadding = ImVec2(8.0f, 5.0f);
        style.ItemSpacing = ImVec2(8.0f, 6.0f);
        style.ItemInnerSpacing = ImVec2(6.0f, 4.0f);
        style.CellPadding = ImVec2(6.0f, 3.0f);
        style.IndentSpacing = Sizes.Indent;
        style.ScrollbarSize = Sizes.ScrollbarSize;
        style.GrabMinSize = 10.0f;
        style.SeparatorSize = 1.0f;
        style.DockingSeparatorSize = 2.0f;
        style.WindowMenuButtonPosition = ImGuiDir_None;
        //a panel closes by the close button of its tab, shown while the pointer is over the tab; the dock node has
        //no close button of its own
        style.DockingNodeHasCloseButton = false;
        style.TabCloseButtonMinWidthSelected = 0.0f;
        style.TabCloseButtonMinWidthUnselected = FLT_MAX;
        style.TreeLinesSize = 1.0f;
        style.HoverDelayShort = 0.25f;
        style.HoverDelayNormal = 0.5f;
        style.ScaleAllSizes(scale);
        style.FontScaleDpi = scale;
        current = style;
        CurrentScale = scale;
    }

    std::span<const ThemeStyleColor> getThemeStyleColors()
    {
        return styleColors();
    }

    std::span<const ContrastPair> getContrastPairs()
    {
        return contrastPairs();
    }

    float getContrastRatio(ImU32 a, ImU32 b)
    {
        const float la = relativeLuminance(a);
        const float lb = relativeLuminance(b);
        const float lighter = la > lb ? la : lb;
        const float darker = la > lb ? lb : la;
        return (lighter + 0.05f) / (darker + 0.05f);
    }
}
