#include "theme.h"

#include <implot.h>

#include "editorfonts.h"

#include "mse/app/theme.h"
#include "mse/app/uifont.h"
#include "mse/core/log.h"

namespace mse::editor::ui
{
    namespace
    {
        // The heading font of the context addEditorFonts was last called for (one context exists at a time).
        ImFont* HeadingFont = nullptr;
        ImGuiContext* HeadingContext = nullptr;

        ImVec4 toVec4(ImU32 color)
        {
            return ImGui::ColorConvertU32ToFloat4(color);
        }

        ImU32 withAlpha(ImU32 color, uint32_t alpha)
        {
            return (color & ~IM_COL32_A_MASK) | (alpha << IM_COL32_A_SHIFT);
        }
    }

    bool addEditorFonts()
    {
        HeadingFont = nullptr;
        HeadingContext = ImGui::GetCurrentContext();
        ImFont* regular = HeadingContext != nullptr ? ImGui::GetIO().FontDefault : nullptr;
        if(regular == nullptr)
        {
            logError("editor", "the editor's fonts need the user interface's default font");
            return false;
        }
        ImFont* heading = addUiFont(embedded::interSemiBold(), "Inter SemiBold");
        //the icons are glyphs of the private use area in both text fonts: an icon is text
        const bool icons = addUiFont(embedded::lucideIcons(), "Lucide", regular, IconGlyphOffset) != nullptr && (heading == nullptr || addUiFont(embedded::lucideIcons(), "Lucide", heading, IconGlyphOffset) != nullptr);
        HeadingFont = heading;
        return heading != nullptr && icons;
    }

    ImFont* getHeadingFont()
    {
        return ImGui::GetCurrentContext() == HeadingContext ? HeadingFont : nullptr;
    }

    std::span<const uint8_t> getHeadingFontData()
    {
        return embedded::interSemiBold();
    }

    std::span<const uint8_t> getIconFontData()
    {
        return embedded::lucideIcons();
    }

    void applyPlotTheme()
    {
        if(ImPlot::GetCurrentContext() == nullptr)
        {
            return;
        }
        const ThemeColors& colors = getThemeColors();
        ImPlotStyle& style = ImPlot::GetStyle();
        style.Colors[ImPlotCol_FrameBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
        style.Colors[ImPlotCol_PlotBg] = toVec4(colors.BgCanvas);
        style.Colors[ImPlotCol_PlotBorder] = toVec4(colors.BorderSubtle);
        style.Colors[ImPlotCol_LegendBg] = toVec4(colors.BgPopup);
        style.Colors[ImPlotCol_LegendBorder] = toVec4(colors.BorderStrong);
        style.Colors[ImPlotCol_LegendText] = toVec4(colors.TextPrimary);
        style.Colors[ImPlotCol_TitleText] = toVec4(colors.TextPrimary);
        style.Colors[ImPlotCol_InlayText] = toVec4(colors.TextSecondary);
        style.Colors[ImPlotCol_AxisText] = toVec4(colors.TextSecondary);
        style.Colors[ImPlotCol_AxisGrid] = toVec4(colors.PlotGrid);
        style.Colors[ImPlotCol_AxisTick] = toVec4(colors.BorderStrong);
        style.Colors[ImPlotCol_AxisBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
        style.Colors[ImPlotCol_AxisBgHovered] = toVec4(colors.BgHover);
        style.Colors[ImPlotCol_AxisBgActive] = toVec4(colors.BgPressed);
        style.Colors[ImPlotCol_Selection] = toVec4(withAlpha(colors.Accent, 64));
        style.Colors[ImPlotCol_Crosshairs] = toVec4(colors.TextSecondary);
        //pixels at every UI scale (the text of the axes grows with the scale; the plot keeps its area)
        style.PlotPadding = ImVec2(8.0f, 8.0f);
        style.LabelPadding = ImVec2(4.0f, 4.0f);
        style.MajorGridSize = ImVec2(1.0f, 1.0f);
        style.MinorAlpha = 0.25f;
        style.PlotBorderSize = 1.0f;
        //the curves' colours in the theme's order; added once per context
        ImPlotColormap colormap = ImPlot::GetColormapIndex(PlotColormapName);
        if(colormap < 0)
        {
            colormap = ImPlot::AddColormap(PlotColormapName, colors.Plot.data(), static_cast<int32_t>(colors.Plot.size()));
        }
        style.Colormap = colormap;
    }

    const NodeColors& getNodeColors()
    {
        static const NodeColors nodeColors = []()
        {
            const ThemeColors& colors = getThemeColors();
            NodeColors made = {};
            made.Canvas = colors.BgCanvas;
            made.Grid = colors.BorderSubtle;
            made.Body = colors.BgNode;
            made.Header = colors.BgNodeHeader;
            made.Border = colors.BorderStrong;
            made.Selected = colors.Accent;
            made.Error = colors.StatusError;
            made.Title = colors.TextPrimary;
            made.Detail = colors.TextSecondary;
            made.LinkPhysical = colors.LinkPhysical;
            made.LinkSignal = colors.LinkSignal;
            made.LinkBinding = colors.LinkBinding;
            made.LinkFault = colors.LinkFault;
            made.Pin = colors.LinkPhysical;
            made.PointPin = colors.KindBody;
            made.FieldPin = colors.KindParameter;
            made.EmptyPin = colors.TextDisabled;
            made.Value = colors.KindDriver;
            made.Symbol = colors.TextPrimary;
            made.Screen = colors.BgCanvas;
            made.Handle = colors.BgButton;
            made.HandleMark = colors.TextSecondary;
            made.DropRow = withAlpha(colors.Accent, 50);
            return made;
        }();
        return nodeColors;
    }

    ImU32 getKindColor(Kind kind)
    {
        const ThemeColors& colors = getThemeColors();
        switch(kind)
        {
        case Kind::GROUND:
            return colors.KindGround;
        case Kind::BODY:
            return colors.KindBody;
        case Kind::JOINT:
            return colors.KindJoint;
        case Kind::FORCE:
            return colors.KindForce;
        case Kind::DRIVER:
            return colors.KindDriver;
        case Kind::SENSOR:
            return colors.KindSensor;
        case Kind::BLOCK:
            return colors.KindBlock;
        case Kind::PARAMETER:
            return colors.KindParameter;
        case Kind::SCRIPT:
            return colors.KindScript;
        case Kind::GROUP:
            return colors.KindGroup;
        case Kind::SCENE:
            break;
        }
        return colors.KindScene;
    }

    Kind getComponentKind(std::string_view component, bool ground)
    {
        if(component == "Body")
        {
            return ground ? Kind::GROUND : Kind::BODY;
        }
        if(component == "Joint")
        {
            return Kind::JOINT;
        }
        if(component == "SpringDamper" || component == "Force")
        {
            return Kind::FORCE;
        }
        if(component == "Driver")
        {
            return Kind::DRIVER;
        }
        if(component == "PointOfInterest")
        {
            return Kind::SENSOR;
        }
        if(component == "Block")
        {
            return Kind::BLOCK;
        }
        if(component == "Script")
        {
            return Kind::SCRIPT;
        }
        return Kind::SCENE;
    }

    ImU32 getKindColor(std::string_view component)
    {
        return getKindColor(getComponentKind(component));
    }
}
