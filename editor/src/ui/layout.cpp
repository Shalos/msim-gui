#include "layout.h"

#include <algorithm>
#include <cmath>
#include <string>

#include <imgui.h>

#include "mse/app/theme.h"

namespace mse::editor::ui
{
    namespace
    {
        // The toolbar being drawn: one at a time (toolbars are not nested).
        struct ToolbarState
        {
            bool Active = false;
            bool First = true;
            ToolbarStyle Style = ToolbarStyle::PANEL;
            std::string Name;
        };
        ToolbarState Current;

        // Transparency of the floating toolbar's background over the picture.
        constexpr uint32_t FloatingAlpha = 235;
    }

    void beginToolbar(UiContext& context, std::string_view name, ToolbarStyle style)
    {
        (void)context;
        const ThemeSizes sizes = getScaledThemeSizes(getThemeScale());
        Current.Active = true;
        Current.First = true;
        Current.Style = style;
        Current.Name = std::string(name);
        if(style == ToolbarStyle::FLOATING)
        {
            const ThemeColors& colors = getThemeColors();
            ImGui::PushStyleColor(ImGuiCol_ChildBg, (colors.BgPopup & ~IM_COL32_A_MASK) | (FloatingAlpha << IM_COL32_A_SHIFT));
            ImGui::PushStyleColor(ImGuiCol_Border, colors.BorderStrong);
            ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, sizes.RadiusMedium);
            ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 1.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(sizes.Space1, sizes.Space1));
            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(sizes.Space1 * 0.5f, sizes.Space1));
            const std::string id = "##" + Current.Name;
            ImGui::BeginChild(id.c_str(), ImVec2(0.0f, 0.0f), ImGuiChildFlags_AutoResizeX | ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysAutoResize | ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
            ImGui::PopStyleVar(2);
            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(sizes.Space1 * 0.5f, sizes.Space1));
        }
        else
        {
            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(style == ToolbarStyle::MAIN ? sizes.Space1 : sizes.Space1 * 0.5f, ImGui::GetStyle().ItemSpacing.y));
        }
    }

    void toolbarSeparator(UiContext& context)
    {
        const ThemeSizes sizes = getScaledThemeSizes(getThemeScale());
        const float width = sizes.Space2 + 1.0f;
        placeWidget(context, width);
        const float height = Current.Style == ToolbarStyle::MAIN ? sizes.ToolbarButton : sizes.PanelButton;
        const ImVec2 at = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(width, height));
        const float x = static_cast<float>(static_cast<int32_t>(at.x + 0.5f * width));
        ImGui::GetWindowDrawList()->AddLine(ImVec2(x, at.y + 0.2f * height), ImVec2(x, at.y + 0.8f * height), getThemeColors().BorderStrong, 1.0f);
    }

    void toolbarSpacer(UiContext& context, float restWidth)
    {
        (void)context;
        const float right = (ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x);
        const float lineX = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x + ImGui::GetStyle().ItemSpacing.x;
        const float target = right - restWidth;
        if(target > lineX)
        {
            ImGui::SameLine(target);
            //the next widget is placed here, not after the last one
            Current.First = true;
        }
    }

    void endToolbar(UiContext& context)
    {
        if(!Current.Active)
        {
            return;
        }
        ImGui::PopStyleVar();
        if(Current.Style == ToolbarStyle::FLOATING)
        {
            const ImVec2 position = ImGui::GetWindowPos();
            const ImVec2 size = ImGui::GetWindowSize();
            ImGui::EndChild();
            ImGui::PopStyleVar(2);
            ImGui::PopStyleColor(2);
            context.ItemRect(Current.Name, position, ImVec2(position.x + size.x, position.y + size.y), true, true);
        }
        Current.Active = false;
    }

    void placeWidget(UiContext& context, float width)
    {
        if(Current.Active)
        {
            if(!Current.First)
            {
                if(Current.Style == ToolbarStyle::PANEL)
                {
                    context.NextOnRow();
                }
                else
                {
                    ImGui::SameLine();
                }
            }
            Current.First = false;
        }
        context.PlaceOnRow(width);
    }

    float getBarContentHeight(float buttonSide)
    {
        return std::max(buttonSide, ImGui::GetFrameHeight());
    }

    float getToolbarBarHeight()
    {
        const ThemeSizes sizes = getScaledThemeSizes(getThemeScale());
        return std::max(sizes.ToolbarHeight, std::ceil(getBarContentHeight(sizes.ToolbarButton) + 2.0f * sizes.Space1));
    }

    float getStatusBarHeight()
    {
        const ThemeSizes sizes = getScaledThemeSizes(getThemeScale());
        //the bar's small text, as the bar draws it, with a line's spacing
        const float text = ImGui::GetStyle().FontSizeBase * sizes.FontSmall / sizes.FontBody * getThemeScale() * 1.2f;
        return std::max(sizes.StatusBarHeight, std::ceil(text + 2.0f * sizes.Space1));
    }

    float getTransportHeight()
    {
        const ThemeSizes sizes = getScaledThemeSizes(getThemeScale());
        return std::max(sizes.TransportHeight, std::ceil(getBarContentHeight(sizes.PanelButton) + 2.0f * sizes.Space1));
    }

    bool isInToolbar()
    {
        return Current.Active;
    }

    ToolbarStyle getToolbarStyle()
    {
        return Current.Style;
    }
}
