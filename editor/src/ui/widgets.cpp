#include "widgets.h"

#include <algorithm>
#include <cmath>
#include <string>

#include <imgui_internal.h>

#include "layout.h"
#include "theme.h"

#include "mse/app/theme.h"
#include "mse/app/uifont.h"

namespace mse::editor::ui
{
    namespace
    {
        // Height of a chip and of a toggle chip, as a part of the frame's height; the switch's track.
        constexpr float ChipHeightFraction = 0.86f;
        constexpr float SwitchWidth = 26.0f;
        constexpr float SwitchHeight = 14.0f;
        // Room between a label and what follows it in a row, and the empty state's icon.
        constexpr float EmptyIconSize = 48.0f;

        ThemeSizes sizes()
        {
            return getScaledThemeSizes(getThemeScale());
        }

        ImFont* iconFont()
        {
            return ImGui::GetIO().FontDefault != nullptr ? ImGui::GetIO().FontDefault : ImGui::GetFont();
        }

        std::string idOf(std::string_view name)
        {
            return "##" + std::string(name);
        }

        // The tooltip of a widget: the action, the shortcut after it, why it cannot be used; also recorded as the
        // item "<name>/tooltip" while it shows.
        void tooltip(UiContext& context, std::string_view name, std::string_view action, std::string_view shortcut, std::string_view reason, bool enabled)
        {
            if(action.empty() || !ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort | ImGuiHoveredFlags_AllowWhenDisabled))
            {
                return;
            }
            const ThemeColors& colors = getThemeColors();
            std::string text(action);
            if(!shortcut.empty())
            {
                text += "  " + std::string(shortcut);
            }
            if(!enabled && !reason.empty())
            {
                text += "\n" + std::string(reason);
            }
            if(ImGui::BeginTooltip())
            {
                ImGui::TextUnformatted(action.data(), action.data() + action.size());
                if(!shortcut.empty())
                {
                    ImGui::SameLine();
                    ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                    ImGui::TextUnformatted(shortcut.data(), shortcut.data() + shortcut.size());
                    ImGui::PopStyleColor();
                }
                if(!enabled && !reason.empty())
                {
                    ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                    ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.0f);
                    ImGui::TextUnformatted(reason.data(), reason.data() + reason.size());
                    ImGui::PopTextWrapPos();
                    ImGui::PopStyleColor();
                }
                const ImVec2 position = ImGui::GetWindowPos();
                const ImVec2 size = ImGui::GetWindowSize();
                context.ItemRect(std::string(name) + "/tooltip", position, ImVec2(position.x + size.x, position.y + size.y), true, true, text);
                ImGui::EndTooltip();
            }
        }

        // A tooltip whose text wraps at `ems` times the font's size (the wrap is set inside the tooltip's window).
        void wrappedTooltip(std::string_view text, float ems)
        {
            if(ImGui::BeginTooltip())
            {
                ImGui::PushTextWrapPos(ImGui::GetFontSize() * ems);
                ImGui::TextUnformatted(text.data(), text.data() + text.size());
                ImGui::PopTextWrapPos();
                ImGui::EndTooltip();
            }
        }

        // A square button with an icon; `itemText` is what the item says.
        bool squareButton(UiContext& context, std::string_view name, Icon icon, std::string_view itemText, std::string_view action, std::string_view shortcut, bool enabled, bool active, bool primary, ButtonSize size, std::string_view reason)
        {
            const ThemeSizes scaled = sizes();
            const ThemeColors& colors = getThemeColors();
            const float side = getButtonSide(size);
            placeWidget(context, side);
            const std::string id = idOf(name);
            ImGui::BeginDisabled(!enabled);
            const bool pressed = ImGui::InvisibleButton(id.c_str(), ImVec2(side, side));
            ImGui::EndDisabled();
            const bool hovered = enabled && ImGui::IsItemHovered();
            const bool held = enabled && ImGui::IsItemActive();
            const ImVec2 min = ImGui::GetItemRectMin();
            const ImVec2 max = ImGui::GetItemRectMax();
            context.Item(name, itemText, enabled);
            ImDrawList* draw = ImGui::GetWindowDrawList();
            ImU32 background = 0;
            ImU32 foreground = enabled ? colors.TextPrimary : colors.TextDisabled;
            if(primary && enabled)
            {
                background = held ? colors.AccentPressed : (hovered ? colors.AccentHover : colors.Accent);
                foreground = colors.TextOnAccent;
            }
            else if(enabled)
            {
                if(active)
                {
                    background = colors.AccentSubtle;
                    foreground = colors.TextAccent;
                }
                if(held)
                {
                    background = colors.BgButtonActive;
                }
                else if(hovered)
                {
                    background = active ? colors.AccentSubtle : colors.BgButtonHover;
                }
            }
            if(background != 0)
            {
                draw->AddRectFilled(min, max, background, scaled.RadiusSmall);
            }
            drawIcon(draw, icon, min, max, size == ButtonSize::TOOLBAR ? scaled.Icon : scaled.IconSmall + 1.0f * getThemeScale(), foreground);
            tooltip(context, name, action, shortcut, reason, enabled);
            return pressed && enabled;
        }

        // The width of a segment.
        float segmentWidth(const Segment& segment, ButtonSize size)
        {
            const ThemeSizes scaled = sizes();
            const float side = getButtonSide(size);
            if(segment.Label.empty())
            {
                return side;
            }
            const float text = ImGui::CalcTextSize(segment.Label.data(), segment.Label.data() + segment.Label.size()).x;
            return text + 2.0f * scaled.Space2 + (segment.Glyph != Icon::NONE ? scaled.IconSmall + scaled.Space1 : 0.0f);
        }

        void chipColors(ChipKind kind, ImU32& background, ImU32& text)
        {
            const ThemeColors& colors = getThemeColors();
            switch(kind)
            {
            case ChipKind::OK:
                background = colors.ChipOkBg;
                text = colors.ChipOkText;
                return;
            case ChipKind::RUN:
                background = colors.ChipRunBg;
                text = colors.ChipRunText;
                return;
            case ChipKind::WARNING:
                background = colors.ChipWarnBg;
                text = colors.ChipWarnText;
                return;
            case ChipKind::ERROR:
                background = colors.ChipErrorBg;
                text = colors.ChipErrorText;
                return;
            case ChipKind::NEUTRAL:
                break;
            }
            background = colors.BgButton;
            text = colors.TextSecondary;
        }
    }

    void sameRow(UiContext& context)
    {
        context.NextOnRow();
    }

    float getButtonSide(ButtonSize size)
    {
        const ThemeSizes scaled = sizes();
        return size == ButtonSize::TOOLBAR ? scaled.ToolbarButton : scaled.PanelButton;
    }

    void drawIcon(ImDrawList* draw, Icon icon, const ImVec2& min, const ImVec2& max, float size, ImU32 color)
    {
        const std::string_view glyph = getIconGlyph(icon);
        if(glyph.empty())
        {
            return;
        }
        ImFont* font = iconFont();
        const ImVec2 extent = font->CalcTextSizeA(size, FLT_MAX, 0.0f, glyph.data(), glyph.data() + glyph.size());
        //whole pixels: the strokes stay crisp; the glyph's offset against the text (IconGlyphOffset) is taken back, so
        //the icon is in the middle of its box
        const float offset = IconGlyphOffset * size / DefaultUiFontSize;
        const ImVec2 at(std::floor(0.5f * (min.x + max.x - extent.x) + 0.5f), std::floor(0.5f * (min.y + max.y - extent.y) - offset + 0.5f));
        draw->AddText(font, size, at, color, glyph.data(), glyph.data() + glyph.size());
    }

    bool iconButton(UiContext& context, std::string_view name, Icon icon, std::string_view label, std::string_view tooltipText, std::string_view shortcut, bool enabled, bool active, ButtonSize size, std::string_view reason)
    {
        return squareButton(context, name, icon, label, tooltipText.empty() ? label : tooltipText, shortcut, enabled, active, false, size, reason);
    }

    bool primaryButton(UiContext& context, std::string_view name, Icon icon, std::string_view label, std::string_view tooltipText, std::string_view shortcut, bool enabled, std::string_view reason)
    {
        return squareButton(context, name, icon, label, tooltipText.empty() ? label : tooltipText, shortcut, enabled, false, true, ButtonSize::TOOLBAR, reason);
    }

    bool menuAction(UiContext& context, std::string_view name, Icon icon, std::string_view label, std::string_view tooltipText, std::string_view shortcut, bool enabled, bool selected, std::string_view reason)
    {
        const std::string text(label);
        const std::string keys(shortcut);
        const bool chosen = context.MenuItem(name, text.c_str(), keys.empty() ? nullptr : keys.c_str(), selected, enabled, getIconGlyphText(icon));
        tooltip(context, name, tooltipText.empty() ? label : tooltipText, shortcut, reason, enabled);
        return chosen && enabled;
    }

    bool button(UiContext& context, std::string_view name, std::string_view label, Icon icon, bool enabled, bool primary, std::string_view tooltipText)
    {
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        const ImGuiStyle& style = ImGui::GetStyle();
        const float text = ImGui::CalcTextSize(label.data(), label.data() + label.size()).x;
        const float iconWidth = icon != Icon::NONE ? scaled.IconSmall + scaled.Space1 : 0.0f;
        const ImVec2 size(text + iconWidth + 2.0f * style.FramePadding.x, ImGui::GetFrameHeight());
        placeWidget(context, size.x);
        const std::string id = idOf(name);
        ImGui::BeginDisabled(!enabled);
        const bool pressed = ImGui::InvisibleButton(id.c_str(), size);
        ImGui::EndDisabled();
        const bool hovered = enabled && ImGui::IsItemHovered();
        const bool held = enabled && ImGui::IsItemActive();
        const ImVec2 min = ImGui::GetItemRectMin();
        const ImVec2 max = ImGui::GetItemRectMax();
        context.Item(name, label, enabled);
        ImDrawList* draw = ImGui::GetWindowDrawList();
        ImU32 background = held ? colors.BgButtonActive : (hovered ? colors.BgButtonHover : colors.BgButton);
        ImU32 foreground = colors.TextPrimary;
        if(primary)
        {
            background = held ? colors.AccentPressed : (hovered ? colors.AccentHover : colors.Accent);
            foreground = colors.TextOnAccent;
        }
        if(!enabled)
        {
            //a disabled button draws no background: its text keeps its contrast on the panel
            background = 0;
            foreground = colors.TextDisabled;
        }
        if(background != 0)
        {
            draw->AddRectFilled(min, max, background, scaled.RadiusSmall);
        }
        else
        {
            draw->AddRect(min, max, colors.BorderSubtle, scaled.RadiusSmall);
        }
        float x = min.x + style.FramePadding.x;
        if(icon != Icon::NONE)
        {
            drawIcon(draw, icon, ImVec2(x, min.y), ImVec2(x + scaled.IconSmall, max.y), scaled.IconSmall, foreground);
            x += iconWidth;
        }
        draw->AddText(ImVec2(x, min.y + style.FramePadding.y), foreground, label.data(), label.data() + label.size());
        tooltip(context, name, tooltipText, {}, {}, enabled);
        return pressed && enabled;
    }

    bool toggle(UiContext& context, std::string_view name, std::string_view label, bool& value, Icon icon, bool enabled, std::string_view shortcut, ButtonSize size)
    {
        if(icon != Icon::NONE)
        {
            if(squareButton(context, name, icon, value ? "true" : "false", label, shortcut, enabled, value, false, size, {}))
            {
                value = !value;
                return true;
            }
            return false;
        }
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        const float scale = getThemeScale();
        const ImGuiStyle& style = ImGui::GetStyle();
        const float text = ImGui::CalcTextSize(label.data(), label.data() + label.size()).x;
        const ImVec2 size2(SwitchWidth * scale + (text > 0.0f ? style.ItemInnerSpacing.x + text : 0.0f), ImGui::GetFrameHeight());
        placeWidget(context, size2.x);
        const std::string id = idOf(name);
        ImGui::BeginDisabled(!enabled);
        const bool pressed = ImGui::InvisibleButton(id.c_str(), size2);
        ImGui::EndDisabled();
        const bool hovered = enabled && ImGui::IsItemHovered();
        const ImVec2 min = ImGui::GetItemRectMin();
        const ImVec2 max = ImGui::GetItemRectMax();
        context.Item(name, value ? "true" : "false", enabled);
        ImDrawList* draw = ImGui::GetWindowDrawList();
        const float middle = 0.5f * (min.y + max.y);
        const ImVec2 trackMin(min.x, middle - 0.5f * SwitchHeight * scale);
        const ImVec2 trackMax(min.x + SwitchWidth * scale, middle + 0.5f * SwitchHeight * scale);
        const ImU32 track = !enabled ? colors.BgButton : (value ? colors.Accent : (hovered ? colors.BgButtonHover : colors.BgButtonActive));
        draw->AddRectFilled(trackMin, trackMax, track, 0.5f * SwitchHeight * scale);
        const float radius = 0.5f * SwitchHeight * scale - 2.0f * scale;
        const float knobX = value ? trackMax.x - radius - 2.0f * scale : trackMin.x + radius + 2.0f * scale;
        draw->AddCircleFilled(ImVec2(knobX, middle), radius, enabled ? colors.TextOnAccent : colors.TextDisabled);
        if(text > 0.0f)
        {
            draw->AddText(ImVec2(trackMax.x + style.ItemInnerSpacing.x, min.y + style.FramePadding.y), enabled ? colors.TextPrimary : colors.TextDisabled, label.data(), label.data() + label.size());
        }
        (void)scaled;
        if(pressed && enabled)
        {
            value = !value;
            return true;
        }
        return false;
    }

    bool coloredIconToggle(UiContext& context, std::string_view name, Icon icon, std::string_view tooltipText, bool& value, ImU32 activeBg, ImU32 activeFg, ImU32 inactiveBg, ImU32 inactiveFg, bool enabled, std::string_view shortcut, ButtonSize size)
    {
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        const float side = getButtonSide(size);
        placeWidget(context, side);
        const std::string id = idOf(name);
        ImGui::BeginDisabled(!enabled);
        const bool pressed = ImGui::InvisibleButton(id.c_str(), ImVec2(side, side));
        ImGui::EndDisabled();
        const bool hovered = enabled && ImGui::IsItemHovered();
        const bool held = enabled && ImGui::IsItemActive();
        const ImVec2 min = ImGui::GetItemRectMin();
        const ImVec2 max = ImGui::GetItemRectMax();
        context.Item(name, value ? "true" : "false", enabled);
        ImDrawList* draw = ImGui::GetWindowDrawList();
        ImU32 background = value ? activeBg : inactiveBg;
        ImU32 foreground = !enabled ? colors.TextDisabled : (value ? activeFg : (inactiveFg != 0 ? inactiveFg : colors.TextSecondary));
        if(enabled)
        {
            if(held)
            {
                background = colors.BgButtonActive;
            }
            else if(hovered && background == 0)
            {
                background = colors.BgButtonHover;
            }
        }
        if(background != 0)
        {
            draw->AddRectFilled(min, max, background, scaled.RadiusSmall);
        }
        drawIcon(draw, icon, min, max, size == ButtonSize::TOOLBAR ? scaled.Icon : scaled.IconSmall + 1.0f * getThemeScale(), foreground);
        tooltip(context, name, tooltipText, shortcut, {}, enabled);
        if(pressed && enabled)
        {
            value = !value;
            return true;
        }
        return false;
    }

    bool toggleChip(UiContext& context, std::string_view name, std::string_view label, bool& value, bool enabled)
    {
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        const float text = ImGui::CalcTextSize(label.data(), label.data() + label.size()).x;
        const ImVec2 size(text + 2.0f * scaled.Space2, ImGui::GetFrameHeight() * ChipHeightFraction);
        placeWidget(context, size.x);
        const std::string id = idOf(name);
        ImGui::BeginDisabled(!enabled);
        const bool pressed = ImGui::InvisibleButton(id.c_str(), size);
        ImGui::EndDisabled();
        const bool hovered = enabled && ImGui::IsItemHovered();
        const ImVec2 min = ImGui::GetItemRectMin();
        const ImVec2 max = ImGui::GetItemRectMax();
        context.Item(name, value ? "true" : "false", enabled);
        ImDrawList* draw = ImGui::GetWindowDrawList();
        const ImU32 background = value ? colors.AccentSubtle : (hovered ? colors.BgButtonHover : colors.BgButton);
        const ImU32 foreground = !enabled ? colors.TextDisabled : (value ? colors.TextAccent : colors.TextSecondary);
        draw->AddRectFilled(min, max, background, 0.5f * size.y);
        const float textHeight = ImGui::GetTextLineHeight();
        draw->AddText(ImVec2(min.x + scaled.Space2, std::floor(0.5f * (min.y + max.y - textHeight))), foreground, label.data(), label.data() + label.size());
        tooltip(context, name, label, {}, {}, enabled);
        if(pressed && enabled)
        {
            value = !value;
            return true;
        }
        return false;
    }

    float getSegmentedWidth(std::span<const Segment> segments, ButtonSize size)
    {
        float width = 0.0f;
        for(const Segment& segment : segments)
        {
            width += segmentWidth(segment, size);
        }
        return width + 4.0f * getThemeScale();
    }

    bool segmentedControl(UiContext& context, std::string_view name, std::span<const Segment> segments, uint32_t& selected, bool enabled, ButtonSize size)
    {
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        const float scale = getThemeScale();
        const float total = getSegmentedWidth(segments, size);
        const float height = size == ButtonSize::TOOLBAR ? getButtonSide(size) : std::max(getButtonSide(size), ImGui::GetFrameHeight());
        placeWidget(context, total);
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(origin, ImVec2(origin.x + total, origin.y + height), colors.BgField, scaled.RadiusSmall);
        bool changed = false;
        float x = origin.x + 2.0f * scale;
        ImGui::PushID(std::string(name).c_str());
        for(uint32_t i = 0; i < segments.size(); ++i)
        {
            const Segment& segment = segments[i];
            const float width = segmentWidth(segment, size);
            ImGui::SetCursorScreenPos(ImVec2(x, origin.y + 2.0f * scale));
            ImGui::PushID(static_cast<int32_t>(i));
            ImGui::BeginDisabled(!enabled);
            const bool pressed = ImGui::InvisibleButton("##segment", ImVec2(width, height - 4.0f * scale));
            ImGui::EndDisabled();
            ImGui::PopID();
            const bool hovered = enabled && ImGui::IsItemHovered();
            const ImVec2 min = ImGui::GetItemRectMin();
            const ImVec2 max = ImGui::GetItemRectMax();
            const std::string_view words = segment.Label.empty() ? segment.Tooltip : segment.Label;
            context.Item(segment.Item, words, enabled);
            const bool isSelected = i == selected;
            if(isSelected || hovered)
            {
                draw->AddRectFilled(min, max, isSelected ? colors.AccentSubtle : colors.BgButtonHover, scaled.RadiusSmall);
            }
            const ImU32 foreground = !enabled ? colors.TextDisabled : (isSelected ? colors.TextAccent : colors.TextPrimary);
            float left = min.x + (segment.Label.empty() ? 0.0f : scaled.Space2);
            if(segment.Glyph != Icon::NONE)
            {
                const float iconRight = segment.Label.empty() ? max.x : left + scaled.IconSmall;
                drawIcon(draw, segment.Glyph, ImVec2(left, min.y), ImVec2(iconRight, max.y), scaled.IconSmall, foreground);
                left = iconRight + scaled.Space1;
            }
            if(!segment.Label.empty())
            {
                draw->AddText(ImVec2(left, std::floor(0.5f * (min.y + max.y - ImGui::GetTextLineHeight()))), foreground, segment.Label.data(), segment.Label.data() + segment.Label.size());
            }
            tooltip(context, segment.Item, segment.Tooltip.empty() ? segment.Label : segment.Tooltip, {}, {}, enabled);
            if(pressed && enabled && !isSelected)
            {
                selected = i;
                changed = true;
            }
            x += width;
        }
        ImGui::PopID();
        //the control as a whole: one item, its text the choice
        ImGui::SetCursorScreenPos(origin);
        ImGui::Dummy(ImVec2(total, height));
        std::string_view current;
        if(selected < segments.size())
        {
            current = segments[selected].Label;
            if(current.empty())
            {
                const std::string_view item = segments[selected].Item;
                current = item.substr(item.rfind('/') == std::string_view::npos ? 0 : item.rfind('/') + 1);
            }
        }
        context.Item(name, current, enabled);
        return changed;
    }

    bool numberField(UiContext& context, std::string_view name, const std::string& current, std::string& committed, std::string_view unit, float width, bool enabled)
    {
        const ThemeColors& colors = getThemeColors();
        const float scaledWidth = width * getThemeScale();
        placeWidget(context, scaledWidth);
        const std::string id = idOf(name);
        //the row was placed: the field must not place itself again
        const bool changed = context.TextField(name, id.c_str(), current, committed, scaledWidth, enabled);
        if(!unit.empty())
        {
            const std::string shown = formatUnit(unit);
            const ImVec2 min = ImGui::GetItemRectMin();
            const ImVec2 max = ImGui::GetItemRectMax();
            const float text = ImGui::CalcTextSize(shown.c_str()).x;
            ImGui::GetWindowDrawList()->AddText(ImVec2(max.x - text - ImGui::GetStyle().FramePadding.x, min.y + ImGui::GetStyle().FramePadding.y), colors.TextSecondary, shown.c_str());
        }
        return changed;
    }

    bool searchField(UiContext& context, std::string_view name, std::string& text, std::string_view placeholder, float width)
    {
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        const ImGuiStyle& style = ImGui::GetStyle();
        const float clear = text.empty() ? 0.0f : getButtonSide(ButtonSize::PANEL) + style.ItemSpacing.x;
        const float minimum = 80.0f * getThemeScale();
        float fieldWidth = 0.0f;
        if(width > 0.0f)
        {
            fieldWidth = std::max(width * getThemeScale(), minimum);
            placeWidget(context, fieldWidth + clear);
        }
        else
        {
            //placed with its least width first (beside the item before it when that fits), then it fills the rest
            placeWidget(context, minimum + clear);
            fieldWidth = std::max(ImGui::GetContentRegionAvail().x - clear, minimum);
        }
        const std::string id = idOf(name);
        //room for the search icon at the left: the frame's padding
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(style.FramePadding.x + scaled.IconSmall + scaled.Space1, style.FramePadding.y));
        std::string committed;
        const bool entered = context.TextField(name, id.c_str(), text, committed, fieldWidth);
        ImGui::PopStyleVar();
        const ImVec2 min = ImGui::GetItemRectMin();
        const ImVec2 max = ImGui::GetItemRectMax();
        ImDrawList* draw = ImGui::GetWindowDrawList();
        drawIcon(draw, Icon::SEARCH, ImVec2(min.x + style.FramePadding.x, min.y), ImVec2(min.x + style.FramePadding.x + scaled.IconSmall, max.y), scaled.IconSmall, colors.TextSecondary);
        std::string now = text;
        if(entered)
        {
            now = committed;
        }
        const char* live = context.GetLiveText(name);
        if(live != nullptr)
        {
            now = live;
        }
        if(now.empty() && live == nullptr && !placeholder.empty())
        {
            draw->AddText(ImVec2(min.x + style.FramePadding.x + scaled.IconSmall + scaled.Space1, min.y + style.FramePadding.y), colors.TextDisabled, placeholder.data(), placeholder.data() + placeholder.size());
        }
        if(!text.empty())
        {
            ImGui::SameLine();
            if(iconButton(context, std::string(name) + "/clear", Icon::CLOSE, "Clear", {}, {}, true, false, ButtonSize::PANEL))
            {
                now.clear();
            }
        }
        const bool changed = now != text;
        text = now;
        return changed;
    }

    float getChipWidth(Icon icon, std::string_view label)
    {
        const ThemeSizes scaled = sizes();
        const float text = ImGui::CalcTextSize(label.data(), label.data() + label.size()).x;
        const float mark = icon != Icon::NONE ? scaled.IconSmall : 8.0f * getThemeScale();
        return scaled.Space2 + mark + scaled.Space1 + 2.0f + text + scaled.Space3;
    }

    bool statusChip(UiContext& context, std::string_view name, ChipKind kind, Icon icon, std::string_view label, std::string_view text, std::string_view tooltipText)
    {
        const ThemeSizes scaled = sizes();
        const float height = ImGui::GetFrameHeight() * ChipHeightFraction;
        const float width = getChipWidth(icon, label);
        placeWidget(context, width);
        const std::string id = idOf(name);
        //in a row of taller buttons the chip stands in the middle of the line
        const float line = isInToolbar() && getToolbarStyle() == ToolbarStyle::MAIN ? getButtonSide(ButtonSize::TOOLBAR) : height;
        const ImVec2 cursor = ImGui::GetCursorScreenPos();
        ImGui::SetCursorScreenPos(ImVec2(cursor.x, cursor.y + std::floor(0.5f * (line - height))));
        const bool pressed = ImGui::InvisibleButton(id.c_str(), ImVec2(width, height));
        const ImVec2 min = ImGui::GetItemRectMin();
        const ImVec2 max = ImGui::GetItemRectMax();
        context.Item(name, text.empty() ? label : text, true);
        //what the chip says and how, for tests and agents: its label and its kind
        const char* kindNames[5] = {"ok", "run", "warning", "error", "neutral"};
        context.ItemRect(std::string(name) + "/label", min, max, true, true, label);
        context.ItemRect(std::string(name) + "/kind", min, max, true, true, kindNames[static_cast<uint32_t>(kind)]);
        ImU32 background = 0;
        ImU32 foreground = 0;
        chipColors(kind, background, foreground);
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(min, max, background, 0.5f * height);
        float x = min.x + scaled.Space2;
        const float middle = 0.5f * (min.y + max.y);
        if(icon != Icon::NONE)
        {
            drawIcon(draw, icon, ImVec2(x, min.y), ImVec2(x + scaled.IconSmall, max.y), scaled.IconSmall, foreground);
            x += scaled.IconSmall + scaled.Space1;
        }
        else
        {
            const float radius = 3.5f * getThemeScale();
            draw->AddCircleFilled(ImVec2(x + radius, middle), radius, foreground);
            x += 8.0f * getThemeScale() + scaled.Space1;
        }
        draw->AddText(ImVec2(x, std::floor(middle - 0.5f * ImGui::GetTextLineHeight())), foreground, label.data(), label.data() + label.size());
        tooltip(context, name, tooltipText, {}, {}, true);
        return pressed;
    }

    void statusText(UiContext& context, std::string_view name, ChipKind kind, std::string_view label, std::string_view text, float maxWidth, std::string_view tooltipText)
    {
        const ThemeColors& colors = getThemeColors();
        ImU32 color = colors.TextSecondary;
        if(kind == ChipKind::OK)
        {
            color = colors.StatusSuccess;
        }
        else if(kind == ChipKind::WARNING)
        {
            color = colors.StatusWarning;
        }
        else if(kind == ChipKind::ERROR)
        {
            color = colors.StatusError;
        }
        const float full = ImGui::CalcTextSize(label.data(), label.data() + label.size()).x;
        const float width = maxWidth > 0.0f ? std::min(full, maxWidth) : full;
        placeWidget(context, width);
        const ImVec2 min = ImGui::GetCursorScreenPos();
        const ImVec2 max(min.x + width, min.y + ImGui::GetTextLineHeight());
        ImGui::Dummy(ImVec2(width, ImGui::GetTextLineHeight()));
        context.Item(name, text.empty() ? label : text, true);
        ImDrawList* draw = ImGui::GetWindowDrawList();
        if(width < full)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, color);
            ImGui::RenderTextEllipsis(draw, min, ImVec2(max.x, max.y + 1.0f), max.x, label.data(), label.data() + label.size(), nullptr);
            ImGui::PopStyleColor();
        }
        else
        {
            draw->AddText(min, color, label.data(), label.data() + label.size());
        }
        const std::string_view hint = !tooltipText.empty() ? tooltipText : (width < full ? label : std::string_view());
        if(!hint.empty() && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
        {
            wrappedTooltip(hint, 40.0f);
        }
    }

    bool emptyState(UiContext& context, std::string_view name, Icon icon, std::string_view text, std::string_view action)
    {
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        const float scale = getThemeScale();
        const ImVec2 available = ImGui::GetContentRegionAvail();
        const float wrap = std::max(available.x - 2.0f * scaled.Space4, 80.0f * scale);
        const ImVec2 textSize = ImGui::CalcTextSize(text.data(), text.data() + text.size(), false, wrap);
        const float iconSide = EmptyIconSize * scale;
        const float actionHeight = action.empty() ? 0.0f : ImGui::GetFrameHeight() + scaled.Space3;
        const float total = iconSide + scaled.Space3 + textSize.y + actionHeight;
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        const float top = origin.y + std::max(0.0f, 0.5f * (available.y - total));
        ImDrawList* draw = ImGui::GetWindowDrawList();
        const float centre = origin.x + 0.5f * available.x;
        drawIcon(draw, icon, ImVec2(centre - 0.5f * iconSide, top), ImVec2(centre + 0.5f * iconSide, top + iconSide), iconSide, colors.TextDisabled);
        const ImVec2 textAt(std::floor(centre - 0.5f * textSize.x), top + iconSide + scaled.Space3);
        ImGui::SetCursorScreenPos(textAt);
        ImGui::PushTextWrapPos(textAt.x - ImGui::GetWindowPos().x + wrap);
        ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
        ImGui::TextUnformatted(text.data(), text.data() + text.size());
        ImGui::PopStyleColor();
        ImGui::PopTextWrapPos();
        context.Item(name, text, true);
        bool clicked = false;
        if(!action.empty())
        {
            const float actionWidth = ImGui::CalcTextSize(action.data(), action.data() + action.size()).x + 2.0f * ImGui::GetStyle().FramePadding.x;
            ImGui::SetCursorScreenPos(ImVec2(std::floor(centre - 0.5f * actionWidth), ImGui::GetCursorScreenPos().y + scaled.Space2));
            clicked = button(context, std::string(name) + "/action", action);
        }
        return clicked;
    }

    SectionState sectionHeader(UiContext& context, std::string_view name, Icon icon, std::string_view title, bool defaultOpen, bool menu)
    {
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        const ImGuiID stateId = ImGui::GetID(std::string(name).c_str());
        ImGuiStorage* storage = ImGui::GetStateStorage();
        bool open = storage->GetBool(stateId, defaultOpen);
        const float height = scaled.RowHeight;
        const float width = std::max(ImGui::GetContentRegionAvail().x, 1.0f);
        const std::string id = idOf(name);
        ImGui::SetNextItemAllowOverlap();
        const bool pressed = ImGui::InvisibleButton(id.c_str(), ImVec2(width, height));
        const bool hovered = ImGui::IsItemHovered();
        const ImVec2 min = ImGui::GetItemRectMin();
        const ImVec2 max = ImGui::GetItemRectMax();
        context.Item(name, title, true);
        if(pressed)
        {
            open = !open;
            storage->SetBool(stateId, open);
        }
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(min, max, hovered ? colors.BgHover : colors.BgRaised);
        float x = min.x + scaled.Space1;
        drawIcon(draw, open ? Icon::CHEVRON_DOWN : Icon::CHEVRON_RIGHT, ImVec2(x, min.y), ImVec2(x + scaled.IconSmall, max.y), scaled.IconSmall, colors.TextSecondary);
        x += scaled.IconSmall + scaled.Space1;
        if(icon != Icon::NONE)
        {
            drawIcon(draw, icon, ImVec2(x, min.y), ImVec2(x + scaled.IconSmall, max.y), scaled.IconSmall, colors.TextSecondary);
            x += scaled.IconSmall + scaled.Space1;
        }
        ImFont* heading = getHeadingFont();
        ImFont* font = heading != nullptr ? heading : ImGui::GetFont();
        const float size = scaled.FontHeading;
        draw->AddText(font, size, ImVec2(x, std::floor(0.5f * (min.y + max.y - size))), colors.TextPrimary, title.data(), title.data() + title.size());
        //the menu button at the right end, over the header
        const std::string menuName = std::string(name) + "/menu";
        if(menu)
        {
            const float side = getButtonSide(ButtonSize::PANEL);
            ImGui::SetCursorScreenPos(ImVec2(max.x - side, min.y + 0.5f * (height - side)));
            if(iconButton(context, menuName, Icon::MORE, "More", {}, {}, true, false, ButtonSize::PANEL))
            {
                ImGui::OpenPopup(idOf(menuName).c_str());
            }
        }
        ImGui::SetCursorScreenPos(ImVec2(min.x, max.y + ImGui::GetStyle().ItemSpacing.y));
        ImGui::Dummy(ImVec2(0.0f, 0.0f));
        if(menu && ImGui::IsPopupOpen(idOf(menuName).c_str()))
        {
            return SectionState::MENU_OPEN;
        }
        return open ? SectionState::OPEN : SectionState::CLOSED;
    }

    bool beginSectionMenu(UiContext& context, std::string_view name)
    {
        (void)context;
        if(!ImGui::BeginPopup(idOf(std::string(name) + "/menu").c_str()))
        {
            return false;
        }
        closePopupOnEscape();
        return true;
    }

    void endSectionMenu()
    {
        ImGui::EndPopup();
    }

    bool beginPropertyRow(UiContext& context, std::string_view name, const PropertyRowDesc& desc)
    {
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        const float available = ImGui::GetContentRegionAvail().x;
        const float column = std::clamp(scaled.LabelColumnFraction * available, scaled.LabelColumnMin, scaled.LabelColumnMax);
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        const std::string label = std::string(name) + "/label";
        const std::string id = idOf(label);
        ImGui::InvisibleButton(id.c_str(), ImVec2(std::max(column - scaled.Space2, 1.0f), ImGui::GetFrameHeight()));
        const bool visible = ImGui::IsItemVisible();
        context.Item(label, desc.Label, desc.Enabled);
        const ImVec2 max = ImGui::GetItemRectMax();
        ImGui::PushStyleColor(ImGuiCol_Text, desc.Enabled ? colors.TextSecondary : colors.TextDisabled);
        ImGui::RenderTextEllipsis(ImGui::GetWindowDrawList(), ImVec2(origin.x, origin.y + ImGui::GetStyle().FramePadding.y), ImVec2(max.x, max.y), max.x, desc.Label.data(), desc.Label.data() + desc.Label.size(), nullptr);
        ImGui::PopStyleColor();
        if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
        {
            std::string text(desc.Doc);
            if(!desc.Range.empty())
            {
                text += (text.empty() ? "" : "\n") + std::string("Range: ") + std::string(desc.Range);
            }
            if(!desc.Key.empty())
            {
                text += (text.empty() ? "" : "\n") + std::string("Key: ") + std::string(desc.Key);
            }
            if(!text.empty() && ImGui::BeginTooltip())
            {
                //recorded while it shows, as every tooltip of the kit: "<name>/tooltip"
                ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.0f);
                ImGui::TextUnformatted(text.c_str());
                ImGui::PopTextWrapPos();
                const ImVec2 position = ImGui::GetWindowPos();
                const ImVec2 size = ImGui::GetWindowSize();
                context.ItemRect(std::string(name) + "/tooltip", position, ImVec2(position.x + size.x, position.y + size.y), true, true, text);
                ImGui::EndTooltip();
            }
        }
        ImGui::SameLine(origin.x - ImGui::GetWindowPos().x + column);
        const float reset = getButtonSide(ButtonSize::PANEL) + ImGui::GetStyle().ItemSpacing.x;
        ImGui::SetNextItemWidth(std::max(available - column - reset, 40.0f * getThemeScale()));
        return visible;
    }

    bool endPropertyRow(UiContext& context, std::string_view name, const PropertyRowDesc& desc)
    {
        const ThemeColors& colors = getThemeColors();
        if(!desc.Unit.empty() && desc.UnitOutside)
        {
            const std::string shown = formatUnit(desc.Unit);
            ImGui::SameLine();
            ImGui::AlignTextToFramePadding();
            ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
            ImGui::TextUnformatted(shown.c_str());
            ImGui::PopStyleColor();
            context.Item(std::string(name) + "/unit", shown, desc.Enabled);
        }
        else if(!desc.Unit.empty())
        {
            const std::string shown = formatUnit(desc.Unit);
            const ImVec2 min = ImGui::GetItemRectMin();
            const ImVec2 max = ImGui::GetItemRectMax();
            const float text = ImGui::CalcTextSize(shown.c_str()).x;
            const ImVec2 at(max.x - text - ImGui::GetStyle().FramePadding.x, min.y + ImGui::GetStyle().FramePadding.y);
            ImGui::GetWindowDrawList()->AddText(at, colors.TextSecondary, shown.c_str());
            context.ItemRect(std::string(name) + "/unit", at, ImVec2(at.x + text, at.y + ImGui::GetTextLineHeight()), ImGui::IsItemVisible(), desc.Enabled, shown);
        }
        if(!desc.Modified)
        {
            return false;
        }
        ImGui::SameLine();
        return iconButton(context, std::string(name) + "/reset", Icon::RESET_VALUE, "Reset to the default", {}, {}, desc.Enabled, false, ButtonSize::PANEL);
    }

    void propertyGroup(UiContext& context, std::string_view label)
    {
        (void)context;
        const ThemeSizes scaled = sizes();
        std::string upper(label);
        for(char& c : upper)
        {
            c = c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
        }
        const ImVec2 at = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(1.0f, scaled.FontSmall + scaled.Space1));
        ImGui::GetWindowDrawList()->AddText(ImGui::GetFont(), scaled.FontSmall, ImVec2(at.x, at.y + 0.5f * scaled.Space1), getThemeColors().TextSecondary, upper.c_str());
    }

    TreeRowResult treeRow(UiContext& context, std::string_view name, const TreeRowDesc& desc)
    {
        const ThemeSizes scaled = sizes();
        const ThemeColors& colors = getThemeColors();
        TreeRowResult result;
        const float height = scaled.RowHeight;
        const float width = std::max(ImGui::GetContentRegionAvail().x, 1.0f);
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        const std::string id = idOf(name);
        ImGui::SetNextItemAllowOverlap();
        const bool pressed = ImGui::InvisibleButton(id.c_str(), ImVec2(width, height), ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
        //the row is what the caller's drag and drop and hover ask about: kept, and made the last item again at the end
        const ImGuiLastItemData row = GImGui->LastItemData;
        const bool hovered = ImGui::IsItemHovered();
        // a click: the left button released on the row where it was pressed, without a drag in between (a drag moves
        // the row). Dear ImGui's button does not report a click with Ctrl held, which adds to a selection.
        const ImGuiIO& io = ImGui::GetIO();
        const ImVec2 travel = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
        const ImVec2 pressedAt = io.MouseClickedPos[ImGuiMouseButton_Left];
        const bool pressedHere = ImGui::IsMouseHoveringRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax()) && pressedAt.x >= ImGui::GetItemRectMin().x && pressedAt.x < ImGui::GetItemRectMax().x && pressedAt.y >= ImGui::GetItemRectMin().y && pressedAt.y < ImGui::GetItemRectMax().y;
        result.Clicked = (pressed && !ImGui::IsMouseReleased(ImGuiMouseButton_Right)) || (io.KeyCtrl && hovered && pressedHere && ImGui::IsMouseReleased(ImGuiMouseButton_Left) && travel.x == 0.0f && travel.y == 0.0f && !pressed);
        result.DoubleClicked = hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left);
        result.ContextMenu = hovered && ImGui::IsMouseReleased(ImGuiMouseButton_Right);
        if(result.ContextMenu)
        {
            result.Clicked = false;
        }
        result.DragStarted = ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left);
        const ImVec2 min = ImGui::GetItemRectMin();
        const ImVec2 max = ImGui::GetItemRectMax();
        const bool visible = ImGui::IsItemVisible();
        float x = min.x + static_cast<float>(desc.Depth) * scaled.Indent;
        context.ItemRect(name, ImVec2(std::min(x, max.x - 1.0f), min.y), max, visible, !desc.Inactive, desc.ItemText.empty() ? desc.Label : desc.ItemText);
        ImDrawList* draw = ImGui::GetWindowDrawList();
        if(desc.Selected)
        {
            draw->AddRectFilled(min, max, desc.Dimmed ? colors.BgPressed : colors.AccentSubtle, scaled.RadiusSmall);
            if(!desc.Dimmed)
            {
                draw->AddRectFilled(min, ImVec2(min.x + 2.0f * getThemeScale(), max.y), colors.Accent);
            }
        }
        else if(hovered)
        {
            draw->AddRectFilled(min, max, colors.BgHover, scaled.RadiusSmall);
        }
        if(desc.HasChildren)
        {
            ImGui::SetCursorScreenPos(ImVec2(x, min.y));
            const std::string toggleId = idOf(std::string(name) + "/toggle");
            if(ImGui::InvisibleButton(toggleId.c_str(), ImVec2(scaled.IconSmall + scaled.Space1, height)))
            {
                result.Toggled = true;
                result.Clicked = false;
            }
            context.Item(std::string(name) + "/toggle", desc.Open ? "open" : "closed", true);
            drawIcon(draw, desc.Open ? Icon::CHEVRON_DOWN : Icon::CHEVRON_RIGHT, ImVec2(x, min.y), ImVec2(x + scaled.IconSmall, max.y), scaled.IconSmall, colors.TextSecondary);
        }
        x += scaled.IconSmall + scaled.Space1;
        if(desc.Glyph != Icon::NONE)
        {
            drawIcon(draw, desc.Glyph, ImVec2(x, min.y), ImVec2(x + scaled.Icon, max.y), scaled.Icon, desc.IconColor != 0 ? desc.IconColor : colors.TextSecondary);
            x += scaled.Icon + scaled.Space2;
        }
        // the right end: the count, then the badges right to left
        ImFont* font = ImGui::GetFont();
        float right = max.x - scaled.Space2;
        const std::string count = !desc.CountText.empty() ? std::string(desc.CountText) : (desc.Count >= 0 ? std::to_string(desc.Count) : std::string());
        if(!count.empty())
        {
            const float countWidth = font->CalcTextSizeA(scaled.FontSmall, FLT_MAX, 0.0f, count.c_str()).x;
            right -= countWidth;
            draw->AddText(font, scaled.FontSmall, ImVec2(right, std::floor(0.5f * (min.y + max.y - scaled.FontSmall))), colors.TextSecondary, count.c_str());
            right -= scaled.Space2;
        }
        for(const Badge& badge : desc.Badges)
        {
            const ImVec2 badgeMin(right - scaled.IconSmall, min.y);
            const ImVec2 badgeMax(right, max.y);
            drawIcon(draw, badge.Glyph, badgeMin, badgeMax, scaled.IconSmall, badge.Color);
            if(!badge.Tooltip.empty() && ImGui::IsMouseHoveringRect(badgeMin, badgeMax) && hovered)
            {
                wrappedTooltip(badge.Tooltip, 30.0f);
            }
            right -= scaled.IconSmall + scaled.Space1;
        }
        // the label, then the detail, each cut where the row's room ends
        const ImU32 labelColor = desc.Inactive ? colors.TextDisabled : (desc.Folder || desc.Secondary ? colors.TextSecondary : colors.TextPrimary);
        const float textY = std::floor(0.5f * (min.y + max.y - ImGui::GetTextLineHeight()));
        const float limit = std::max(right - scaled.Space1, x);
        if(desc.Folder)
        {
            std::string upper(desc.Label);
            for(char& c : upper)
            {
                c = c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
            }
            draw->AddText(font, scaled.FontSmall, ImVec2(x, std::floor(0.5f * (min.y + max.y - scaled.FontSmall))), labelColor, upper.c_str());
            x += font->CalcTextSizeA(scaled.FontSmall, FLT_MAX, 0.0f, upper.c_str()).x;
        }
        else if(!desc.Label.empty())
        {
            const float labelWidth = ImGui::CalcTextSize(desc.Label.data(), desc.Label.data() + desc.Label.size()).x;
            ImGui::PushStyleColor(ImGuiCol_Text, labelColor);
            ImGui::RenderTextEllipsis(draw, ImVec2(x, textY), ImVec2(limit, max.y), limit, desc.Label.data(), desc.Label.data() + desc.Label.size(), nullptr);
            ImGui::PopStyleColor();
            x += std::min(labelWidth, limit - x);
        }
        if(!desc.Detail.empty() && x + scaled.Space2 < limit)
        {
            x += scaled.Space2;
            const std::string detail(desc.Detail);
            const float detailWidth = font->CalcTextSizeA(scaled.FontSmall, FLT_MAX, 0.0f, detail.c_str()).x;
            const float detailY = std::floor(0.5f * (min.y + max.y - scaled.FontSmall));
            if(x + detailWidth <= limit)
            {
                draw->AddText(font, scaled.FontSmall, ImVec2(x, detailY), colors.TextSecondary, detail.c_str());
            }
            else
            {
                //cut: the small font's text with an ellipsis (RenderTextEllipsis draws in the current font)
                ImGui::PushFont(font, scaled.FontSmall);
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                ImGui::RenderTextEllipsis(draw, ImVec2(x, detailY), ImVec2(limit, max.y), limit, detail.c_str(), detail.c_str() + detail.size(), nullptr);
                ImGui::PopStyleColor();
                ImGui::PopFont();
            }
        }
        ImGui::SetCursorScreenPos(ImVec2(origin.x, max.y));
        ImGui::Dummy(ImVec2(0.0f, 0.0f));
        GImGui->LastItemData = row;
        return result;
    }

    void closePopupOnEscape()
    {
        ImGuiContext& g = *GImGui;
        // this popup's level in the stack of open popups
        int32_t level = -1;
        for(int32_t i = 0; i < g.OpenPopupStack.Size; ++i)
        {
            level = g.OpenPopupStack[i].Window == g.CurrentWindow ? i : level;
        }
        // Escape closes the menu with its submenus: a submenu cannot be closed alone while the pointer rests on its
        // entry (Dear ImGui opens it again on hover)
        if(level >= 0 && ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            ImGui::ClosePopupToLevel(level, true);
        }
    }

    void separator(UiContext& context)
    {
        toolbarSeparator(context);
    }

    std::string formatUnit(std::string_view unit)
    {
        if(unit == "deg")
        {
            return "\xC2\xB0";
        }
        std::string text;
        for(uint64_t i = 0; i < unit.size(); ++i)
        {
            const char c = unit[i];
            if(c == '^' && i + 1 < unit.size() && (unit[i + 1] == '2' || unit[i + 1] == '3'))
            {
                text += unit[i + 1] == '2' ? "\xC2\xB2" : "\xC2\xB3";
                ++i;
            }
            else if(c == ' ' && i > 0 && i + 1 < unit.size() && unit[i - 1] != '/' && unit[i + 1] != '/')
            {
                //a product of units: a middle dot
                text += "\xC2\xB7";
            }
            else
            {
                text += c;
            }
        }
        return text;
    }
}
