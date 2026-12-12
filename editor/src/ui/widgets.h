#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>

#include <imgui.h>

#include "icons.h"
#include "uicontext.h"

// The editor's widgets (private to the editor library): icon buttons and toggles with tooltips, segmented controls,
// numeric and search fields, status chips, empty states, section headers, property rows and tree rows, drawn in the
// theme's colours and sizes (mse/app/theme.h) times the UI scale. Every widget records the items its name gives it
// (UiContext::Item) - the names the widgets it replaced recorded, so that injected input and agents find them as
// before: an icon button's text is its action in words ("Play"), never the glyph; a toggle's text is "true" or
// "false", as a checkbox's was. A widget with an icon only has a tooltip (action, shortcut, and why it is disabled),
// shown after the theme's short hover delay and recorded while shown as the item "<name>/tooltip".
// Rows wrap: a widget after sameRow(context) goes on the line of the one before if it fits and on a new line if not
// (UiContext::NextOnRow); inside a toolbar every widget after the first does so by itself.
namespace mse::editor::ui
{
    enum class ButtonSize : uint8_t
    {
        // 28 x 28 pixels at scale 1: the main toolbar
        TOOLBAR,
        // 24 x 24: panel toolbars, the viewport's floating toolbar, rows
        PANEL
    };

    enum class ChipKind : uint8_t
    {
        OK,
        RUN,
        WARNING,
        ERROR,
        NEUTRAL
    };

    // One choice of a segmented control: the item name of its segment (the name of the button it replaces), the label
    // (empty with an icon: the icon alone), the icon, and the tooltip (the label if empty).
    struct Segment
    {
        std::string_view Item;
        std::string_view Label;
        Icon Glyph = Icon::NONE;
        std::string_view Tooltip;
    };

    // A small mark at the right of a tree row: an icon in a colour, with a tooltip.
    struct Badge
    {
        Icon Glyph = Icon::NONE;
        ImU32 Color = 0;
        std::string_view Tooltip;
    };

    enum class SectionState : uint8_t
    {
        CLOSED,
        OPEN,
        // open, and its menu is open: the caller draws the menu's entries between beginSectionMenu and endSectionMenu
        MENU_OPEN
    };

    // What a property row shows: the label column (the field's display label), the unit suffix inside the value,
    // the tooltip's text (the field's documentation, its range and the file key), whether the value differs from
    // its default (then a reset button shows) and whether the field can be changed.
    struct PropertyRowDesc
    {
        std::string_view Label;
        std::string_view Doc;
        std::string_view Unit;
        std::string_view Key;
        std::string_view Range;
        bool Modified = false;
        bool Enabled = true;
        // the unit after the value's widgets instead of inside the last one (a vector's fields are narrow)
        bool UnitOutside = false;
    };

    struct TreeRowDesc
    {
        uint32_t Depth = 0;
        bool HasChildren = false;
        bool Open = false;
        // selected: accent.subtle behind with an accent bar at the left; Dimmed with it: the marker of a selection
        // that is not what Properties shows (bg.pressed, no bar)
        bool Selected = false;
        bool Dimmed = false;
        bool Inactive = false;
        bool Folder = false;
        // the label in the secondary colour (an alias row)
        bool Secondary = false;
        Icon Glyph = Icon::NONE;
        ImU32 IconColor = 0;
        std::string_view Label;
        std::string_view Detail;
        std::span<const Badge> Badges;
        // a folder's count; negative: none shown. CountText, if given, is shown instead ("3 / 12").
        int32_t Count = -1;
        std::string_view CountText;
        // the item's text, if not the label (a folder's "Bodies (4)")
        std::string_view ItemText;
    };

    struct TreeRowResult
    {
        bool Clicked = false;
        bool DoubleClicked = false;
        bool Toggled = false;
        bool ContextMenu = false;
        bool DragStarted = false;
    };

    // The next widget goes on the line of the one before if it fits there.
    void sameRow(UiContext& context);

    // A square button with an icon. `label` is the action in words (the item's text and the tooltip's first line
    // unless `tooltip` says more); `shortcut` follows it in the tooltip; `reason` says why it is disabled. `active`
    // draws it as a pressed toggle (accent.subtle behind, the icon in text.accent). Returns true when clicked.
    bool iconButton(UiContext& context, std::string_view name, Icon icon, std::string_view label, std::string_view tooltip = {}, std::string_view shortcut = {}, bool enabled = true, bool active = false, ButtonSize size = ButtonSize::TOOLBAR,
                    std::string_view reason = {});
    // The one primary action of a group (Play): the accent behind, the icon in white.
    bool primaryButton(UiContext& context, std::string_view name, Icon icon, std::string_view label, std::string_view tooltip = {}, std::string_view shortcut = {}, bool enabled = true, std::string_view reason = {});
    // A menu entry for an action that is an icon button elsewhere (the main toolbar's overflow menu): its icon, label
    // and shortcut, and the button's tooltip (`tooltip`, or the label; the shortcut; `reason` while disabled) recorded
    // as "<name>/tooltip" while it shows. The item's text is the label. `selected` checks it (a toggle that is on, the
    // tool in use). Returns true when chosen.
    bool menuAction(UiContext& context, std::string_view name, Icon icon, std::string_view label, std::string_view tooltip = {}, std::string_view shortcut = {}, bool enabled = true, bool selected = false, std::string_view reason = {});
    // A button with text and an optional leading icon (dialogs, "Add curve"); `primary` for a dialog's default action.
    bool button(UiContext& context, std::string_view name, std::string_view label, Icon icon = Icon::NONE, bool enabled = true, bool primary = false, std::string_view tooltip = {});
    // An on/off toggle: with an icon an icon button that stays pressed while on (`label` its tooltip), without one a
    // switch with its label after it. Returns true when changed; `value` is then the new value.
    bool toggle(UiContext& context, std::string_view name, std::string_view label, bool& value, Icon icon = Icon::NONE, bool enabled = true, std::string_view shortcut = {}, ButtonSize size = ButtonSize::PANEL);
    // An icon toggle button with explicit active/inactive fill & icon colours (e.g. red Record button / amber full state).
    bool coloredIconToggle(UiContext& context, std::string_view name, Icon icon, std::string_view tooltip, bool& value, ImU32 activeBg, ImU32 activeFg, ImU32 inactiveBg = 0, ImU32 inactiveFg = 0, bool enabled = true, std::string_view shortcut = {},
                           ButtonSize size = ButtonSize::TOOLBAR);
    // A toggle drawn as a chip with its label (the console's levels).
    bool toggleChip(UiContext& context, std::string_view name, std::string_view label, bool& value, bool enabled = true);
    // One of a few choices side by side. Records "<name>" (its text the selected segment's label, or its item name's
    // last part when it has no label) and each segment under its Item. Returns true when another segment was
    // clicked; `selected` is then its index (the segments' count: none selected).
    bool segmentedControl(UiContext& context, std::string_view name, std::span<const Segment> segments, uint32_t& selected, bool enabled = true, ButtonSize size = ButtonSize::PANEL);
    // A text field for a number with its unit as a suffix inside the field (`unit` may be empty). As
    // UiContext::TextField: true when another text was committed (`committed`). `width` in pixels at scale 1.
    bool numberField(UiContext& context, std::string_view name, const std::string& current, std::string& committed, std::string_view unit, float width, bool enabled = true);
    // A single-line search field with the search icon, a placeholder while empty and a clear button
    // ("<name>/clear"). `text` follows what is typed, every frame; returns true when it changed. `width` 0 or
    // negative: the rest of the line.
    bool searchField(UiContext& context, std::string_view name, std::string& text, std::string_view placeholder, float width = -1.0f);
    // A rounded label with a dot (Icon::NONE) or an icon in the kind's colours. The item's text is `text` (the label
    // if empty); "<name>/label" holds the label shown and "<name>/kind" the kind ("ok", "run", "warning", "error",
    // "neutral"). Returns true when clicked.
    bool statusChip(UiContext& context, std::string_view name, ChipKind kind, Icon icon, std::string_view label, std::string_view text = {}, std::string_view tooltip = {});
    // A line of text in a status colour (OK green, WARNING amber, ERROR red, others secondary) recorded as an item
    // whose text is `text` (the shown label if empty), cut with an ellipsis to `maxWidth` pixels (0: no limit); the
    // full label is its tooltip when cut.
    void statusText(UiContext& context, std::string_view name, ChipKind kind, std::string_view label, std::string_view text = {}, float maxWidth = 0.0f, std::string_view tooltip = {});
    // The centre of an empty panel: an icon, a line of text, an optional action button ("<name>/action"). Records
    // "<name>" with the line as text. Returns true when the action was clicked.
    bool emptyState(UiContext& context, std::string_view name, Icon icon, std::string_view text, std::string_view action = {});
    // A collapsible section: chevron, icon, title, and a menu button at the right ("<name>/menu"; `menu` false: none).
    // Records "<name>" (text: the title). Its open state is kept per name for the session.
    SectionState sectionHeader(UiContext& context, std::string_view name, Icon icon, std::string_view title, bool defaultOpen = true, bool menu = true);
    // The section's menu, while sectionHeader returned MENU_OPEN.
    bool beginSectionMenu(UiContext& context, std::string_view name);
    void endSectionMenu();
    // A property row: the label column, then the value widget the caller draws between begin and end (it fills the
    // value column but the reset button), the unit suffix (recorded as "<name>/unit", its text the unit as shown), the
    // reset button ("<name>/reset") while modified. The label is recorded as "<name>/label" and its tooltip, while it shows, as "<name>/tooltip"; after beginPropertyRow
    // Dear ImGui's last item is the label (a drag on it changes a number). beginPropertyRow returns false when the row is outside the visible part;
    // endPropertyRow returns true when reset was clicked.
    bool beginPropertyRow(UiContext& context, std::string_view name, const PropertyRowDesc& desc);
    bool endPropertyRow(UiContext& context, std::string_view name, const PropertyRowDesc& desc);
    // A group subheader inside a section ("POINTS"): small, upper case, secondary; no item.
    void propertyGroup(UiContext& context, std::string_view label);
    // A row of a tree: indent, chevron ("<name>/toggle"), kind icon in its colour, label, detail, badges, count; the
    // label and the detail are cut with an ellipsis where the row ends, a badge shows its tooltip. The row is the item
    // "<name>" (text: the label) whose rectangle starts where its content does (at the indent of its depth: a test
    // reads the nesting from it); the row is the full width for input. Afterwards Dear ImGui's last item is the row
    // (for drag and drop and hover), not the chevron.
    TreeRowResult treeRow(UiContext& context, std::string_view name, const TreeRowDesc& desc);
    // Inside a popup: Escape closes it with its submenus. Dear ImGui does so only while the popup has the keyboard,
    // which it no longer has once a submenu of it was opened and closed.
    void closePopupOnEscape();
    // A thin vertical separator between groups of a row of buttons.
    void separator(UiContext& context);

    // Units as text: "m^2" -> "m²", "N s/m" -> "N·s/m", "deg" -> "°", "1/s" stays, "rad" stays.
    std::string formatUnit(std::string_view unit);

    // The side of a square button of that size, in pixels at the current scale.
    float getButtonSide(ButtonSize size);
    // The width segmentedControl, numberField and statusChip take, for laying out a row ahead.
    float getSegmentedWidth(std::span<const Segment> segments, ButtonSize size = ButtonSize::PANEL);
    float getChipWidth(Icon icon, std::string_view label);
    // Draws an icon centred in a rectangle at `size` pixels (scaled), in a colour.
    void drawIcon(ImDrawList* draw, Icon icon, const ImVec2& min, const ImVec2& max, float size, ImU32 color);
}
