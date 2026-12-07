#pragma once

#include <cstdint>
#include <string_view>

#include "uicontext.h"

// Toolbars: a row of the kit's widgets with the theme's height (private to the editor library). Inside a toolbar
// every widget after the first follows the one before on its line (wrapping to a new line in a panel too narrow for
// it, never in the main toolbar); separators split it into groups, a spacer pushes the rest to the right edge.
namespace mse::editor::ui
{
    enum class ToolbarStyle : uint8_t
    {
        // the window's main toolbar (40 pixels, bg.raised): the window it is drawn in is the layer's
        MAIN,
        // a panel's toolbar at its top (32 pixels): icons of 24 pixels
        PANEL,
        // over the viewport's picture (bg.popup, a little transparent), at the cursor: a child window of its own, so
        // that the picture under it takes no input meant for its buttons
        FLOATING
    };

    // Starts a toolbar. FLOATING records "<name>" (the toolbar's rectangle) at its end.
    void beginToolbar(UiContext& context, std::string_view name, ToolbarStyle style);
    // A vertical line between groups.
    void toolbarSeparator(UiContext& context);
    // Moves the rest of the toolbar to its right edge: `restWidth` is the width of what follows, in pixels.
    void toolbarSpacer(UiContext& context, float restWidth);
    void endToolbar(UiContext& context);

    // Called by the widgets before they place themselves, with their width: inside a toolbar the widget goes on the
    // line of the one before it (MAIN: always; otherwise if it fits); outside, as UiContext::PlaceOnRow.
    void placeWidget(UiContext& context, float width);
    // Heights of the window's bars in pixels, inside a frame: the theme's (times the UI scale), or more when the
    // font is larger than the theme's size (preference font_size), so that a field of the font's height fits with
    // the theme's margin: the main toolbar, the status bar (its small text) and the timeline's transport strip.
    float getToolbarBarHeight();
    float getStatusBarHeight();
    float getTransportHeight();
    // The height of a row of the transport's or a toolbar's content: a button or a field, whichever is higher.
    float getBarContentHeight(float buttonSide);

    // The toolbar being drawn, if any.
    bool isInToolbar();
    ToolbarStyle getToolbarStyle();
}
