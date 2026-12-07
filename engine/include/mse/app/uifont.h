#pragma once

#include <cstdint>
#include <span>

#include <imgui.h>

// The fonts of the user interface: a proportional font for everything (Inter), a monospace one for the console and
// other text in columns (Liberation Mono). Both are scalable fonts compiled into the program (assets/fonts, with their
// licenses): no file is read at run time. Dear ImGui's built-in bitmap font is not used. A program may add fonts of
// its own (the editor: a heavier weight and its icons) with addUiFont.
namespace mse
{
    // Size of the user interface's text in pixels, before the display's scale and the UI scale (the theme's body
    // text, font.body); and the range a preference may ask for (below 10 the text is unreadable, above 32 the
    // default layout no longer holds its rows).
    inline constexpr float DefaultUiFontSize = 14.0f;
    inline constexpr float MinUiFontSize = 10.0f;
    inline constexpr float MaxUiFontSize = 32.0f;

    // Adds both fonts to the current Dear ImGui context and makes the proportional one its default, at `size`
    // (clamped to the range above). Called once, when the context is created (Application does). Returns false -
    // and leaves Dear ImGui with its own font - if a font cannot be read from the embedded data. The fonts leave the
    // private use area (U+E000 to U+F8FF) to an icon font merged into them.
    bool addUiFonts(float size);
    // Adds a font from data that outlives the context (a program's constant data) under `name`: a font of its own,
    // which leaves the private use area to icon fonts as addUiFonts' do, or - with `mergeInto` - its glyphs added to
    // that font (an icon font into a text font). Returns the font, or nullptr (logged) if the data is no font or
    // there is no context. `glyphOffsetY`: how far a merged font's glyphs are moved down, in pixels at the default text
    // size (in proportion at other sizes): an icon font's glyphs sit in the middle of the text's lowercase letters.
    ImFont* addUiFont(std::span<const uint8_t> data, const char* name, ImFont* mergeInto = nullptr, float glyphOffsetY = 0.0f);
    // The monospace font of the current context, for ImGui::PushFont(font, 0.0f); nullptr if addUiFonts was not
    // called or failed (PushFont then keeps the current font).
    ImFont* getMonospaceFont();
    // Changes the size of the user interface's text (clamped); takes effect with the next frame. Call between
    // frames, not while one is being built.
    void setUiFontSize(float size);
    float getUiFontSize();

    // The embedded font files, byte for byte what assets/fonts holds (for tests).
    std::span<const uint8_t> getUiFontData();
    std::span<const uint8_t> getMonospaceFontData();
}
