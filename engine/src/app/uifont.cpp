#include "uifont.h"

#include <algorithm>
#include <cstring>

#include "mse/core/log.h"
#include "uifonts.h"

namespace mse
{
    namespace
    {
        // The monospace font of the context addUiFonts was last called for. One application - and so one context -
        // exists at a time.
        ImFont* MonospaceFont = nullptr;
        ImGuiContext* FontContext = nullptr;

        // The private use area: left to the icon fonts a program merges into the text fonts (Inter maps some of its
        // code points itself, which would hide the icons).
        constexpr ImWchar PrivateUseArea[] = {0xE000, 0xF8FF, 0};

        ImFont* addFont(std::span<const uint8_t> data, const char* name, ImFont* mergeInto, float glyphOffsetY)
        {
            ImFontConfig config;
            //the data is the program's own constant memory: the atlas must not free it
            config.FontDataOwnedByAtlas = false;
            const uint64_t length = std::min<uint64_t>(std::strlen(name), sizeof(config.Name) - 1);
            std::memcpy(config.Name, name, length);
            config.Name[length] = '\0';
            if(mergeInto != nullptr)
            {
                config.MergeMode = true;
                config.DstFont = mergeInto;
                //its glyphs moved down by this much at the reference size (and in proportion at every other size)
                config.GlyphOffset = ImVec2(0.0f, glyphOffsetY);
            }
            else
            {
                config.GlyphExcludeRanges = PrivateUseArea;
            }
            //Dear ImGui takes a pointer to non-const memory and does not write to it when it does not own it
            //an explicit reference size, the default text size: a font merged into this one may then be offset relative
            //to it (Dear ImGui refuses an offset without one); the size the text is drawn at is FontSizeBase's
            return ImGui::GetIO().Fonts->AddFontFromMemoryTTF(const_cast<uint8_t*>(data.data()), static_cast<int32_t>(data.size()), DefaultUiFontSize, &config);
        }
    }

    bool addUiFonts(float size)
    {
        MonospaceFont = nullptr;
        FontContext = ImGui::GetCurrentContext();
        if(FontContext == nullptr)
        {
            return false;
        }
        ImFont* regular = addFont(embedded::interRegular(), "Inter", nullptr, 0.0f);
        ImFont* monospace = addFont(embedded::liberationMonoRegular(), "Liberation Mono", nullptr, 0.0f);
        if(regular == nullptr || monospace == nullptr)
        {
            logError("app", "the user interface's fonts cannot be read from the program's data");
            return false;
        }
        ImGui::GetIO().FontDefault = regular;
        MonospaceFont = monospace;
        setUiFontSize(size);
        return true;
    }

    ImFont* addUiFont(std::span<const uint8_t> data, const char* name, ImFont* mergeInto, float glyphOffsetY)
    {
        if(ImGui::GetCurrentContext() == nullptr || data.size() < 4)
        {
            logError("app", "the font '{}' cannot be added", name);
            return nullptr;
        }
        ImFont* font = addFont(data, name, mergeInto, glyphOffsetY);
        if(font == nullptr)
        {
            logError("app", "the font '{}' cannot be read from the program's data", name);
        }
        return font;
    }

    ImFont* getMonospaceFont()
    {
        return ImGui::GetCurrentContext() == FontContext ? MonospaceFont : nullptr;
    }

    void setUiFontSize(float size)
    {
        if(ImGui::GetCurrentContext() != nullptr)
        {
            ImGui::GetStyle().FontSizeBase = std::clamp(size, MinUiFontSize, MaxUiFontSize);
        }
    }

    float getUiFontSize()
    {
        return ImGui::GetCurrentContext() != nullptr ? ImGui::GetStyle().FontSizeBase : DefaultUiFontSize;
    }

    std::span<const uint8_t> getUiFontData()
    {
        return embedded::interRegular();
    }

    std::span<const uint8_t> getMonospaceFontData()
    {
        return embedded::liberationMonoRegular();
    }
}
