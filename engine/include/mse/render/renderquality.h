#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/json.h"
#include "mse/render/scenerenderer.h"

// The renderer's quality as a person chooses it (docs/architecture.md, "Graphics quality"): a preference
// of the editor and an option of the exported program, never part of a model. Presets low, medium, high (the
// default: SceneRenderSettings' own defaults, so the default draws what the renderer always drew) and ultra, and
// every setting on its own. applyQuality puts it into the scene renderer's settings; the resolution scale, the
// frame cap and vsync are for the program that owns the picture and the window. The scene's Environment keeps the
// look (exposure, ambient occlusion radius and intensity): a quality switches an effect off, never changes it.
namespace mse
{
    // How a shadow's edge is filtered: HARD - a sharp edge (the filter disc no larger than MinFilterRadius), SOFT -
    // the penumbra of the light's size up to ShadowSettings' MaxFilterRadius (24 texels), SOFT_WIDE - up to twice
    // that, so that a map of twice the size keeps the penumbra's largest width in the world.
    enum class ShadowFilter : uint8_t
    {
        HARD,
        SOFT,
        SOFT_WIDE
    };

    // Ambient occlusion: slices per pixel and steps per side of a slice, LOW 1 x 4, MEDIUM 2 x 4 (the renderer's
    // default), HIGH 3 x 6.
    enum class AoQuality : uint8_t
    {
        LOW,
        MEDIUM,
        HIGH
    };

    // One choice: none, FXAA of the tonemapped picture, or multisampling with 2, 4 or 8 samples (then no FXAA).
    enum class AntiAliasing : uint8_t
    {
        OFF,
        FXAA,
        MSAA2,
        MSAA4,
        MSAA8
    };

    enum class QualityPreset : uint8_t
    {
        LOW,
        MEDIUM,
        HIGH,
        ULTRA,
        // A quality that is none of the presets (an answer, never a request).
        CUSTOM
    };

    // Bounds of the settings (what the commands, the preferences and the panel accept).
    inline constexpr uint32_t MinQualityShadowMapSize = 256;
    inline constexpr uint32_t MaxQualityShadowMapSize = 8192;
    inline constexpr uint32_t MaxQualityShadowTaps = 32;
    inline constexpr double MinResolutionScale = 0.25;
    inline constexpr double MaxResolutionScale = 2.0;
    // Frames per second of a cap (0: no cap).
    inline constexpr uint32_t MaxFrameCap = 1000;
    // The sample counts as Vulkan's VkSampleCountFlags writes them (the bit of a count is the count): 1, 2, 4, 8.
    inline constexpr uint32_t AllSampleCounts = 1u | 2u | 4u | 8u;

    struct RenderQuality
    {
        bool Shadows = true;
        // A power of two from MinQualityShadowMapSize to MaxQualityShadowMapSize; 1 to MaxCascades cascades.
        uint32_t ShadowMapSize = 1024;
        uint32_t ShadowCascades = 3;
        ShadowFilter Filter = ShadowFilter::SOFT;
        // Taps of the blocker search and of the filter, 1 to MaxQualityShadowTaps each (ShadowSettings).
        uint32_t ShadowBlockerTaps = 12;
        uint32_t ShadowFilterTaps = 16;
        bool AmbientOcclusion = true;
        AoQuality Ao = AoQuality::MEDIUM;
        AntiAliasing Aa = AntiAliasing::FXAA;
        // The picture is drawn at this times the size it is shown at (MinResolutionScale to MaxResolutionScale),
        // and scaled to it (bilinear).
        double ResolutionScale = 1.0;
        // Frames per second at most, with a window (0: as fast as the device presents). Headless frames are never
        // capped.
        uint32_t FrameCap = 0;
        bool VSync = true;
    };

    bool operator==(const RenderQuality& a, const RenderQuality& b);

    // The settings of a preset (the table of docs/architecture.md, "Graphics quality: the presets and MSAA"). CUSTOM gives HIGH.
    RenderQuality getQualityPreset(QualityPreset preset);
    // The preset whose settings these are, every member equal; CUSTOM if there is none.
    QualityPreset findQualityPreset(const RenderQuality& quality);
    // The presets that can be asked for, LOW to ULTRA.
    std::span<const QualityPreset> getQualityPresets();

    // "low", "medium", "high", "ultra", "custom"; "hard", "soft", "soft_wide"; "low", "medium", "high"; "off", "fxaa",
    // "msaa2", "msaa4", "msaa8". A parse returns false for any other name and leaves the value as it is; a preset's
    // parse refuses "custom".
    std::string_view getQualityPresetName(QualityPreset preset);
    std::string_view getShadowFilterName(ShadowFilter filter);
    std::string_view getAoQualityName(AoQuality quality);
    std::string_view getAntiAliasingName(AntiAliasing aa);
    bool parseQualityPreset(std::string_view name, QualityPreset& preset);
    bool parseShadowFilter(std::string_view name, ShadowFilter& filter);
    bool parseAoQuality(std::string_view name, AoQuality& quality);
    bool parseAntiAliasing(std::string_view name, AntiAliasing& aa);

    // The samples of a choice: 2, 4 or 8 for MSAA, else 1.
    uint32_t getRequestedSamples(AntiAliasing aa);
    // The smallest count of `supported` (VkSampleCountFlags: the bit of a count is the count) that is at least
    // `requested`; the largest of them where none is; 1 for an empty set. MSAA 2x on a device that offers 1, 4 and 8
    // is 4x. Counts the renderer does not take (above 8: not in AllSampleCounts) are left out of `supported`.
    uint32_t raiseSampleCount(uint32_t requested, uint32_t supported);

    // Writes the quality into the renderer's settings: shadows (Shadows.Enabled, MapSize, Cascades, the taps, and
    // MaxFilterRadius by the filter), ambient occlusion (AmbientOcclusion, SsaoSlices, SsaoSteps), anti-aliasing
    // (AntiAliasing for FXAA; Samples, raised to what `supportedSamples` offers, for MSAA). Nothing else is changed:
    // the resolution scale, the frame cap and vsync are the caller's. applyQuality of HIGH on SceneRenderSettings{}
    // leaves it as it was, field for field.
    void applyQuality(const RenderQuality& quality, SceneRenderSettings& settings, uint32_t supportedSamples = AllSampleCounts);

    // The quality as a JSON object: "preset" (its name, or "custom") and every setting (shadows, shadow_map_size,
    // shadow_cascades, shadow_filter, shadow_blocker_taps, shadow_filter_taps, ambient_occlusion, ao_quality,
    // anti_aliasing, resolution_scale, frame_cap, vsync).
    Json qualityToJson(const RenderQuality& quality);

    // A member of a quality object that cannot be taken: its name and why.
    struct QualityIssue
    {
        std::string Member;
        std::string Message;
    };

    // Reads a quality object onto `quality`: "preset" first (its settings), then every setting that is given. A
    // member of the wrong type or out of range is not taken and is named in `issues` (the setting keeps the value it
    // had); unknown members are ignored. False if `json` is not an object (then nothing is taken).
    bool qualityFromJson(const Json& json, RenderQuality& quality, std::vector<QualityIssue>& issues);
}
