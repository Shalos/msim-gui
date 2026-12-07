#include "renderquality.h"

#include <array>
#include <cmath>

namespace mse
{
    namespace
    {
        // The presets in the order of QualityPreset (the table of docs/architecture.md, "Graphics quality: the presets and MSAA").
        RenderQuality makePreset(QualityPreset preset)
        {
            RenderQuality quality;
            switch(preset)
            {
            case QualityPreset::LOW:
                quality.Shadows = false;
                quality.ShadowMapSize = 1024;
                quality.ShadowCascades = 1;
                quality.Filter = ShadowFilter::HARD;
                quality.ShadowBlockerTaps = 1;
                quality.ShadowFilterTaps = 1;
                quality.AmbientOcclusion = false;
                quality.Ao = AoQuality::LOW;
                quality.Aa = AntiAliasing::FXAA;
                quality.ResolutionScale = 0.75;
                quality.FrameCap = 30;
                break;
            case QualityPreset::MEDIUM:
                quality.ShadowCascades = 2;
                quality.ShadowBlockerTaps = 8;
                quality.ShadowFilterTaps = 8;
                quality.Ao = AoQuality::LOW;
                quality.FrameCap = 60;
                break;
            case QualityPreset::ULTRA:
                quality.ShadowMapSize = 2048;
                quality.ShadowCascades = 4;
                quality.Filter = ShadowFilter::SOFT_WIDE;
                quality.ShadowBlockerTaps = 16;
                quality.ShadowFilterTaps = 32;
                quality.Ao = AoQuality::HIGH;
                quality.Aa = AntiAliasing::MSAA4;
                break;
            case QualityPreset::HIGH:
            case QualityPreset::CUSTOM:
                break;
            }
            return quality;
        }

        constexpr std::array<QualityPreset, 4> Presets = {QualityPreset::LOW, QualityPreset::MEDIUM, QualityPreset::HIGH, QualityPreset::ULTRA};

        template <typename T, uint64_t N>
        bool parseFrom(const std::array<T, N>& values, std::string_view (*name)(T), std::string_view text, T& value)
        {
            for(const T candidate : values)
            {
                if(text == name(candidate))
                {
                    value = candidate;
                    return true;
                }
            }
            return false;
        }

        bool isPowerOfTwo(uint32_t value)
        {
            return value != 0 && (value & (value - 1)) == 0;
        }

        // Reads one member of a quality object: absent - nothing; present and valid - taken; else an issue.
        void readBool(const Json& json, const char* name, bool& value, std::vector<QualityIssue>& issues)
        {
            if(const Json* member = jsonFind(json, name))
            {
                bool read = false;
                if(jsonToBool(*member, read))
                {
                    value = read;
                }
                else
                {
                    issues.push_back({name, "expected true or false"});
                }
            }
        }

        void readCount(const Json& json, const char* name, uint32_t low, uint32_t high, bool powerOfTwo, uint32_t& value, std::vector<QualityIssue>& issues)
        {
            if(const Json* member = jsonFind(json, name))
            {
                int64_t read = 0;
                if(jsonToInt(*member, read) && read >= static_cast<int64_t>(low) && read <= static_cast<int64_t>(high) && (!powerOfTwo || isPowerOfTwo(static_cast<uint32_t>(read))))
                {
                    value = static_cast<uint32_t>(read);
                }
                else
                {
                    issues.push_back({name, std::string("expected ") + (powerOfTwo ? "a power of two" : "an integer") + " from " + std::to_string(low) + " to " + std::to_string(high)});
                }
            }
        }

        template <typename T, uint64_t N>
        void readName(const Json& json, const char* name, const std::array<T, N>& values, std::string_view (*names)(T), const char* expected, T& value, std::vector<QualityIssue>& issues)
        {
            if(const Json* member = jsonFind(json, name))
            {
                std::string text;
                T read = value;
                if(jsonToString(*member, text) && parseFrom(values, names, text, read))
                {
                    value = read;
                }
                else
                {
                    issues.push_back({name, std::string("expected ") + expected});
                }
            }
        }

        constexpr std::array<ShadowFilter, 3> Filters = {ShadowFilter::HARD, ShadowFilter::SOFT, ShadowFilter::SOFT_WIDE};
        constexpr std::array<AoQuality, 3> AoQualities = {AoQuality::LOW, AoQuality::MEDIUM, AoQuality::HIGH};
        constexpr std::array<AntiAliasing, 5> AntiAliasings = {AntiAliasing::OFF, AntiAliasing::FXAA, AntiAliasing::MSAA2, AntiAliasing::MSAA4, AntiAliasing::MSAA8};
    }

    bool operator==(const RenderQuality& a, const RenderQuality& b)
    {
        return a.Shadows == b.Shadows && a.ShadowMapSize == b.ShadowMapSize && a.ShadowCascades == b.ShadowCascades && a.Filter == b.Filter && a.ShadowBlockerTaps == b.ShadowBlockerTaps && a.ShadowFilterTaps == b.ShadowFilterTaps && a.AmbientOcclusion == b.AmbientOcclusion
               && a.Ao == b.Ao && a.Aa == b.Aa && a.ResolutionScale == b.ResolutionScale && a.FrameCap == b.FrameCap && a.VSync == b.VSync;
    }

    RenderQuality getQualityPreset(QualityPreset preset)
    {
        return makePreset(preset);
    }

    QualityPreset findQualityPreset(const RenderQuality& quality)
    {
        for(const QualityPreset preset : Presets)
        {
            if(makePreset(preset) == quality)
            {
                return preset;
            }
        }
        return QualityPreset::CUSTOM;
    }

    std::span<const QualityPreset> getQualityPresets()
    {
        return Presets;
    }

    std::string_view getQualityPresetName(QualityPreset preset)
    {
        switch(preset)
        {
        case QualityPreset::LOW:
            return "low";
        case QualityPreset::MEDIUM:
            return "medium";
        case QualityPreset::HIGH:
            return "high";
        case QualityPreset::ULTRA:
            return "ultra";
        case QualityPreset::CUSTOM:
            return "custom";
        }
        return "custom";
    }

    std::string_view getShadowFilterName(ShadowFilter filter)
    {
        switch(filter)
        {
        case ShadowFilter::HARD:
            return "hard";
        case ShadowFilter::SOFT:
            return "soft";
        case ShadowFilter::SOFT_WIDE:
            return "soft_wide";
        }
        return "soft";
    }

    std::string_view getAoQualityName(AoQuality quality)
    {
        switch(quality)
        {
        case AoQuality::LOW:
            return "low";
        case AoQuality::MEDIUM:
            return "medium";
        case AoQuality::HIGH:
            return "high";
        }
        return "medium";
    }

    std::string_view getAntiAliasingName(AntiAliasing aa)
    {
        switch(aa)
        {
        case AntiAliasing::OFF:
            return "off";
        case AntiAliasing::FXAA:
            return "fxaa";
        case AntiAliasing::MSAA2:
            return "msaa2";
        case AntiAliasing::MSAA4:
            return "msaa4";
        case AntiAliasing::MSAA8:
            return "msaa8";
        }
        return "fxaa";
    }

    bool parseQualityPreset(std::string_view name, QualityPreset& preset)
    {
        return parseFrom(Presets, getQualityPresetName, name, preset);
    }

    bool parseShadowFilter(std::string_view name, ShadowFilter& filter)
    {
        return parseFrom(Filters, getShadowFilterName, name, filter);
    }

    bool parseAoQuality(std::string_view name, AoQuality& quality)
    {
        return parseFrom(AoQualities, getAoQualityName, name, quality);
    }

    bool parseAntiAliasing(std::string_view name, AntiAliasing& aa)
    {
        return parseFrom(AntiAliasings, getAntiAliasingName, name, aa);
    }

    uint32_t getRequestedSamples(AntiAliasing aa)
    {
        switch(aa)
        {
        case AntiAliasing::MSAA2:
            return 2;
        case AntiAliasing::MSAA4:
            return 4;
        case AntiAliasing::MSAA8:
            return 8;
        case AntiAliasing::OFF:
        case AntiAliasing::FXAA:
            break;
        }
        return 1;
    }

    uint32_t raiseSampleCount(uint32_t requested, uint32_t supported)
    {
        //only the counts the renderer takes (a device may offer 16 or more)
        supported &= AllSampleCounts;
        uint32_t largest = 0;
        for(uint32_t count = 1; count <= 64; count <<= 1)
        {
            if((supported & count) == 0)
            {
                continue;
            }
            if(count >= requested)
            {
                return count;
            }
            largest = count;
        }
        return largest != 0 ? largest : 1u;
    }

    void applyQuality(const RenderQuality& quality, SceneRenderSettings& settings, uint32_t supportedSamples)
    {
        const ShadowSettings defaults;
        settings.Shadows.Enabled = quality.Shadows;
        settings.Shadows.MapSize = quality.ShadowMapSize;
        settings.Shadows.Cascades = quality.ShadowCascades;
        settings.Shadows.BlockerTaps = quality.ShadowBlockerTaps;
        settings.Shadows.FilterTaps = quality.ShadowFilterTaps;
        switch(quality.Filter)
        {
        case ShadowFilter::HARD:
            settings.Shadows.MaxFilterRadius = settings.Shadows.MinFilterRadius;
            break;
        case ShadowFilter::SOFT:
            settings.Shadows.MaxFilterRadius = defaults.MaxFilterRadius;
            break;
        case ShadowFilter::SOFT_WIDE:
            settings.Shadows.MaxFilterRadius = 2.0 * defaults.MaxFilterRadius;
            break;
        }
        settings.AmbientOcclusion = quality.AmbientOcclusion;
        switch(quality.Ao)
        {
        case AoQuality::LOW:
            settings.SsaoSlices = 1;
            settings.SsaoSteps = 4;
            break;
        case AoQuality::MEDIUM:
            settings.SsaoSlices = 2;
            settings.SsaoSteps = 4;
            break;
        case AoQuality::HIGH:
            settings.SsaoSlices = 3;
            settings.SsaoSteps = 6;
            break;
        }
        settings.AntiAliasing = quality.Aa == AntiAliasing::FXAA;
        settings.Samples = raiseSampleCount(getRequestedSamples(quality.Aa), supportedSamples);
    }

    Json qualityToJson(const RenderQuality& quality)
    {
        Json json = Json::object();
        json["preset"] = std::string(getQualityPresetName(findQualityPreset(quality)));
        json["shadows"] = quality.Shadows;
        json["shadow_map_size"] = quality.ShadowMapSize;
        json["shadow_cascades"] = quality.ShadowCascades;
        json["shadow_filter"] = std::string(getShadowFilterName(quality.Filter));
        json["shadow_blocker_taps"] = quality.ShadowBlockerTaps;
        json["shadow_filter_taps"] = quality.ShadowFilterTaps;
        json["ambient_occlusion"] = quality.AmbientOcclusion;
        json["ao_quality"] = std::string(getAoQualityName(quality.Ao));
        json["anti_aliasing"] = std::string(getAntiAliasingName(quality.Aa));
        json["resolution_scale"] = quality.ResolutionScale;
        json["frame_cap"] = quality.FrameCap;
        json["vsync"] = quality.VSync;
        return json;
    }

    bool qualityFromJson(const Json& json, RenderQuality& quality, std::vector<QualityIssue>& issues)
    {
        if(!json.is_object())
        {
            return false;
        }
        if(const Json* member = jsonFind(json, "preset"))
        {
            std::string name;
            QualityPreset preset = QualityPreset::HIGH;
            if(jsonToString(*member, name) && parseQualityPreset(name, preset))
            {
                quality = getQualityPreset(preset);
            }
            else if(name != "custom" || !member->is_string())
            {
                //"custom" names no settings of its own: the members say them
                issues.push_back({"preset", "expected low, medium, high or ultra"});
            }
        }
        readBool(json, "shadows", quality.Shadows, issues);
        readCount(json, "shadow_map_size", MinQualityShadowMapSize, MaxQualityShadowMapSize, true, quality.ShadowMapSize, issues);
        readCount(json, "shadow_cascades", 1, MaxCascades, false, quality.ShadowCascades, issues);
        readName(json, "shadow_filter", Filters, getShadowFilterName, "hard, soft or soft_wide", quality.Filter, issues);
        readCount(json, "shadow_blocker_taps", 1, MaxQualityShadowTaps, false, quality.ShadowBlockerTaps, issues);
        readCount(json, "shadow_filter_taps", 1, MaxQualityShadowTaps, false, quality.ShadowFilterTaps, issues);
        readBool(json, "ambient_occlusion", quality.AmbientOcclusion, issues);
        readName(json, "ao_quality", AoQualities, getAoQualityName, "low, medium or high", quality.Ao, issues);
        readName(json, "anti_aliasing", AntiAliasings, getAntiAliasingName, "off, fxaa, msaa2, msaa4 or msaa8", quality.Aa, issues);
        if(const Json* member = jsonFind(json, "resolution_scale"))
        {
            double scale = 0.0;
            if(jsonToDouble(*member, scale) && scale >= MinResolutionScale && scale <= MaxResolutionScale)
            {
                quality.ResolutionScale = scale;
            }
            else
            {
                issues.push_back({"resolution_scale", "expected a number from 0.25 to 2"});
            }
        }
        readCount(json, "frame_cap", 0, MaxFrameCap, false, quality.FrameCap, issues);
        readBool(json, "vsync", quality.VSync, issues);
        return true;
    }
}
