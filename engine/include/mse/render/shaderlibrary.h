#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <nvrhi/nvrhi.h>

namespace mse
{
    // One SPIR-V module embedded into the program by mse_add_shaders (cmake/mseshaders.cmake). Name is the file name
    // of the GLSL source, e.g. "imgui.vert".
    struct EmbeddedShader
    {
        const char* Name;
        const uint32_t* Words;
        uint32_t WordCount;
    };

    // The shaders of a program by name. The SPIR-V is registered once (it is constant data that lives as long as the
    // program); the device's shader objects are created on first use and kept.
    class ShaderLibrary
    {
        public:
        explicit ShaderLibrary(nvrhi::IDevice* device);

        // Registers the modules. A module whose name is already registered replaces nothing and logs an error.
        void AddEmbedded(std::span<const EmbeddedShader> shaders);

        bool Contains(std::string_view name) const;
        uint32_t GetCount() const;
        // The shader object for a registered module, entry point "main". Returns a null handle (and logs an error) if
        // the name is unknown or the device rejects the module.
        nvrhi::ShaderHandle GetShader(std::string_view name, nvrhi::ShaderType type);

        private:
        struct Entry
        {
            std::string Name;
            const uint32_t* Words = nullptr;
            uint32_t WordCount = 0;
            nvrhi::ShaderHandle Shader;
        };

        nvrhi::IDevice* mDevice;
        std::vector<Entry> mEntries;
    };
}
