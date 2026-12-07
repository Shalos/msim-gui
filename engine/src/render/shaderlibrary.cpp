#include "shaderlibrary.h"

#include "mse/core/log.h"

namespace mse
{
    ShaderLibrary::ShaderLibrary(nvrhi::IDevice* device)
        : mDevice(device)
    {
    }

    void ShaderLibrary::AddEmbedded(std::span<const EmbeddedShader> shaders)
    {
        for(const EmbeddedShader& shader : shaders)
        {
            if(shader.Name == nullptr || shader.Words == nullptr || shader.WordCount == 0)
            {
                logError("shader", "an embedded shader without name or code was not registered");
                continue;
            }
            if(Contains(shader.Name))
            {
                logError("shader", "shader {} is already registered", shader.Name);
                continue;
            }
            Entry entry;
            entry.Name = shader.Name;
            entry.Words = shader.Words;
            entry.WordCount = shader.WordCount;
            mEntries.push_back(std::move(entry));
        }
    }

    bool ShaderLibrary::Contains(std::string_view name) const
    {
        for(const Entry& entry : mEntries)
        {
            if(entry.Name == name)
            {
                return true;
            }
        }
        return false;
    }

    uint32_t ShaderLibrary::GetCount() const
    {
        return static_cast<uint32_t>(mEntries.size());
    }

    nvrhi::ShaderHandle ShaderLibrary::GetShader(std::string_view name, nvrhi::ShaderType type)
    {
        for(Entry& entry : mEntries)
        {
            if(entry.Name != name)
            {
                continue;
            }
            if(entry.Shader != nullptr)
            {
                if(entry.Shader->getDesc().shaderType != type)
                {
                    logError("shader", "shader {} was created for another stage than the one asked for", entry.Name);
                    return nullptr;
                }
                return entry.Shader;
            }
            nvrhi::ShaderDesc desc;
            desc.shaderType = type;
            desc.entryName = "main";
            desc.debugName = entry.Name;
            entry.Shader = mDevice->createShader(desc, entry.Words, static_cast<uint64_t>(entry.WordCount) * sizeof(uint32_t));
            if(entry.Shader == nullptr)
            {
                logError("shader", "the device rejected shader {}", entry.Name);
            }
            return entry.Shader;
        }
        logError("shader", "shader {} is not registered", name);
        return nullptr;
    }
}
