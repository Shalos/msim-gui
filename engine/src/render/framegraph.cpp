#include "framegraph.h"

#include <algorithm>

#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        bool isDepthFormat(nvrhi::Format format)
        {
            return nvrhi::getFormatInfo(format).hasDepth;
        }

        bool contains(const std::vector<std::string>& list, std::string_view name)
        {
            return std::find(list.begin(), list.end(), name) != list.end();
        }
    }

    struct FrameGraph::Impl
    {
        struct Target
        {
            FrameTargetDesc Desc;
            nvrhi::TextureHandle Texture;
            // Written by a pass of the frame being executed.
            bool Written = false;
        };

        struct PassEntry
        {
            std::unique_ptr<RenderPass> Pass;
            // The framebuffer of a pass that does not draw into the output.
            nvrhi::FramebufferHandle Framebuffer;
            bool WritesOutput = false;
        };

        struct OutputFramebuffer
        {
            const RenderPass* Pass = nullptr;
            nvrhi::ITexture* Output = nullptr;
            nvrhi::FramebufferHandle Framebuffer;
        };

        Target* FindTarget(std::string_view name);
        const Target* FindTarget(std::string_view name) const;
        std::vector<PassEntry>::iterator FindPass(std::string_view name);
        RenderPass* Insert(std::vector<PassEntry>::iterator position, std::unique_ptr<RenderPass> pass);
        bool CreateTextures(uint32_t width, uint32_t height, std::string& error);
        nvrhi::FramebufferHandle CreateFramebuffer(const RenderPass& pass, nvrhi::ITexture* output);

        nvrhi::IDevice* Device = nullptr;
        FrameGraph* Owner = nullptr;
        std::vector<Target> Targets;
        std::vector<PassEntry> Passes;
        std::vector<OutputFramebuffer> OutputFramebuffers;
        // The graph was changed since Compile succeeded.
        bool Dirty = true;
        // Textures and framebuffers do not fit the targets and passes any more.
        bool ResourcesStale = true;
        uint32_t Width = 0;
        uint32_t Height = 0;
        nvrhi::ITexture* CurrentOutput = nullptr;
    };

    RenderPass::RenderPass(std::string name)
        : mName(std::move(name))
    {
    }

    const std::string& RenderPass::GetName() const
    {
        return mName;
    }

    bool RenderPass::IsEnabled() const
    {
        return mEnabled;
    }

    void RenderPass::SetEnabled(bool enabled)
    {
        if(enabled != mEnabled)
        {
            mEnabled = enabled;
            if(mGraph != nullptr)
            {
                mGraph->mImpl->Dirty = true;
            }
        }
    }

    const std::vector<std::string>& RenderPass::GetInputs() const
    {
        return mInputs;
    }

    const std::vector<std::string>& RenderPass::GetOptionalInputs() const
    {
        return mOptionalInputs;
    }

    const std::vector<std::string>& RenderPass::GetOutputs() const
    {
        return mOutputs;
    }

    const std::string& RenderPass::GetDepthTarget() const
    {
        return mDepthTarget;
    }

    bool RenderPass::IsDepthReadOnly() const
    {
        return mDepthReadOnly;
    }

    bool RenderPass::WritesByCopy() const
    {
        return mCopies;
    }

    void RenderPass::Read(std::string_view target)
    {
        mInputs.emplace_back(target);
    }

    void RenderPass::ReadOptional(std::string_view target)
    {
        mOptionalInputs.emplace_back(target);
    }

    void RenderPass::Write(std::string_view target)
    {
        mOutputs.emplace_back(target);
    }

    void RenderPass::WriteByCopy(std::string_view target)
    {
        mOutputs.emplace_back(target);
        mCopies = true;
    }

    void RenderPass::UseDepth(std::string_view target, bool readOnly)
    {
        mDepthTarget = std::string(target);
        mDepthReadOnly = readOnly;
    }

    FrameGraph::Impl::Target* FrameGraph::Impl::FindTarget(std::string_view name)
    {
        for(Target& target : Targets)
        {
            if(target.Desc.Name == name)
            {
                return &target;
            }
        }
        return nullptr;
    }

    const FrameGraph::Impl::Target* FrameGraph::Impl::FindTarget(std::string_view name) const
    {
        for(const Target& target : Targets)
        {
            if(target.Desc.Name == name)
            {
                return &target;
            }
        }
        return nullptr;
    }

    std::vector<FrameGraph::Impl::PassEntry>::iterator FrameGraph::Impl::FindPass(std::string_view name)
    {
        return std::find_if(Passes.begin(), Passes.end(), [name](const PassEntry& entry)
                            {
                                return entry.Pass->GetName() == name;
                            });
    }

    RenderPass* FrameGraph::Impl::Insert(std::vector<PassEntry>::iterator position, std::unique_ptr<RenderPass> pass)
    {
        if(pass == nullptr || pass->GetName().empty() || FindPass(pass->GetName()) != Passes.end())
        {
            logError("render", "a frame graph pass needs a name that no other pass has ('{}')", pass != nullptr ? pass->GetName() : std::string());
            return nullptr;
        }
        pass->mGraph = Owner;
        PassEntry entry;
        entry.Pass = std::move(pass);
        RenderPass* added = entry.Pass.get();
        Passes.insert(position, std::move(entry));
        Dirty = true;
        ResourcesStale = true;
        return added;
    }

    bool FrameGraph::Impl::CreateTextures(uint32_t width, uint32_t height, std::string& error)
    {
        for(Target& target : Targets)
        {
            const bool depth = isDepthFormat(target.Desc.Format);
            const uint32_t divisor = std::max<uint32_t>(target.Desc.Divisor, 1);
            nvrhi::TextureDesc desc;
            desc.width = (width + divisor - 1) / divisor;
            desc.height = (height + divisor - 1) / divisor;
            desc.format = target.Desc.Format;
            desc.debugName = "frame target " + target.Desc.Name;
            desc.isRenderTarget = true;
            const uint32_t samples = std::max<uint32_t>(target.Desc.SampleCount, 1);
            desc.sampleCount = samples;
            desc.dimension = samples == 1 ? nvrhi::TextureDimension::Texture2D : nvrhi::TextureDimension::Texture2DMS;
            // a multisampled target is drawn into and resolved, never sampled (Compile)
            desc.isShaderResource = samples == 1;
            desc.initialState = samples == 1 ? nvrhi::ResourceStates::ShaderResource : (depth ? nvrhi::ResourceStates::DepthWrite : nvrhi::ResourceStates::RenderTarget);
            desc.keepInitialState = true;
            if(depth)
            {
                desc.clearValue = nvrhi::Color(target.Desc.ClearDepth, 0.0f, 0.0f, 0.0f);
            }
            else
            {
                desc.clearValue = target.Desc.ClearColor;
            }
            desc.useClearValue = true;
            target.Texture = Device->createTexture(desc);
            if(target.Texture == nullptr)
            {
                error = "cannot create the " + std::to_string(width) + "x" + std::to_string(height) + " texture of the target '" + target.Desc.Name + "'";
                return false;
            }
        }
        return true;
    }

    nvrhi::FramebufferHandle FrameGraph::Impl::CreateFramebuffer(const RenderPass& pass, nvrhi::ITexture* output)
    {
        nvrhi::FramebufferDesc desc;
        for(const std::string& name : pass.GetOutputs())
        {
            desc.addColorAttachment(name == OutputTargetName ? output : FindTarget(name)->Texture.Get());
        }
        if(!pass.GetDepthTarget().empty())
        {
            nvrhi::FramebufferAttachment depth;
            depth.setTexture(FindTarget(pass.GetDepthTarget())->Texture.Get());
            depth.setReadOnly(pass.IsDepthReadOnly());
            desc.setDepthAttachment(depth);
        }
        return Device->createFramebuffer(desc);
    }

    FrameGraph::FrameGraph(nvrhi::IDevice* device)
        : mImpl(std::make_unique<Impl>())
    {
        mImpl->Device = device;
        mImpl->Owner = this;
    }

    FrameGraph::~FrameGraph()
    {
        // See Execute: a frame on the device may still clear the targets.
        if(mImpl->Device != nullptr && mImpl->Width != 0)
        {
            mImpl->Device->waitForIdle();
        }
    }

    bool FrameGraph::AddTarget(const FrameTargetDesc& desc)
    {
        if(desc.Name.empty() || desc.Name == OutputTargetName || mImpl->FindTarget(desc.Name) != nullptr)
        {
            logError("render", "a frame graph target needs a name that no other target has and that is not 'output' ('{}')", desc.Name);
            return false;
        }
        Impl::Target target;
        target.Desc = desc;
        mImpl->Targets.push_back(std::move(target));
        mImpl->Dirty = true;
        mImpl->ResourcesStale = true;
        return true;
    }

    bool FrameGraph::RemoveTarget(std::string_view name)
    {
        const auto position = std::find_if(mImpl->Targets.begin(), mImpl->Targets.end(), [name](const Impl::Target& target)
                                           {
                                               return target.Desc.Name == name;
                                           });
        if(position == mImpl->Targets.end())
        {
            return false;
        }
        // A command list keeps alive what it draws into, not what it only clears (see Execute).
        if(position->Texture != nullptr)
        {
            mImpl->Device->waitForIdle();
        }
        mImpl->Targets.erase(position);
        mImpl->Dirty = true;
        mImpl->ResourcesStale = true;
        return true;
    }

    bool FrameGraph::HasTarget(std::string_view name) const
    {
        return mImpl->FindTarget(name) != nullptr;
    }

    bool FrameGraph::SetSampleCount(std::string_view name, uint32_t samples)
    {
        Impl::Target* target = mImpl->FindTarget(name);
        if(target == nullptr)
        {
            return false;
        }
        if(target->Desc.SampleCount != samples)
        {
            target->Desc.SampleCount = samples;
            mImpl->Dirty = true;
            mImpl->ResourcesStale = true;
        }
        return true;
    }

    uint32_t FrameGraph::GetSampleCount(std::string_view name) const
    {
        const Impl::Target* target = mImpl->FindTarget(name);
        return target != nullptr ? std::max<uint32_t>(target->Desc.SampleCount, 1) : 0u;
    }

    bool FrameGraph::SetClearColor(std::string_view name, const nvrhi::Color& color)
    {
        Impl::Target* target = mImpl->FindTarget(name);
        if(target == nullptr)
        {
            return false;
        }
        target->Desc.ClearColor = color;
        return true;
    }

    std::vector<std::string> FrameGraph::GetTargetNames() const
    {
        std::vector<std::string> names;
        for(const Impl::Target& target : mImpl->Targets)
        {
            names.push_back(target.Desc.Name);
        }
        return names;
    }

    RenderPass* FrameGraph::AddPass(std::unique_ptr<RenderPass> pass)
    {
        return mImpl->Insert(mImpl->Passes.end(), std::move(pass));
    }

    RenderPass* FrameGraph::InsertPassBefore(std::string_view existing, std::unique_ptr<RenderPass> pass)
    {
        const auto position = mImpl->FindPass(existing);
        if(position == mImpl->Passes.end())
        {
            logError("render", "the frame graph has no pass '{}' to insert before", existing);
            return nullptr;
        }
        return mImpl->Insert(position, std::move(pass));
    }

    RenderPass* FrameGraph::InsertPassAfter(std::string_view existing, std::unique_ptr<RenderPass> pass)
    {
        const auto position = mImpl->FindPass(existing);
        if(position == mImpl->Passes.end())
        {
            logError("render", "the frame graph has no pass '{}' to insert after", existing);
            return nullptr;
        }
        return mImpl->Insert(position + 1, std::move(pass));
    }

    bool FrameGraph::RemovePass(std::string_view name)
    {
        const auto position = mImpl->FindPass(name);
        if(position == mImpl->Passes.end())
        {
            return false;
        }
        mImpl->Passes.erase(position);
        mImpl->OutputFramebuffers.clear();
        mImpl->Dirty = true;
        mImpl->ResourcesStale = true;
        return true;
    }

    RenderPass* FrameGraph::FindPass(std::string_view name) const
    {
        const auto position = mImpl->FindPass(name);
        return position != mImpl->Passes.end() ? position->Pass.get() : nullptr;
    }

    std::vector<std::string> FrameGraph::GetPassNames() const
    {
        std::vector<std::string> names;
        for(const Impl::PassEntry& entry : mImpl->Passes)
        {
            names.push_back(entry.Pass->GetName());
        }
        return names;
    }

    bool FrameGraph::Compile(std::string& error)
    {
        error.clear();
        std::vector<std::string> written;
        for(Impl::PassEntry& entry : mImpl->Passes)
        {
            const RenderPass& pass = *entry.Pass;
            if(!pass.IsEnabled())
            {
                continue;
            }
            const std::string where = "pass '" + pass.GetName() + "'";
            const auto samplesOf = [this](const std::string& name)
            {
                const Impl::Target* target = mImpl->FindTarget(name);
                //0: no such target (named by the checks below)
                return target != nullptr ? std::max<uint32_t>(target->Desc.SampleCount, 1) : 0u;
            };
            for(const std::vector<std::string>* list : {&pass.GetInputs(), &pass.GetOptionalInputs()})
            {
                for(const std::string& input : *list)
                {
                    if(samplesOf(input) > 1 && !pass.WritesByCopy())
                    {
                        error = where + " samples the multisampled target '" + input + "'; only a pass that writes by copy (a resolve) reads one";
                        return false;
                    }
                }
            }
            if(pass.WritesByCopy() && !pass.GetDepthTarget().empty())
            {
                error = where + " writes by copy and has a depth target";
                return false;
            }
            if(pass.WritesByCopy() && contains(pass.GetOutputs(), OutputTargetName))
            {
                error = where + " writes the output by copy, which only a framebuffer can";
                return false;
            }
            {
                //every attachment of a framebuffer has one sample count; the output has 1
                uint32_t attachmentSamples = 0;
                bool mixed = false;
                std::vector<std::string> attachments = pass.WritesByCopy() ? std::vector<std::string>() : pass.GetOutputs();
                if(!pass.GetDepthTarget().empty())
                {
                    attachments.push_back(pass.GetDepthTarget());
                }
                for(const std::string& name : attachments)
                {
                    const uint32_t samples = name == OutputTargetName ? 1u : samplesOf(name);
                    if(samples == 0)
                    {
                        continue;
                    }
                    mixed = mixed || (attachmentSamples != 0 && samples != attachmentSamples);
                    attachmentSamples = samples;
                }
                if(mixed)
                {
                    error = where + " draws into targets of different sample counts";
                    return false;
                }
            }
            for(const std::string& input : pass.GetInputs())
            {
                if(input == OutputTargetName)
                {
                    error = where + " reads the output, which only the caller can";
                    return false;
                }
                if(mImpl->FindTarget(input) == nullptr)
                {
                    error = where + " reads the target '" + input + "', which does not exist";
                    return false;
                }
                if(!contains(written, input))
                {
                    error = where + " reads the target '" + input + "' before any pass has written it";
                    return false;
                }
                if(contains(pass.GetOutputs(), input) || (input == pass.GetDepthTarget() && !pass.IsDepthReadOnly()))
                {
                    error = where + " reads the target '" + input + "' and writes it";
                    return false;
                }
            }
            for(const std::string& input : pass.GetOptionalInputs())
            {
                if(input == OutputTargetName || mImpl->FindTarget(input) == nullptr)
                {
                    error = where + " reads the target '" + input + "', which does not exist or is the output";
                    return false;
                }
                if(contains(pass.GetOutputs(), input) || (input == pass.GetDepthTarget() && !pass.IsDepthReadOnly()))
                {
                    error = where + " reads the target '" + input + "' and writes it";
                    return false;
                }
            }
            entry.WritesOutput = false;
            for(const std::string& output : pass.GetOutputs())
            {
                if(output == OutputTargetName)
                {
                    entry.WritesOutput = true;
                    continue;
                }
                const Impl::Target* target = mImpl->FindTarget(output);
                if(target == nullptr)
                {
                    error = where + " writes the target '" + output + "', which does not exist";
                    return false;
                }
                if(isDepthFormat(target->Desc.Format))
                {
                    error = where + " writes the depth target '" + output + "' as a color output";
                    return false;
                }
                if(std::count(pass.GetOutputs().begin(), pass.GetOutputs().end(), output) != 1)
                {
                    error = where + " writes the target '" + output + "' twice";
                    return false;
                }
            }
            if(entry.WritesOutput && pass.GetOutputs().size() != 1)
            {
                error = where + " writes the output together with other color targets";
                return false;
            }
            if(pass.GetOutputs().size() > nvrhi::c_MaxRenderTargets)
            {
                error = where + " has more color outputs than a framebuffer takes";
                return false;
            }
            if(!pass.GetDepthTarget().empty())
            {
                const Impl::Target* depth = mImpl->FindTarget(pass.GetDepthTarget());
                if(depth == nullptr || !isDepthFormat(depth->Desc.Format))
                {
                    error = where + " uses '" + pass.GetDepthTarget() + "' as its depth target, which is no depth target";
                    return false;
                }
                if(pass.IsDepthReadOnly() && !contains(written, pass.GetDepthTarget()))
                {
                    error = where + " tests against the depth target '" + pass.GetDepthTarget() + "' before any pass has written it";
                    return false;
                }
            }
            for(const std::string& output : pass.GetOutputs())
            {
                if(!contains(written, output))
                {
                    written.push_back(output);
                }
            }
            if(!pass.GetDepthTarget().empty() && !pass.IsDepthReadOnly() && !contains(written, pass.GetDepthTarget()))
            {
                written.push_back(pass.GetDepthTarget());
            }
        }
        mImpl->Dirty = false;
        return true;
    }

    bool FrameGraph::Execute(nvrhi::ICommandList* commandList, nvrhi::IFramebuffer* output, std::string& error)
    {
        error.clear();
        if(commandList == nullptr || output == nullptr || mImpl->Device == nullptr || output->getDesc().colorAttachments.empty() || output->getDesc().colorAttachments[0].texture == nullptr)
        {
            error = "the frame graph needs a device, a command list and an output framebuffer with a color attachment";
            return false;
        }
        if(mImpl->Dirty && !Compile(error))
        {
            return false;
        }
        const nvrhi::FramebufferInfoEx& info = output->getFramebufferInfo();
        if(info.width == 0 || info.height == 0)
        {
            error = "the output of the frame has no size";
            return false;
        }
        if(mImpl->ResourcesStale || info.width != mImpl->Width || info.height != mImpl->Height)
        {
            // Textures of the old size may still be in use by frames on the device. A command list keeps alive
            // what it draws into, but not what it only clears (nvrhi's Vulkan back end does not record a cleared
            // texture), and the graph clears every target: so the device finishes before the old textures go.
            // This happens when the output's size changes, not per frame.
            if(mImpl->Width != 0)
            {
                mImpl->Device->waitForIdle();
            }
            if(!mImpl->CreateTextures(info.width, info.height, error))
            {
                mImpl->ResourcesStale = true;
                return false;
            }
            mImpl->Width = info.width;
            mImpl->Height = info.height;
            mImpl->OutputFramebuffers.clear();
            for(Impl::PassEntry& entry : mImpl->Passes)
            {
                entry.Framebuffer = nullptr;
            }
            mImpl->ResourcesStale = false;
        }

        nvrhi::ITexture* outputTexture = output->getDesc().colorAttachments[0].texture;
        mImpl->CurrentOutput = outputTexture;
        for(Impl::Target& target : mImpl->Targets)
        {
            target.Written = false;
        }
        bool ok = true;
        for(Impl::PassEntry& entry : mImpl->Passes)
        {
            RenderPass& pass = *entry.Pass;
            if(!pass.IsEnabled())
            {
                continue;
            }
            // The pass's framebuffer: made once, or once per output texture for a pass that draws into the output.
            // A pass that writes by copy has none.
            if((!pass.GetOutputs().empty() || !pass.GetDepthTarget().empty()) && !pass.WritesByCopy())
            {
                if(!entry.WritesOutput && entry.Framebuffer == nullptr)
                {
                    entry.Framebuffer = mImpl->CreateFramebuffer(pass, outputTexture);
                }
                if(entry.WritesOutput && GetFramebuffer(pass) == nullptr)
                {
                    if(mImpl->OutputFramebuffers.size() >= MaxOutputFramebuffers)
                    {
                        mImpl->OutputFramebuffers.erase(mImpl->OutputFramebuffers.begin());
                    }
                    Impl::OutputFramebuffer made;
                    made.Pass = &pass;
                    made.Output = outputTexture;
                    made.Framebuffer = mImpl->CreateFramebuffer(pass, outputTexture);
                    mImpl->OutputFramebuffers.push_back(std::move(made));
                }
                if(GetFramebuffer(pass) == nullptr)
                {
                    error = "cannot create the framebuffer of pass '" + pass.GetName() + "'";
                    ok = false;
                    break;
                }
            }
            // A target is cleared before its first writer of the frame.
            for(const std::string& name : pass.GetOutputs())
            {
                Impl::Target* target = mImpl->FindTarget(name);
                if(target != nullptr && !target->Written && pass.WritesByCopy())
                {
                    //written whole by the pass's copy
                    target->Written = true;
                }
                if(target != nullptr && !target->Written)
                {
                    if(nvrhi::getFormatInfo(target->Desc.Format).kind == nvrhi::FormatKind::Integer)
                    {
                        //an integer target (the picking buffer) is cleared to the red value as a whole number
                        commandList->clearTextureUInt(target->Texture, nvrhi::AllSubresources, static_cast<uint32_t>(target->Desc.ClearColor.r));
                    }
                    else
                    {
                        commandList->clearTextureFloat(target->Texture, nvrhi::AllSubresources, target->Desc.ClearColor);
                    }
                    target->Written = true;
                }
            }
            if(!pass.GetDepthTarget().empty() && !pass.IsDepthReadOnly())
            {
                Impl::Target* target = mImpl->FindTarget(pass.GetDepthTarget());
                if(target != nullptr && !target->Written)
                {
                    commandList->clearDepthStencilTexture(target->Texture, nvrhi::AllSubresources, true, target->Desc.ClearDepth, false, 0);
                    target->Written = true;
                }
            }
            if(!pass.Execute(*this, commandList))
            {
                error = "pass '" + pass.GetName() + "' failed";
                ok = false;
                break;
            }
        }
        mImpl->CurrentOutput = nullptr;
        return ok;
    }

    uint32_t FrameGraph::GetWidth() const
    {
        return mImpl->Width;
    }

    uint32_t FrameGraph::GetHeight() const
    {
        return mImpl->Height;
    }

    nvrhi::ITexture* FrameGraph::GetTexture(std::string_view name) const
    {
        if(name == OutputTargetName)
        {
            return mImpl->CurrentOutput;
        }
        const Impl::Target* target = mImpl->FindTarget(name);
        return target != nullptr ? target->Texture.Get() : nullptr;
    }

    bool FrameGraph::WasWritten(std::string_view name) const
    {
        const Impl::Target* target = mImpl->FindTarget(name);
        return target != nullptr && target->Written;
    }

    nvrhi::IFramebuffer* FrameGraph::GetFramebuffer(const RenderPass& pass) const
    {
        for(const Impl::PassEntry& entry : mImpl->Passes)
        {
            if(entry.Pass.get() != &pass)
            {
                continue;
            }
            if(!entry.WritesOutput)
            {
                return entry.Framebuffer;
            }
            for(const Impl::OutputFramebuffer& made : mImpl->OutputFramebuffers)
            {
                if(made.Pass == &pass && made.Output == mImpl->CurrentOutput)
                {
                    return made.Framebuffer;
                }
            }
        }
        return nullptr;
    }
}
