#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include <nvrhi/nvrhi.h>

// The frame graph: a frame is a list of passes that read and write named targets. A pass says which targets it
// samples, which it draws into and which depth target it tests against; the graph owns the targets (textures of the
// frame's size, or of a part of it), checks that every pass finds its inputs written by an earlier pass, clears a target before its
// first writer, and hands every pass its framebuffer. New passes (shadows, ambient occlusion, sky, overlays, the
// picking buffer) are added to the list with their targets; no existing pass changes for it.
namespace mse
{
    // The target the frame ends in: the framebuffer the caller passes to FrameGraph::Execute. The graph does not
    // own or clear it, and it cannot be read.
    inline constexpr std::string_view OutputTargetName = "output";

    struct FrameTargetDesc
    {
        std::string Name;
        // A color format, or D32 for a depth target.
        nvrhi::Format Format = nvrhi::Format::RGBA8_UNORM;
        // What the target holds before its first writer of a frame draws. A target with an integer format is
        // cleared to the red value in every channel.
        nvrhi::Color ClearColor = nvrhi::Color(0.0f);
        float ClearDepth = 1.0f;
        // The target's width and height are the output's divided by this (rounded up): 2 for a target of half
        // the resolution. At least 1.
        uint32_t Divisor = 1;
        // Samples per pixel: 1, or 2, 4, 8 for a multisampled target (one the device offers). A multisampled target
        // is drawn into and resolved (a pass that writes by copy reads it), never sampled; every attachment of a
        // pass has the same count.
        uint32_t SampleCount = 1;
    };

    class FrameGraph;

    // One step of the frame. A pass declares its targets in its constructor (Read, Write, UseDepth) and draws in
    // Execute, into the framebuffer the graph made of its outputs.
    class RenderPass
    {
        public:
        explicit RenderPass(std::string name);
        virtual ~RenderPass() = default;
        RenderPass(const RenderPass&) = delete;
        RenderPass& operator=(const RenderPass&) = delete;

        const std::string& GetName() const;
        // A disabled pass is skipped, and counts as absent when the graph is checked.
        bool IsEnabled() const;
        void SetEnabled(bool enabled);

        const std::vector<std::string>& GetInputs() const;
        // Targets the pass samples if an earlier pass of the frame wrote them (FrameGraph::WasWritten).
        const std::vector<std::string>& GetOptionalInputs() const;
        const std::vector<std::string>& GetOutputs() const;
        // Empty if the pass uses no depth target.
        const std::string& GetDepthTarget() const;
        bool IsDepthReadOnly() const;
        // True for a pass that writes its outputs by a copy or a resolve (WriteByCopy): it has no framebuffer, and
        // its outputs are not cleared before it.
        bool WritesByCopy() const;

        // Draws the pass. Returns false (after logging the reason) if it cannot; the frame then fails.
        virtual bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) = 0;

        protected:
        // A target the pass samples. It must have been written by an earlier pass of the frame.
        void Read(std::string_view target);
        // A target the pass samples if there is something in it: when the pass that writes it is disabled or
        // absent, the graph is still valid, and the pass asks FrameGraph::WasWritten before it reads.
        void ReadOptional(std::string_view target);
        // A target the pass draws into; color attachments in the order of the calls.
        void Write(std::string_view target);
        // A target the pass writes whole with a command of its own (a copy, a resolve), not through a framebuffer. A
        // pass that writes by copy has no other outputs and no depth target.
        void WriteByCopy(std::string_view target);
        // The depth target the pass tests against and, unless `readOnly`, writes. A read-only depth target may
        // be sampled by the same pass.
        void UseDepth(std::string_view target, bool readOnly = false);

        private:
        friend class FrameGraph;

        std::string mName;
        bool mEnabled = true;
        std::vector<std::string> mInputs;
        std::vector<std::string> mOptionalInputs;
        std::vector<std::string> mOutputs;
        std::string mDepthTarget;
        bool mDepthReadOnly = false;
        bool mCopies = false;
        // Set by the graph when the pass is added: changing the enabled state makes the graph check itself again.
        FrameGraph* mGraph = nullptr;
    };

    class FrameGraph
    {
        public:
        // Most framebuffers kept for passes that draw into the output (one per output texture: the images of a
        // swapchain); beyond it the oldest are dropped.
        static constexpr uint32_t MaxOutputFramebuffers = 8;

        explicit FrameGraph(nvrhi::IDevice* device);
        ~FrameGraph();
        FrameGraph(const FrameGraph&) = delete;
        FrameGraph& operator=(const FrameGraph&) = delete;

        // Declares a target. Returns false (and logs) if the name is empty, taken, or "output".
        bool AddTarget(const FrameTargetDesc& desc);
        // Removes a target (a pass that still names it makes the graph fail to compile). Waits for the device if
        // the target's texture exists: a frame on the device may still clear it. False for an unknown name.
        bool RemoveTarget(std::string_view name);
        bool HasTarget(std::string_view name) const;
        // Changes a target's sample count (FrameTargetDesc::SampleCount); its texture is made again at the next
        // Execute. False for an unknown name.
        bool SetSampleCount(std::string_view name, uint32_t samples);
        // 0 for an unknown name.
        uint32_t GetSampleCount(std::string_view name) const;
        // Changes what a color target holds before its first writer of a frame. Returns false for an unknown name.
        bool SetClearColor(std::string_view name, const nvrhi::Color& color);
        std::vector<std::string> GetTargetNames() const;

        // Adds a pass at the end of the frame, or before or after the pass of a name. Returns the pass, or nullptr
        // (and logs) if a pass of its name exists or the named pass does not.
        RenderPass* AddPass(std::unique_ptr<RenderPass> pass);
        RenderPass* InsertPassBefore(std::string_view existing, std::unique_ptr<RenderPass> pass);
        RenderPass* InsertPassAfter(std::string_view existing, std::unique_ptr<RenderPass> pass);
        bool RemovePass(std::string_view name);
        // nullptr if there is none.
        RenderPass* FindPass(std::string_view name) const;
        // In the order of execution.
        std::vector<std::string> GetPassNames() const;

        // Checks the graph: every target a pass names exists; inputs (not the optional ones) were written by an
        // earlier enabled pass; no
        // pass reads what it writes (except a read-only depth target); depth targets have a depth format and color
        // outputs a color format; the output is not read and not mixed with other color outputs; the attachments of
        // a pass have one sample count (the output has 1); a multisampled target is read only by a pass that writes
        // by copy, which has no depth target and no output drawn through a framebuffer. Returns false and the
        // reason. Execute calls it when the graph changed.
        bool Compile(std::string& error);

        // Runs the enabled passes in order for a frame that ends in `output` (its first color attachment is the
        // target "output"; the targets get its size). Returns false and the reason if the graph does not compile,
        // a texture cannot be created or a pass fails.
        bool Execute(nvrhi::ICommandList* commandList, nvrhi::IFramebuffer* output, std::string& error);

        // Size of the frame, set by the last Execute.
        uint32_t GetWidth() const;
        uint32_t GetHeight() const;
        // The texture of a target; nullptr for an unknown name and before the first Execute. For "output": the
        // output of the frame being executed.
        nvrhi::ITexture* GetTexture(std::string_view name) const;
        // Valid during Execute: true if a pass of the frame being executed has drawn into the target already.
        bool WasWritten(std::string_view name) const;
        // Valid during Execute: the framebuffer of a pass's outputs. nullptr for a pass that writes nothing.
        nvrhi::IFramebuffer* GetFramebuffer(const RenderPass& pass) const;

        private:
        friend class RenderPass;
        struct Impl;

        std::unique_ptr<Impl> mImpl;
    };
}
