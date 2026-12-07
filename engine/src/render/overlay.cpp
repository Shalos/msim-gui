#include "overlay.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        // Points nearer to the eye than this (in clip w) are cut off before a line is widened: the division by w
        // needs a positive w.
        constexpr double MinClipW = 1e-9;
        // Vertices the overlay's buffer starts with.
        constexpr uint32_t InitialOverlayCapacity = 4096;
        constexpr double Pi = 3.141592653589793;
        // Most windings a coil is drawn with, and segments per winding.
        constexpr uint32_t MaxCoilTurns = 64;
        constexpr uint32_t CoilSegmentsPerTurn = 12;

        struct DebugViewConstants
        {
            float Splits[4];
            float DepthA;
            float DepthB;
            uint32_t Orthographic;
            uint32_t Mode;
            uint32_t CascadeCount;
        };

        struct OutlineConstants
        {
            float Color[4];
            int32_t Radius;
        };

        glm::dvec3 anyPerpendicular(const glm::dvec3& axis)
        {
            const glm::dvec3 other = std::fabs(axis.x) < 0.9 ? glm::dvec3(1.0, 0.0, 0.0) : glm::dvec3(0.0, 1.0, 0.0);
            return glm::normalize(glm::cross(axis, other));
        }
    }

    uint32_t encodeEntityId(Entity entity)
    {
        return entity == NullEntity ? 0u : static_cast<uint32_t>(entt::to_integral(entity)) + 1u;
    }

    Entity decodeEntityId(uint32_t value)
    {
        return value == 0 ? NullEntity : static_cast<Entity>(value - 1u);
    }

    void OverlayBatch::Clear()
    {
        Tested.clear();
        OnTop.clear();
        Dropped = 0;
    }

    OverlayBuilder::OverlayBuilder(OverlayBatch& batch, const glm::dmat4& viewProjection, uint32_t width, uint32_t height, double pixelScale)
        : mBatch(batch), mViewProjection(viewProjection), mWidth(static_cast<double>(std::max<uint32_t>(width, 1))), mHeight(static_cast<double>(std::max<uint32_t>(height, 1))), mPixelScale(std::isfinite(pixelScale) && pixelScale > 0.0 ? pixelScale : 1.0)
    {
    }

    void OverlayBuilder::SetEntity(Entity entity, bool highlighted)
    {
        mId = encodeEntityId(entity);
        mFlags = highlighted ? EntityIdHighlighted : 0u;
    }

    void OverlayBuilder::SetOnTop(bool onTop)
    {
        mOnTop = onTop;
    }

    bool OverlayBuilder::HasRoom(uint32_t vertices)
    {
        const std::vector<OverlayVertex>& list = mOnTop ? mBatch.OnTop : mBatch.Tested;
        if(list.size() + vertices > MaxOverlayVertices)
        {
            mBatch.Dropped += vertices;
            return false;
        }
        return true;
    }

    void OverlayBuilder::Push(const glm::dvec4& clip, const OverlayColor& color)
    {
        OverlayVertex vertex;
        vertex.Position[0] = static_cast<float>(clip.x);
        vertex.Position[1] = static_cast<float>(clip.y);
        vertex.Position[2] = static_cast<float>(clip.z);
        vertex.Position[3] = static_cast<float>(clip.w);
        std::copy(color.begin(), color.end(), vertex.Color);
        vertex.Id = mId;
        vertex.Flags = mFlags;
        (mOnTop ? mBatch.OnTop : mBatch.Tested).push_back(vertex);
    }

    bool OverlayBuilder::Project(const glm::dvec3& world, glm::dvec4& clip) const
    {
        clip = mViewProjection * glm::dvec4(world, 1.0);
        return std::isfinite(clip.x) && std::isfinite(clip.y) && std::isfinite(clip.z) && std::isfinite(clip.w);
    }

    void OverlayBuilder::ClipLine(const glm::dvec4& a, const glm::dvec4& b, const OverlayColor& color, double widthPixels)
    {
        //in pixels, y up
        const glm::dvec2 pa(a.x / a.w * 0.5 * mWidth, a.y / a.w * 0.5 * mHeight);
        const glm::dvec2 pb(b.x / b.w * 0.5 * mWidth, b.y / b.w * 0.5 * mHeight);
        glm::dvec2 along = pb - pa;
        const double length = glm::length(along);
        //a line seen end-on still shows as a dot of its width
        along = length > 1e-9 ? along / length : glm::dvec2(1.0, 0.0);
        //in picture pixels: at least one (or the width given, if less), so that a picture drawn smaller than it is shown
        //keeps its thin lines - they would cover no pixel centre at some places (the review of Phase 21)
        const double drawn = widthPixels * mPixelScale;
        const double floor = std::min(widthPixels, 1.0);
        const double width = drawn >= floor ? drawn : floor;
        const glm::dvec2 side = glm::dvec2(-along.y, along.x) * (0.5 * width);
        const glm::dvec2 cap = along * (0.5 * width);
        const auto corner = [this](const glm::dvec4& point, const glm::dvec2& offset)
        {
            return glm::dvec4(point.x + offset.x / (0.5 * mWidth) * point.w, point.y + offset.y / (0.5 * mHeight) * point.w, point.z, point.w);
        };
        if(!HasRoom(6))
        {
            return;
        }
        const glm::dvec4 a0 = corner(a, side - cap);
        const glm::dvec4 a1 = corner(a, -side - cap);
        const glm::dvec4 b0 = corner(b, side + cap);
        const glm::dvec4 b1 = corner(b, -side + cap);
        Push(a0, color);
        Push(a1, color);
        Push(b0, color);
        Push(b0, color);
        Push(a1, color);
        Push(b1, color);
    }

    void OverlayBuilder::Line(const glm::dvec3& a, const glm::dvec3& b, const OverlayColor& color, double widthPixels)
    {
        glm::dvec4 ca;
        glm::dvec4 cb;
        if(!Project(a, ca) || !Project(b, cb))
        {
            return;
        }
        //Cut at the near plane (clip z = 0), where w is still positive; a line wholly behind it is not drawn.
        //The margin keeps the cut point's w above MinClipW in an orthographic view too (there w is 1).
        if(ca.z < 0.0 && cb.z < 0.0)
        {
            return;
        }
        if(ca.z < 0.0)
        {
            ca = glm::mix(ca, cb, ca.z / (ca.z - cb.z));
            ca.z = 0.0;
        }
        else if(cb.z < 0.0)
        {
            cb = glm::mix(cb, ca, cb.z / (cb.z - ca.z));
            cb.z = 0.0;
        }
        if(!(ca.w > MinClipW) || !(cb.w > MinClipW))
        {
            return;
        }
        ClipLine(ca, cb, color, widthPixels);
    }

    void OverlayBuilder::Polyline(std::span<const glm::dvec3> points, bool closed, const OverlayColor& color, double widthPixels)
    {
        for(uint64_t i = 0; i + 1 < points.size(); ++i)
        {
            Line(points[i], points[i + 1], color, widthPixels);
        }
        if(closed && points.size() > 2)
        {
            Line(points.back(), points.front(), color, widthPixels);
        }
    }

    void OverlayBuilder::Corner(const glm::dvec4& center, double dxPixels, double dyPixels, const OverlayColor& color)
    {
        Push(glm::dvec4(center.x + (dxPixels * mPixelScale) / (0.5 * mWidth) * center.w, center.y + (dyPixels * mPixelScale) / (0.5 * mHeight) * center.w, center.z, center.w), color);
    }

    void OverlayBuilder::Disc(const glm::dvec3& center, double radiusPixels, const OverlayColor& color)
    {
        constexpr uint32_t Segments = 16;
        glm::dvec4 clip;
        if(!Project(center, clip) || !(clip.w > MinClipW) || clip.z < 0.0 || !HasRoom(Segments * 3))
        {
            return;
        }
        for(uint32_t i = 0; i < Segments; ++i)
        {
            const double a0 = 2.0 * Pi * static_cast<double>(i) / Segments;
            const double a1 = 2.0 * Pi * static_cast<double>(i + 1) / Segments;
            Corner(clip, 0.0, 0.0, color);
            Corner(clip, radiusPixels * std::cos(a0), radiusPixels * std::sin(a0), color);
            Corner(clip, radiusPixels * std::cos(a1), radiusPixels * std::sin(a1), color);
        }
    }

    void OverlayBuilder::Ring(const glm::dvec3& center, double radiusPixels, const OverlayColor& color, double widthPixels)
    {
        constexpr uint32_t Segments = 24;
        glm::dvec4 clip;
        if(!Project(center, clip) || !(clip.w > MinClipW) || clip.z < 0.0 || !HasRoom(Segments * 6))
        {
            return;
        }
        //the stroke at least one picture pixel wide, as a line's (in the sizes given: Corner scales them)
        const double floor = std::min(widthPixels, 1.0);
        const double stroke = widthPixels * mPixelScale >= floor ? widthPixels : floor / mPixelScale;
        const double inner = std::max(radiusPixels - 0.5 * stroke, 0.0);
        const double outer = radiusPixels + 0.5 * stroke;
        for(uint32_t i = 0; i < Segments; ++i)
        {
            const double a0 = 2.0 * Pi * static_cast<double>(i) / Segments;
            const double a1 = 2.0 * Pi * static_cast<double>(i + 1) / Segments;
            const double c0 = std::cos(a0);
            const double s0 = std::sin(a0);
            const double c1 = std::cos(a1);
            const double s1 = std::sin(a1);
            Corner(clip, inner * c0, inner * s0, color);
            Corner(clip, outer * c0, outer * s0, color);
            Corner(clip, outer * c1, outer * s1, color);
            Corner(clip, inner * c0, inner * s0, color);
            Corner(clip, outer * c1, outer * s1, color);
            Corner(clip, inner * c1, inner * s1, color);
        }
    }

    void OverlayBuilder::Square(const glm::dvec3& center, double halfSizePixels, const OverlayColor& color, bool diamond)
    {
        glm::dvec4 clip;
        if(!Project(center, clip) || !(clip.w > MinClipW) || clip.z < 0.0 || !HasRoom(6))
        {
            return;
        }
        const double h = halfSizePixels;
        if(diamond)
        {
            Corner(clip, -h, 0.0, color);
            Corner(clip, 0.0, -h, color);
            Corner(clip, h, 0.0, color);
            Corner(clip, -h, 0.0, color);
            Corner(clip, h, 0.0, color);
            Corner(clip, 0.0, h, color);
            return;
        }
        Corner(clip, -h, -h, color);
        Corner(clip, h, -h, color);
        Corner(clip, h, h, color);
        Corner(clip, -h, -h, color);
        Corner(clip, h, h, color);
        Corner(clip, -h, h, color);
    }

    void OverlayBuilder::GroundSymbol(const glm::dvec3& center, double sizePixels, const OverlayColor& color, double widthPixels)
    {
        // Six screen-space line segments (1 stem + 1 horizontal bar + 4 diagonal hatches) = 36 vertices.
        constexpr uint32_t GroundSymbolVertices = 6 * 6;
        glm::dvec4 clip;
        if(!Project(center, clip) || !(clip.w > MinClipW) || clip.z < 0.0 || !HasRoom(GroundSymbolVertices))
        {
            return;
        }
        const auto offset = [this, &clip](double dxPixels, double dyPixels)
        {
            return glm::dvec4(clip.x + (dxPixels * mPixelScale) / (0.5 * mWidth) * clip.w, clip.y + (dyPixels * mPixelScale) / (0.5 * mHeight) * clip.w, clip.z, clip.w);
        };
        const double s = sizePixels;
        const double stemTop = -0.45 * s;
        const double barY = -1.25 * s;
        // Short stem starting just below the attachment center so the joint center remains unobstructed and pickable.
        ClipLine(offset(0.0, stemTop), offset(0.0, barY), color, widthPixels);
        // Horizontal ground bar.
        ClipLine(offset(-s, barY), offset(s, barY), color, widthPixels + 0.5);
        // Four 45-degree hatch strokes below the bar.
        const double hatch = 0.45 * s;
        for(uint32_t i = 0; i < 4; ++i)
        {
            const double x = (-0.75 + 0.5 * static_cast<double>(i)) * s;
            ClipLine(offset(x, barY), offset(x - hatch, barY - hatch), color, widthPixels);
        }
    }

    void OverlayBuilder::Arrow(const glm::dvec3& a, const glm::dvec3& b, const OverlayColor& color, double widthPixels, double headPixels)
    {
        Line(a, b, color, widthPixels);
        glm::dvec4 ca;
        glm::dvec4 cb;
        if(!Project(a, ca) || !Project(b, cb) || !(ca.w > MinClipW) || !(cb.w > MinClipW) || cb.z < 0.0 || !HasRoom(3))
        {
            return;
        }
        const glm::dvec2 pa(ca.x / ca.w * 0.5 * mWidth, ca.y / ca.w * 0.5 * mHeight);
        const glm::dvec2 pb(cb.x / cb.w * 0.5 * mWidth, cb.y / cb.w * 0.5 * mHeight);
        glm::dvec2 along = pb - pa;
        const double length = glm::length(along);
        if(!(length > 1e-9))
        {
            return;
        }
        along /= length;
        const glm::dvec2 side(-along.y, along.x);
        const glm::dvec2 base = -along * headPixels;
        Corner(cb, along.x * 0.5 * widthPixels, along.y * 0.5 * widthPixels, color);
        Corner(cb, base.x + side.x * 0.4 * headPixels, base.y + side.y * 0.4 * headPixels, color);
        Corner(cb, base.x - side.x * 0.4 * headPixels, base.y - side.y * 0.4 * headPixels, color);
    }

    void OverlayBuilder::Circle(const glm::dvec3& center, const glm::dvec3& normal, double radius, const OverlayColor& color, double widthPixels, uint32_t segments)
    {
        const double length = glm::length(normal);
        if(!(length > 0.0) || !(radius > 0.0))
        {
            return;
        }
        const uint32_t count = std::clamp<uint32_t>(segments, 3, 256);
        const glm::dvec3 axis = normal / length;
        const glm::dvec3 u = anyPerpendicular(axis);
        const glm::dvec3 v = glm::cross(axis, u);
        glm::dvec3 previous = center + radius * u;
        for(uint32_t i = 1; i <= count; ++i)
        {
            const double angle = 2.0 * Pi * static_cast<double>(i) / count;
            const glm::dvec3 point = center + radius * (std::cos(angle) * u + std::sin(angle) * v);
            Line(previous, point, color, widthPixels);
            previous = point;
        }
    }

    void OverlayBuilder::Coil(const glm::dvec3& a, const glm::dvec3& b, double radius, uint32_t turns, const OverlayColor& color, double widthPixels)
    {
        const glm::dvec3 span = b - a;
        const double length = glm::length(span);
        if(!(length > 0.0) || !std::isfinite(length))
        {
            return;
        }
        const glm::dvec3 axis = span / length;
        const glm::dvec3 u = anyPerpendicular(axis);
        const glm::dvec3 v = glm::cross(axis, u);
        //straight ends of a tenth of the length each, the windings between them
        const glm::dvec3 start = a + 0.1 * span;
        const glm::dvec3 end = a + 0.9 * span;
        const uint32_t windings = std::clamp<uint32_t>(turns, 1, MaxCoilTurns);
        const uint32_t segments = windings * CoilSegmentsPerTurn;
        Line(a, start, color, widthPixels);
        glm::dvec3 previous = start;
        for(uint32_t i = 1; i <= segments; ++i)
        {
            const double t = static_cast<double>(i) / segments;
            const double angle = 2.0 * Pi * windings * t;
            //the windings leave the axis and return to it within a quarter turn
            const double envelope = std::min(1.0, 4.0 * windings * std::min(t, 1.0 - t));
            const glm::dvec3 point = start + (end - start) * t + radius * envelope * (std::cos(angle) * u + std::sin(angle) * v);
            Line(previous, point, color, widthPixels);
            previous = point;
        }
        Line(previous, end, color, widthPixels);
        Line(end, b, color, widthPixels);
    }

    void OverlayBuilder::Triangle(const glm::dvec3& a, const glm::dvec3& b, const glm::dvec3& c, const OverlayColor& color)
    {
        glm::dvec4 ca;
        glm::dvec4 cb;
        glm::dvec4 cc;
        //the device clips a triangle against the near plane itself: clip coordinates go to it as they are
        if(!Project(a, ca) || !Project(b, cb) || !Project(c, cc) || !HasRoom(3))
        {
            return;
        }
        Push(ca, color);
        Push(cb, color);
        Push(cc, color);
    }

    double OverlayBuilder::GetPixelSize(const glm::dvec3& at) const
    {
        glm::dvec4 clip;
        if(!Project(at, clip) || !(clip.w > MinClipW))
        {
            return 0.0;
        }
        //the point one pixel above, at the same depth, back in the world
        const glm::dmat4 inverse = glm::inverse(mViewProjection);
        const glm::dvec4 above = inverse * glm::dvec4(clip.x, clip.y + 2.0 / mHeight * clip.w, clip.z, clip.w);
        const double size = glm::length(glm::dvec3(above) / above.w - at) * mPixelScale;
        return std::isfinite(size) ? size : 0.0;
    }

    EntityIdPass::EntityIdPass(nvrhi::IDevice* device, ShaderLibrary& shaders, const SceneFrame* frame)
        : GeometryPass(std::string(EntityIdPassName), device, shaders, "entityid.frag", frame)
    {
        Write(EntityIdTargetName);
        UseDepth(DepthTargetName, true);
    }

    bool EntityIdPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        //what the pre-pass left as the nearest surface, then the blended surfaces in front of it (far to near)
        PipelineOptions options;
        options.DepthWrite = false;
        options.DepthFunc = nvrhi::ComparisonFunc::LessOrEqual;
        return Draw(graph, commandList, GetFrame().Opaque, options) && Draw(graph, commandList, GetFrame().Blended, options);
    }

    DebugViewPass::DebugViewPass(std::string name, nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view input, Mode mode)
        : FullscreenPass(std::move(name), device, shaders, "debugview.frag", {std::string(input)}, OutputTargetName, sizeof(DebugViewConstants), false), mMode(mode)
    {
    }

    bool DebugViewPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        DebugViewConstants constants = {};
        for(int32_t i = 0; i < 4; ++i)
        {
            constants.Splits[i] = Splits[i];
        }
        //depth to distance along the view, as the occlusion passes do
        constants.DepthA = Projection[2][2];
        constants.DepthB = Projection[3][2];
        constants.Orthographic = Orthographic ? 1u : 0u;
        constants.Mode = static_cast<uint32_t>(mMode);
        constants.CascadeCount = CascadeCount;
        return Draw(graph, commandList, &constants);
    }

    DebugIdPass::DebugIdPass(nvrhi::IDevice* device, ShaderLibrary& shaders)
        : FullscreenPass(std::string(DebugIdPassName), device, shaders, "debugids.frag", {std::string(EntityIdTargetName)}, OutputTargetName, 0, false)
    {
    }

    bool DebugIdPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        return Draw(graph, commandList, nullptr);
    }

    OverlayPass::OverlayPass(nvrhi::IDevice* device, ShaderLibrary& shaders, bool ids, OverlayPass* source)
        : RenderPass(std::string(ids ? OverlayIdPassName : OverlayPassName)), mDevice(device), mIds(ids), mSource(source)
    {
        addEngineShaders(shaders);
        mVertexShader = shaders.GetShader("overlay.vert", nvrhi::ShaderType::Vertex);
        mFragmentShader = shaders.GetShader(ids ? "overlayid.frag" : "overlay.frag", nvrhi::ShaderType::Pixel);
        nvrhi::VertexAttributeDesc attributes[3];
        attributes[0].name = "POSITION";
        attributes[0].format = nvrhi::Format::RGBA32_FLOAT;
        attributes[0].offset = offsetof(OverlayVertex, Position);
        attributes[1].name = "COLOR";
        attributes[1].format = nvrhi::Format::RGBA8_UNORM;
        attributes[1].offset = offsetof(OverlayVertex, Color);
        attributes[2].name = "PICK";
        attributes[2].format = nvrhi::Format::RG32_UINT;
        attributes[2].offset = offsetof(OverlayVertex, Id);
        for(nvrhi::VertexAttributeDesc& attribute : attributes)
        {
            attribute.bufferIndex = 0;
            attribute.elementStride = sizeof(OverlayVertex);
        }
        if(mVertexShader != nullptr)
        {
            mInputLayout = device->createInputLayout(attributes, 3, mVertexShader);
        }
        Write(ids ? EntityIdTargetName : OutputTargetName);
        UseDepth(DepthTargetName, true);
    }

    void OverlayPass::SetBatch(const OverlayBatch* batch)
    {
        mBatch = batch;
    }

    bool OverlayPass::Upload(nvrhi::ICommandList* commandList)
    {
        mTestedCount = 0;
        mOnTopCount = 0;
        if(mBatch == nullptr)
        {
            return true;
        }
        const uint32_t tested = static_cast<uint32_t>(std::min<uint64_t>(mBatch->Tested.size(), MaxOverlayVertices)) / 3 * 3;
        const uint32_t onTop = static_cast<uint32_t>(std::min<uint64_t>(mBatch->OnTop.size(), MaxOverlayVertices)) / 3 * 3;
        const uint32_t count = tested + onTop;
        if(count == 0)
        {
            return true;
        }
        if(count > mCapacity)
        {
            uint32_t capacity = std::max(mCapacity, InitialOverlayCapacity);
            while(capacity < count)
            {
                capacity *= 2;  //ends: count is at most 2 * MaxOverlayVertices
            }
            nvrhi::BufferDesc desc;
            desc.byteSize = static_cast<uint64_t>(capacity) * sizeof(OverlayVertex);
            desc.isVertexBuffer = true;
            desc.debugName = "overlay vertices";
            desc.initialState = nvrhi::ResourceStates::VertexBuffer;
            desc.keepInitialState = true;
            nvrhi::BufferHandle buffer = mDevice->createBuffer(desc);
            if(buffer == nullptr)
            {
                logError("render", "cannot create the overlay's vertex buffer for {} vertices", capacity);
                return false;
            }
            mBuffer = buffer;
            mCapacity = capacity;
        }
        if(tested != 0)
        {
            commandList->writeBuffer(mBuffer, mBatch->Tested.data(), static_cast<uint64_t>(tested) * sizeof(OverlayVertex), 0);
        }
        if(onTop != 0)
        {
            commandList->writeBuffer(mBuffer, mBatch->OnTop.data(), static_cast<uint64_t>(onTop) * sizeof(OverlayVertex), static_cast<uint64_t>(tested) * sizeof(OverlayVertex));
        }
        mTestedCount = tested;
        mOnTopCount = onTop;
        return true;
    }

    nvrhi::IGraphicsPipeline* OverlayPass::GetPipeline(nvrhi::IFramebuffer* framebuffer, bool depthTest)
    {
        const nvrhi::FramebufferInfo& info = framebuffer->getFramebufferInfo();
        if(mTestedPipeline == nullptr || !(mPipelineInfo == info))
        {
            if(mVertexShader == nullptr || mFragmentShader == nullptr || mInputLayout == nullptr)
            {
                logError("render", "pass '{}' has no shaders", GetName());
                return nullptr;
            }
            nvrhi::GraphicsPipelineDesc desc;
            desc.primType = nvrhi::PrimitiveType::TriangleList;
            desc.inputLayout = mInputLayout;
            desc.VS = mVertexShader;
            desc.PS = mFragmentShader;
            desc.renderState.rasterState.cullMode = nvrhi::RasterCullMode::None;
            desc.renderState.rasterState.depthClipEnable = true;
            desc.renderState.depthStencilState.depthWriteEnable = false;
            desc.renderState.depthStencilState.depthFunc = nvrhi::ComparisonFunc::LessOrEqual;
            desc.renderState.depthStencilState.stencilEnable = false;
            if(!mIds)
            {
                nvrhi::BlendState::RenderTarget blend;
                blend.blendEnable = true;
                blend.srcBlend = nvrhi::BlendFactor::SrcAlpha;
                blend.destBlend = nvrhi::BlendFactor::InvSrcAlpha;
                blend.srcBlendAlpha = nvrhi::BlendFactor::Zero;
                blend.destBlendAlpha = nvrhi::BlendFactor::One;
                desc.renderState.blendState.targets[0] = blend;
            }
            desc.renderState.depthStencilState.depthTestEnable = true;
            mTestedPipeline = mDevice->createGraphicsPipeline(desc, info);
            desc.renderState.depthStencilState.depthTestEnable = false;
            mOnTopPipeline = mDevice->createGraphicsPipeline(desc, info);
            mPipelineInfo = info;
            if(mTestedPipeline == nullptr || mOnTopPipeline == nullptr)
            {
                logError("render", "cannot create the pipelines of pass '{}'", GetName());
                mTestedPipeline = nullptr;
                mOnTopPipeline = nullptr;
                return nullptr;
            }
        }
        return depthTest ? mTestedPipeline : mOnTopPipeline;
    }

    bool OverlayPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        //the color pass fills the buffer; the pass into "entityid" draws what it holds
        if(mSource == nullptr && !Upload(commandList))
        {
            return false;
        }
        const OverlayPass& holder = mSource != nullptr ? *mSource : *this;
        if(holder.mTestedCount + holder.mOnTopCount == 0)
        {
            return true;
        }
        nvrhi::IFramebuffer* framebuffer = graph.GetFramebuffer(*this);
        if(framebuffer == nullptr)
        {
            logError("render", "pass '{}' has no framebuffer", GetName());
            return false;
        }
        nvrhi::GraphicsState state;
        state.framebuffer = framebuffer;
        state.viewport.addViewportAndScissorRect(nvrhi::Viewport(static_cast<float>(graph.GetWidth()), static_cast<float>(graph.GetHeight())));
        state.vertexBuffers.resize(1);
        state.vertexBuffers[0] = nvrhi::VertexBufferBinding().setBuffer(holder.mBuffer).setSlot(0).setOffset(0);
        const uint32_t counts[2] = {holder.mTestedCount, holder.mOnTopCount};
        const uint32_t starts[2] = {0, holder.mTestedCount};
        for(uint32_t part = 0; part < 2; ++part)
        {
            if(counts[part] == 0)
            {
                continue;
            }
            state.pipeline = GetPipeline(framebuffer, part == 0);
            if(state.pipeline == nullptr)
            {
                return false;
            }
            commandList->setGraphicsState(state);
            nvrhi::DrawArguments arguments;
            arguments.vertexCount = counts[part];
            arguments.startVertexLocation = starts[part];
            commandList->draw(arguments);
        }
        return true;
    }

    OutlinePass::OutlinePass(nvrhi::IDevice* device, ShaderLibrary& shaders)
        : FullscreenPass(std::string(OutlinePassName), device, shaders, "outline.frag", {std::string(EntityIdTargetName)}, OutputTargetName, sizeof(OutlineConstants), false)
    {
    }

    bool OutlinePass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        OutlineConstants constants = {};
        for(int32_t i = 0; i < 4; ++i)
        {
            constants.Color[i] = Color[i];
        }
        constants.Radius = std::clamp(Radius, 1, 3);
        return Draw(graph, commandList, &constants);
    }
}
