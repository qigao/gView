#pragma once

#include "../frontend/primitive_stream.hpp"
#include "../shaders/generated/packet_shaders.hpp"
#include "gcanvas/context.hpp"
#include "rhi_device.hpp"
#include <memory>
#include <stdexcept>
#include <vector>

namespace gcanvas::rhi
{
class ContextSurface final : public SurfaceTarget
{
    Context &context_;

  public:
    explicit ContextSurface(Context &context) : context_(context)
    {
    }
    uint32_t width() const noexcept override
    {
        return context_.get_width();
    }
    uint32_t height() const noexcept override
    {
        return context_.get_height();
    }
    void resize(uint32_t width, uint32_t height) override
    {
        context_.resize_context(width, height);
    }
    void setVsync(bool enabled) override
    {
        context_.set_vsync(enabled);
    }
    void present() override
    {
        context_.present_frame();
    }
};

// Internal packet resources have independent lifetimes from public Image
// objects. Slot zero denotes a null binding. Shader assets have static storage.
template <class Texture> class PacketDevice : public BackendDevice
{
    struct Slot
    {
        std::unique_ptr<Texture> texture;
        uint32_t generation = 1;
    };
    std::vector<Slot> textures;
    std::vector<CompiledShaderAsset> shaders;
    uint64_t epoch_ = 1;
    virtual void upload_packet_texture(Texture &image) = 0;
    virtual void abandon_packet_texture(Texture &) noexcept
    {
    }
    virtual void encode_packet(const FramePacket &, SurfaceTarget &) = 0;

  protected:
    DeviceLimits device_limits_{};
    frontend::PrimitiveStream primitives_;
    ShaderHandle analytic_, glyph_;
    TextureHandle fallback_;
    PacketDevice()
    {
        analytic_ = registerShader(builtin::analytic_sdf);
        glyph_ = registerShader(builtin::msdf_text);
    }
    Texture &texture(TextureHandle id) const
    {
        if (!id.index || id.index > textures.size() || !textures[id.index - 1].texture ||
            id.generation != textures[id.index - 1].generation)
            throw std::logic_error("Expired texture handle");
        return *textures[id.index - 1].texture;
    }
    const CompiledShaderAsset &shader_asset(ShaderHandle id) const
    {
        if (!id.index || id.index > shaders.size() || id.generation != epoch_)
            throw std::logic_error("Expired shader handle");
        return shaders[id.index - 1];
    }
    void release_packet_textures() noexcept
    {
        for (auto &entry : textures)
            if (entry.texture)
            {
                entry.texture.reset();
                ++entry.generation;
            }
    }
    void submit(Context &context, const FramePacket &packet)
    {
        ContextSurface surface(context);
        if (!submitFrame(packet, surface))
            throw std::logic_error("Invalid packet surface");
    }

  public:
    uint64_t epoch() const noexcept override
    {
        return epoch_;
    }
    DeviceLimits limits() const noexcept override
    {
        return device_limits_;
    }
    TextureHandle createTexture(const TextureDesc &desc, Span<const uint8_t> pixels = {}) override
    {
        if (!desc.width || !desc.height || desc.width > device_limits_.max_texture_size ||
            desc.height > device_limits_.max_texture_size || desc.sample_count != 1 ||
            desc.needs_stencil || desc.is_render_target ||
            (desc.format != PixelFormat::RGBA8_UNorm && desc.format != PixelFormat::R8_UNorm))
            throw std::invalid_argument("Unsupported sampled texture descriptor");
        const int channels = desc.format == PixelFormat::R8_UNorm ? 1 : 4;
        const auto area = static_cast<uint64_t>(desc.width) * desc.height;
        if (area > (std::numeric_limits<size_t>::max)() / channels)
            throw std::length_error("Packet texture size overflow");
        const auto size = static_cast<size_t>(area) * channels;
        std::vector<uint8_t> clear;
        if (pixels.empty())
        {
            clear.resize(size);
            pixels = {clear.data(), size};
        }
        if (!pixels.data() || pixels.size() != size)
            throw std::invalid_argument("Invalid packet texture extent");
        auto image = std::make_unique<Texture>(desc.width, desc.height, channels, pixels.data(),
                                               size, ImageConfig{});
        upload_packet_texture(*image);
        uint32_t index = 0;
        while (index < textures.size() && textures[index].texture)
            ++index;
        if (index == textures.size())
            textures.emplace_back();
        textures[index].texture = std::move(image);
        return {index + 1, textures[index].generation};
    }
    void destroyTexture(TextureHandle id) noexcept override
    {
        if (!id.index || id.index > textures.size())
            return;
        auto &entry = textures[id.index - 1];
        if (entry.generation != id.generation || !entry.texture)
            return;
        entry.texture.reset();
        ++entry.generation;
    }
    ShaderHandle registerShader(const CompiledShaderAsset &asset) override
    {
        if (shaders.size() >= 65535 || epoch_ > 65535)
            throw std::length_error("Shader handle capacity exceeded");
        if (asset.spirv_vert.empty() || asset.spirv_frag.empty() || asset.glsl410_vert.empty() ||
            asset.glsl410_frag.empty() || asset.essl300_vert.empty() ||
            asset.essl300_frag.empty() || asset.wgsl_vert.empty() || asset.wgsl_frag.empty())
            throw std::invalid_argument("Missing renderer shader stage");
        shaders.push_back(asset);
        return {static_cast<uint16_t>(shaders.size()), static_cast<uint16_t>(epoch_)};
    }
    bool submitFrame(const FramePacket &packet, SurfaceTarget &surface) override
    {
        if (!surface.width() || !surface.height())
            return false;
        for (const auto &pass : packet.passes)
            for (const auto &draw : pass.batches)
            {
                const auto key = PipelineKey::unpack(draw.pipeline);
                if (!key.shader.generation)
                    continue;
                shader_asset(key.shader);
                const bool glyph = key.vertex_layout == VertexLayout::MsdfGlyphVertex;
                if ((!glyph && key.vertex_layout != VertexLayout::AnalyticInstance) ||
                    !(key.shader == (glyph ? glyph_ : analytic_)))
                    throw std::invalid_argument("Incompatible primitive shader and vertex layout");
                const auto stride =
                    glyph ? 6 * sizeof(frontend::GlyphVertex) : sizeof(frontend::AnalyticInstance);
                if (!packet.primitive_bytes.data() || draw.vertex_byte_offset % 16 != 0 ||
                    draw.vertex_byte_offset > packet.primitive_bytes.size() ||
                    draw.instance_count >
                        (packet.primitive_bytes.size() - draw.vertex_byte_offset) / stride)
                    throw std::out_of_range("Invalid primitive vertex range");
            }
        encode_packet(packet, surface);
        return true;
    }
    void notifyContextLost() noexcept override
    {
        ++epoch_;
        for (auto &entry : textures)
            if (entry.texture)
                abandon_packet_texture(*entry.texture);
        release_packet_textures();
        fallback_ = {};
        shaders.clear();
    }
};
} // namespace gcanvas::rhi
