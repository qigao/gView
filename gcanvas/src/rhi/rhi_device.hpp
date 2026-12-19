#pragma once
#include "frame_packet.hpp"
#include <string_view>

namespace gcanvas::rhi
{

struct DeviceLimits
{
    uint32_t max_texture_size = 4096;
    uint32_t uniform_offset_alignment = 256;
    uint32_t texture_row_alignment = 4; // 256 on WebGPU
    uint32_t frame_slots = 2;
    PixelFormat preferred_surface_format = PixelFormat::BGRA8_UNorm;
    bool supports_msaa_4x = true;
};

struct TextureDesc
{
    uint32_t width = 1;
    uint32_t height = 1;
    PixelFormat format = PixelFormat::RGBA8_UNorm;
    uint8_t sample_count = 1;
    bool is_render_target = false;
    bool needs_stencil = false;
};

struct CompiledShaderAsset
{
    Span<const uint32_t> spirv_vert;
    Span<const uint32_t> spirv_frag;
    std::string_view glsl410_vert;
    std::string_view glsl410_frag;
    std::string_view essl300_vert;
    std::string_view essl300_frag;
    std::string_view wgsl_vert;
    std::string_view wgsl_frag;
    uint32_t uniform_block_size = 0;
    uint8_t texture_slot_mask = 0;
};

class SurfaceTarget
{
  public:
    virtual ~SurfaceTarget() = default;
    virtual uint32_t width() const noexcept = 0;
    virtual uint32_t height() const noexcept = 0;
    virtual void resize(uint32_t width, uint32_t height) = 0;
    virtual void setVsync(bool enabled) = 0;
    virtual void present() = 0;
};

class BackendDevice
{
  public:
    virtual ~BackendDevice() = default;

    virtual uint64_t epoch() const noexcept = 0;
    virtual DeviceLimits limits() const noexcept = 0;

    virtual TextureHandle createTexture(const TextureDesc &desc,
                                        Span<const uint8_t> initial_pixels = {}) = 0;
    virtual void destroyTexture(TextureHandle handle) noexcept = 0;
    virtual ShaderHandle registerShader(const CompiledShaderAsset &asset) = 0;

    virtual bool submitFrame(const FramePacket &packet, SurfaceTarget &surface) = 0;

    // Invoked on real Android EGL_CONTEXT_LOST: invalidates driver handles without calling
    // glDelete*
    virtual void notifyContextLost() noexcept = 0;
};

} // namespace gcanvas::rhi
