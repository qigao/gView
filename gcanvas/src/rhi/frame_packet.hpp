#pragma once
#include "span.hpp"
#include "stencil_config.hpp"
#include <cstdint>

namespace gcanvas::rhi
{

struct TextureHandle
{
    uint32_t index = 0;
    uint32_t generation = 0;
    bool operator==(const TextureHandle &other) const noexcept
    {
        return index == other.index && generation == other.generation;
    }
};

struct ShaderHandle
{
    uint16_t index = 0;
    uint16_t generation = 0;
    bool operator==(const ShaderHandle &other) const noexcept
    {
        return index == other.index && generation == other.generation;
    }
};

// Bridges context.hpp Straight RGBA fragment ABI to Premultiplied/Additive targets
enum class BlendMode : uint8_t
{
    StraightOverPremul = 0,     // RGB: (SrcAlpha, 1-SrcAlpha), A: (One, 1-SrcAlpha)
    StraightOverCanvasAdditive, // RGB: (SrcAlpha, 1-SrcAlpha), A: additive target semantics
    AssociatedLayerComposite,   // RGB & A: (One, 1-SrcAlpha) for premultiplied offscreen layers
    SrcCopy                     // Separable Gaussian filter passes
};

enum class VertexLayout : uint8_t
{
    AnalyticInstance = 0,
    StandardImageInstance,
    MsdfGlyphVertex,
    PathPositionOnly,
    MaterialQuadVertex
};

enum class PixelFormat : uint8_t
{
    RGBA8_UNorm = 0,
    BGRA8_UNorm,
    R8_UNorm,
    RGBA16_Float
};

enum class LoadAction : uint8_t
{
    Clear = 0,
    Load
};

struct UnpackedPipelineKey
{
    ShaderHandle shader{};
    BlendMode blend_mode = BlendMode::StraightOverPremul;
    VertexLayout vertex_layout = VertexLayout::AnalyticInstance;
    StencilPreset stencil_preset = StencilPreset::Disabled;
    bool clip_active = false;
    PixelFormat target_format = PixelFormat::RGBA8_UNorm;
    uint8_t sample_count = 1;
};

struct PipelineKey
{
    uint64_t value = 0;

    static constexpr PipelineKey pack(const UnpackedPipelineKey &k) noexcept
    {
        uint64_t v = 0;
        v |= (uint64_t(k.shader.index) << 48);
        v |= (uint64_t(k.shader.generation) << 32);
        v |= (uint64_t(k.blend_mode) << 28);
        v |= (uint64_t(k.vertex_layout) << 24);
        v |= (uint64_t(k.stencil_preset) << 16);
        v |= (uint64_t(k.clip_active ? 1U : 0U) << 15);
        v |= (uint64_t(k.target_format) << 8);
        v |= uint64_t(k.sample_count);
        return {v};
    }

    static constexpr UnpackedPipelineKey unpack(PipelineKey key) noexcept
    {
        UnpackedPipelineKey k{};
        k.shader.index = static_cast<uint16_t>((key.value >> 48) & 0xFFFFU);
        k.shader.generation = static_cast<uint16_t>((key.value >> 32) & 0xFFFFU);
        k.blend_mode = static_cast<BlendMode>((key.value >> 28) & 0xFU);
        k.vertex_layout = static_cast<VertexLayout>((key.value >> 24) & 0xFU);
        k.stencil_preset = static_cast<StencilPreset>((key.value >> 16) & 0xFFU);
        k.clip_active = ((key.value >> 15) & 0x1U) != 0;
        k.target_format = static_cast<PixelFormat>((key.value >> 8) & 0x7FU);
        k.sample_count = static_cast<uint8_t>(key.value & 0xFFU);
        return k;
    }

    bool operator==(const PipelineKey &other) const noexcept
    {
        return value == other.value;
    }
};

struct RectI
{
    int32_t x = 0, y = 0, width = 0, height = 0;
    bool operator==(const RectI &other) const noexcept
    {
        return x == other.x && y == other.y && width == other.width && height == other.height;
    }
};

struct DrawBatch
{
    uint32_t first_instance = 0;
    uint32_t command_index = 0; // Backend command metadata, in recording order
    uint32_t material_index = 0; // One-based index into the frame's material snapshots
    uint32_t stencil_reference = 0;
    float offset_x = 0;
    float offset_y = 0;
    PipelineKey pipeline{};
    RectI scissor{}; // Physical pixel coordinates, top-left origin (0, 0)
    uint32_t texture_binding = 0; // One-based frame-local binding, zero for no image
    uint32_t uniform_byte_offset = 0;
    uint32_t vertex_byte_offset = 0;
    uint32_t index_count = 0;
    uint32_t instance_count = 1;
};

struct RenderPassCmd
{
    uint32_t layer_depth = 0; // Zero denotes the root surface
    LoadAction load_action = LoadAction::Clear;
    bool preserve_color_on_store = false;
    bool preserve_stencil_on_store = false;
    bool load_stencil = false;
    Span<const DrawBatch> batches;
};

struct FramePacket
{
    Span<const uint8_t> primitive_bytes; // Compact analytic instances and glyph vertices
    Span<const uint8_t> vertex_bytes;
    Span<const uint8_t> uniform_bytes;

    Span<const RenderPassCmd> passes;
};

} // namespace gcanvas::rhi
