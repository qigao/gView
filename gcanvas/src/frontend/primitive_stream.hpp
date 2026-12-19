#pragma once

#include "../rhi/frame_packet.hpp"
#include <array>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

namespace gcanvas::frontend
{
using Float4 = std::array<float, 4>;
struct alignas(16) PassGlobals
{
    Float4 viewport, scale_bias, origin{};
    PassGlobals(float width, float height, bool flip_y)
        : viewport{width, height, 1 / width, 1 / height},
          scale_bias{2 / width, (flip_y ? -2.f : 2.f) / height, -1, flip_y ? 1.f : -1.f}
    {
    }
};
struct alignas(16) AnalyticParams
{
    Float4 flags{1, 0, 0, 0}, mask_uv{};
};
struct alignas(16) AnalyticInstance
{
    Float4 rect, radii, linear{1, 0, 0, 1}, translation_style{}, fill{}, stroke{};
};
struct alignas(16) GlyphVertex
{
    Float4 pos_uv, color, params, inset_shift{}, cell{};
};
static_assert(sizeof(PassGlobals) == 48 && sizeof(AnalyticParams) == 32);
static_assert(sizeof(AnalyticInstance) == 96 && sizeof(GlyphVertex) == 80);

struct Primitive
{
    Float4 top, bottom, uv, color, radii;
    float range = 0;
};

class PrimitiveStream
{
    std::vector<std::uint8_t> bytes_;
    float hx_ = 0, hy_ = 0;
    template <class T> void push(const T &data)
    {
        const auto cursor = bytes_.size();
        if (cursor > (std::numeric_limits<std::uint32_t>::max)() - sizeof(T))
            throw std::length_error("Primitive stream exceeds addressable size");
        bytes_.resize(cursor + sizeof(T));
        std::memcpy(bytes_.data() + cursor, &data, sizeof(T));
    }

  public:
    void reset(int width, int height)
    {
        bytes_.clear();
        hx_ = width * .5f;
        hy_ = height * .5f;
    }
    rhi::Span<const std::uint8_t> bytes() const
    {
        return {bytes_.data(), bytes_.size()};
    }
    std::uint32_t offset() const
    {
        return static_cast<std::uint32_t>(bytes_.size());
    }
    void truncate(std::size_t size)
    {
        bytes_.resize(size);
    }
    void append(const Primitive &q)
    {
        const float x0 = (q.top[0] + 1) * hx_, y0 = (q.top[1] + 1) * hy_;
        if (q.range <= 0)
        {
            const float x1 = (q.bottom[2] + 1) * hx_, y1 = (q.bottom[3] + 1) * hy_;
            AnalyticInstance instance{
                {(x0 + x1) * .5f, (y0 + y1) * .5f, (x1 - x0) * .5f, (y1 - y0) * .5f}, q.radii};
            instance.fill = q.color;
            push(instance);
            return;
        }
        // Emit two triangles. Arbitrary glyph transforms retain all four corners.
        std::array<GlyphVertex, 6> vertices{};
        constexpr int corners[] = {0, 1, 2, 2, 1, 3};
        for (int i = 0; i < 6; ++i)
        {
            const auto &edge = (corners[i] & 2) ? q.bottom : q.top;
            const int col = (corners[i] & 1) * 2;
            vertices[i] = {{(edge[col] + 1) * hx_, (edge[col + 1] + 1) * hy_, q.uv[col],
                            q.uv[(corners[i] & 2) + 1]},
                           q.color,
                           {q.range, 0, 0, 0},
                           {},
                           q.uv};
        }
        push(vertices);
    }

    // Split only contiguous paint ranges. Mask and material records have their
    // own layouts even when their leading fields resemble a plain rectangle.
    template <class Record, class Emit>
    void pack_native(const Record *storage, rhi::DrawBatch batch, rhi::ShaderHandle rect,
                     rhi::ShaderHandle text, Emit emit)
    {
        const auto key = rhi::PipelineKey::unpack(batch.pipeline);
        if (batch.material_index || key.stencil_preset != rhi::StencilPreset::Disabled)
        {
            emit(batch);
            return;
        }
        const auto paint = [](const Record &q) {
            if (q.effects.reserved != 0 || q.shadow_blur_x != 0)
                return -2;
            if (q.effects.is_msdf > 0 && q.sampler_index >= 0)
                return int(q.sampler_index);
            if (q.sampler_index < 0 && q.line_width[0] == 0 &&
                q.vertices[0].get_y() == q.vertices[1].get_y() &&
                q.vertices[0].get_x() == q.vertices[2].get_x() &&
                q.vertices[3].get_x() > q.vertices[0].get_x() &&
                q.vertices[3].get_y() > q.vertices[0].get_y())
                return -1;
            return -2;
        };
        const auto end = batch.first_instance + batch.instance_count;
        for (auto at = batch.first_instance; at < end;)
        {
            const int kind = paint(storage[at]);
            auto run = batch;
            run.first_instance = at;
            run.vertex_byte_offset = offset();
            do
            {
                const auto &q = storage[at++];
                if (kind == -2)
                    continue;
                const auto pair = [](const auto &a, const auto &b) {
                    return Float4{a.get_x(), a.get_y(), b.get_x(), b.get_y()};
                };
                const auto &radius = q.border_radius;
                append({pair(q.vertices[0], q.vertices[1]),
                        pair(q.vertices[2], q.vertices[3]),
                        pair(q.uvs[0], q.uvs[1]),
                        {q.color.rf(), q.color.gf(), q.color.bf(), q.color.af()},
                        {radius[2], radius[0], radius[1], radius[3]},
                        q.effects.is_msdf});
            } while (at < end && paint(storage[at]) == kind);
            run.instance_count = at - run.first_instance;
            if (kind != -2)
            {
                auto packed = key;
                packed.shader = kind < 0 ? rect : text;
                packed.vertex_layout = kind < 0 ? rhi::VertexLayout::AnalyticInstance
                                                : rhi::VertexLayout::MsdfGlyphVertex;
                run.pipeline = rhi::PipelineKey::pack(packed);
                run.texture_binding = static_cast<std::uint32_t>(kind + 1);
                run.index_count = 0;
            }
            emit(run);
        }
    }
};
} // namespace gcanvas::frontend
