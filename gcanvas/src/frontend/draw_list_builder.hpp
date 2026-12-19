#pragma once

#include "../rhi/frame_packet.hpp"
#include <algorithm>
#include <cstdint>
#include <stdexcept>

namespace gcanvas::frontend
{
struct PathDraw
{
    std::uint32_t instance_index;
    std::uint32_t mask_count;
    bool even_odd;
    std::uint32_t inset_sample_count = 0;
    std::uint32_t shifted_base_count = 0;
    std::uint32_t shifted_extra_count = 0;
    bool shifted_even_odd = false;
    std::uint32_t erosion_mask_count = 0;
    std::uint32_t erosion_sample_count = 0;
    std::uint32_t sample_offset_index = 0;
    std::uint32_t blur_sample_count = 0;
};

// GL uploads translated geometry for each tap. Vulkan reuses the mask and
// offsets the viewport. In both cases the same mask/cover ordering applies.
enum class SampleStorage
{
    Expanded,
    SharedMask
};

struct SampleOffset
{
    float x = 0;
    float y = 0;
};

// Stream directly into the active pass or append to a frame arena. The
// return value is the first unconsumed instance, including mask geometry.
template <class Offset, class Emit>
std::uint32_t emit_path(const PathDraw &path, SampleStorage storage, bool clipped, Offset offset,
                        Emit emit)
{
    using Op = rhi::StencilPreset;
    const bool expanded = storage == SampleStorage::Expanded;
    const auto mask = path.even_odd ? Op::PathMaskInvert : Op::PathMaskWrite;
    const auto shifted = path.shifted_even_odd ? Op::PathMaskInvert : Op::PathMaskWrite;
    rhi::DrawBatch batch;
    batch.index_count = 6;
    rhi::UnpackedPipelineKey key;
    key.clip_active = clipped;
    key.vertex_layout = rhi::VertexLayout::PathPositionOnly;
    const auto draw = [&](Op op, std::uint32_t first, std::uint32_t count) {
        key.stencil_preset = op;
        batch.pipeline = rhi::PipelineKey::pack(key);
        batch.first_instance = first;
        batch.instance_count = count;
        emit(batch);
    };
    const auto first = path.instance_index;
    const bool inset = path.inset_sample_count != 0;
    const auto samples = (std::max)({1U, path.inset_sample_count, path.erosion_sample_count,
                                     path.blur_sample_count});
    const auto base = inset ? first + path.mask_count : first;
    const auto masks = inset ? path.shifted_base_count + path.shifted_extra_count
                             : path.mask_count + path.erosion_mask_count;
    if (inset)
        draw(path.even_odd ? Op::InsetSourceInvert : Op::InsetSourceWrite, first, path.mask_count);
    for (std::uint32_t i = 0; i < samples; ++i)
    {
        if (!expanded && (inset || path.erosion_sample_count || path.blur_sample_count))
        {
            const auto delta = offset(path.sample_offset_index + i);
            batch.offset_x = delta.x;
            batch.offset_y = delta.y;
        }
        const auto start = expanded ? base + (masks + 1) * i : base;
        const auto cover = start + masks + (expanded ? 0 : i);
        if (inset)
        {
            draw(shifted, start, path.shifted_base_count);
            if (path.shifted_extra_count)
                draw(Op::PathMaskWrite, start + path.shifted_base_count, path.shifted_extra_count);
            draw(Op::InsetTapCoverAndClear, cover, 1);
            draw(Op::PathMaskCarve, start, masks);
        }
        else
        {
            draw(mask, start, path.mask_count);
            if (path.erosion_mask_count)
                draw(Op::PathMaskCarve, start + path.mask_count, path.erosion_mask_count);
            draw(Op::PathCoverAndClear, cover, 1);
        }
    }
    if (inset)
    {
        batch.offset_x = batch.offset_y = 0;
        draw(Op::InsetSourceClear, first, path.mask_count);
    }
    return base + (expanded ? (masks + 1) * samples : masks + samples);
}

template <class Emit>
void emit_instances(std::uint32_t first, std::uint32_t count, std::uint32_t capacity, Emit emit)
{
    rhi::DrawBatch batch;
    batch.index_count = 6;
    if (!capacity)
        throw std::invalid_argument("Zero instance batch capacity");
    while (count)
    {
        batch.first_instance = first;
        batch.instance_count = (std::min)(count, capacity);
        emit(batch);
        first += batch.instance_count;
        count -= batch.instance_count;
    }
}
} // namespace gcanvas::frontend
