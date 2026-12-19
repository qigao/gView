#pragma once

#include "draw_list_builder.hpp"
#include <vector>

namespace gcanvas::frontend
{
// Owns all pass and batch storage until the next reset. Record indices
// during growth and publish spans only once the arena is stable.
class FrameGraph2D
{
  public:
    FrameGraph2D()
    {
        reset();
    }
    FrameGraph2D(const FrameGraph2D &) = delete;
    FrameGraph2D &operator=(const FrameGraph2D &) = delete;
    FrameGraph2D(FrameGraph2D &&) noexcept = default;
    FrameGraph2D &operator=(FrameGraph2D &&) noexcept = default;

    void reset()
    {
        batches_.clear();
        passes_.clear();
        starts_.clear();
        begin_pass(0, rhi::LoadAction::Clear);
    }

    void begin_pass(std::uint32_t depth, rhi::LoadAction load, bool parent_clipped = false)
    {
        starts_.push_back(batches_.size());
        rhi::RenderPassCmd pass;
        pass.layer_depth = depth;
        pass.load_action = load;
        pass.load_stencil = load == rhi::LoadAction::Load && parent_clipped;
        try
        {
            passes_.push_back(pass);
            if (load == rhi::LoadAction::Clear && passes_.size() > 1)
            {
                auto &parent = passes_[passes_.size() - 2];
                parent.preserve_color_on_store = true;
                parent.preserve_stencil_on_store = parent_clipped;
            }
        }
        catch (...)
        {
            starts_.pop_back();
            throw;
        }
    }

    void cancel_empty_pass() noexcept
    {
        starts_.pop_back();
        passes_.pop_back();
        passes_.back().preserve_color_on_store = false;
        passes_.back().preserve_stencil_on_store = false;
    }

    rhi::DrawBatch *last_batch() noexcept
    {
        return batches_.size() == starts_.back() ? nullptr : &batches_.back();
    }

    void append(rhi::DrawBatch batch)
    {
        batches_.push_back(batch);
    }

    template <class Offset, class Emit>
    static void record_range(std::uint32_t first, std::uint32_t end, rhi::RectI scissor,
                             bool clipped, std::uint32_t mask_first, std::uint32_t triangles,
                             const std::vector<PathDraw> &paths, Offset offset, Emit emit)
    {
        if (scissor.width <= 0 || scissor.height <= 0)
            return;
        const auto append_range = [&](rhi::StencilPreset op, std::uint32_t start,
                                      std::uint32_t count) {
            rhi::UnpackedPipelineKey key;
            key.stencil_preset = op;
            key.clip_active = clipped;
            rhi::DrawBatch batch;
            batch.pipeline = rhi::PipelineKey::pack(key);
            batch.scissor = scissor;
            batch.index_count = 6;
            batch.first_instance = start;
            batch.instance_count = count;
            emit(batch);
        };
        if (clipped)
            append_range(rhi::StencilPreset::WriteClipBit, mask_first, triangles);
        auto path = std::lower_bound(
            paths.begin(), paths.end(), first,
            [](const PathDraw &draw, std::uint32_t i) { return draw.instance_index < i; });
        const auto emit_mask = [&](rhi::DrawBatch batch) {
            batch.scissor = scissor;
            emit(batch);
        };
        for (; path != paths.end() && path->instance_index < end; ++path)
        {
            if (path->instance_index > first)
                append_range(rhi::StencilPreset::Disabled, first, path->instance_index - first);
            first = emit_path(*path, SampleStorage::SharedMask, clipped, offset, emit_mask);
        }
        if (first < end)
            append_range(rhi::StencilPreset::Disabled, first, end - first);
    }

    rhi::FramePacket finish(rhi::Span<const std::uint8_t> instances)
    {
        for (std::size_t i = 0; i < passes_.size(); ++i)
        {
            const auto first = starts_[i];
            const auto end = i + 1 < starts_.size() ? starts_[i + 1] : batches_.size();
            passes_[i].batches = {};
            if (first != end)
                passes_[i].batches = {batches_.data() + first, end - first};
        }
        rhi::FramePacket packet;
        packet.passes = {passes_.data(), passes_.size()};
        packet.uniform_bytes = instances;
        return packet;
    }

  private:
    std::vector<rhi::RenderPassCmd> passes_;
    std::vector<std::size_t> starts_;
    std::vector<rhi::DrawBatch> batches_;
};
} // namespace gcanvas::frontend
