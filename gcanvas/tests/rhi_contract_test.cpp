#include "../src/frontend/frame_graph_2d.hpp"
#include "../src/rhi/frame_packet.hpp"
#include "../src/rhi/packet_device.hpp"
#include "../src/rhi/stencil_config.hpp"
#include "tinytest.hpp"
#include <vector>

#include <array>
#include <cstdint>

using namespace gcanvas::rhi;

namespace
{
struct TestTexture
{
    uint8_t value;
    TestTexture(int, int, int, const unsigned char *data, size_t, gcanvas::ImageConfig)
        : value(*data)
    {
    }
};

struct TestDevice final : PacketDevice<TestTexture>
{
    using PacketDevice::analytic_;
    using PacketDevice::texture;
    int submissions = 0, uploads = 0, abandoned = 0;
    void upload_packet_texture(TestTexture &) override
    {
        ++uploads;
    }
    void abandon_packet_texture(TestTexture &) noexcept override
    {
        ++abandoned;
    }
    void encode_packet(const FramePacket &, SurfaceTarget &) override
    {
        ++submissions;
    }
};

struct TestSurface final : SurfaceTarget
{
    uint32_t w = 200, h = 100;
    uint32_t width() const noexcept override
    {
        return w;
    }
    uint32_t height() const noexcept override
    {
        return h;
    }
    void resize(uint32_t width, uint32_t height) override
    {
        w = width;
        h = height;
    }
    void setVsync(bool) override
    {
    }
    void present() override
    {
    }
};
} // namespace

suite("gcanvas rhi contract")
{
    it("invalidates all live textures on context loss and ignores stale destruction")
    {
        TestDevice device;
        const uint8_t pixel[] = {42};
        TextureDesc desc;
        check_throws_as(device.createTexture(desc, pixel), std::invalid_argument);
        const auto old = device.createTexture(desc);
        check(device.texture(old).value == 0);
        device.destroyTexture(old);
        desc.format = PixelFormat::R8_UNorm;
        const auto current = device.createTexture(desc, pixel);
        check(current.index == old.index && current.generation != old.generation);
        device.destroyTexture(old);
        check(device.texture(current).value == 42);
        const auto second = device.createTexture(desc);
        check(device.uploads == 3);
        const auto epoch = device.epoch();
        device.notifyContextLost();
        check(device.epoch() == epoch + 1 && device.abandoned == 2);
        check_throws_as(device.texture(current), std::logic_error);
        check_throws_as(device.texture(second), std::logic_error);
        device.notifyContextLost();
        check(device.abandoned == 2);
    }

    it("encodes only complete primitive ranges with a matching live shader")
    {
        TestDevice device;
        TestSurface surface;
        UnpackedPipelineKey key;
        key.shader = device.analytic_;
        DrawBatch draw;
        draw.pipeline = PipelineKey::pack(key);
        RenderPassCmd pass;
        pass.batches = {&draw, 1};
        FramePacket packet;
        packet.passes = {&pass, 1};
        uint8_t bytes[sizeof(gcanvas::frontend::AnalyticInstance)]{};
        packet.primitive_bytes = {bytes, sizeof(bytes) - 1};
        check_throws_as(device.submitFrame(packet, surface), std::out_of_range);
        packet.primitive_bytes = bytes;
        key.vertex_layout = VertexLayout::MsdfGlyphVertex;
        draw.pipeline = PipelineKey::pack(key);
        check_throws_as(device.submitFrame(packet, surface), std::invalid_argument);
        key.vertex_layout = VertexLayout::AnalyticInstance;
        draw.pipeline = PipelineKey::pack(key);
        check(device.submitFrame(packet, surface));
        surface.resize(0, 0);
        check(!device.submitFrame(packet, surface));
        surface.resize(200, 100);
        device.notifyContextLost();
        check_throws_as(device.submitFrame(packet, surface), std::logic_error);
        check(device.submissions == 1);
    }

    it("packs device pixel bounds and transformed glyph corners in paint order")
    {
        using namespace gcanvas::frontend;
        PrimitiveStream stream;
        stream.reset(200, 100);
        Primitive q{{-1, -1, 1, -1}, {-1, 1, 1, 1}, {0, 0, 1, 1}, {1, 0, 0, 1}, {1, 2, 3, 4}};
        stream.append(q);
        const auto start = stream.offset();
        check(start == sizeof(AnalyticInstance));
        q.range = 4;
        q.bottom[2] = .5f;
        stream.append(q);
        AnalyticInstance instance;
        GlyphVertex glyph[6];
        check(stream.offset() == start + sizeof(glyph));
        std::memcpy(&instance, stream.bytes().data(), sizeof(instance));
        std::memcpy(glyph, stream.bytes().data() + start, sizeof(glyph));
        const Float4 bounds{100, 50, 100, 50}, corner{150, 100, 1, 1};
        check(instance.rect == bounds && instance.radii == q.radii && instance.fill == q.color);
        check(glyph[5].pos_uv == corner && glyph[5].params[0] == q.range);
        check(glyph[2].pos_uv == glyph[3].pos_uv && glyph[1].pos_uv == glyph[4].pos_uv);
        stream.truncate(start);
        check(stream.bytes().size() == sizeof(AnalyticInstance));
    }

    it("publishes stable nested pass ranges and preserves the suspended parent")
    {
        gcanvas::frontend::FrameGraph2D graph;
        graph.append({});
        graph.begin_pass(1, LoadAction::Clear, true);
        check(graph.last_batch() == nullptr);
        for (int i = 0; i < 256; ++i)
            graph.append({});
        graph.begin_pass(0, LoadAction::Load, true);
        graph.append({});
        graph.begin_pass(1, LoadAction::Clear);
        graph.cancel_empty_pass();
        const auto packet = graph.finish({});
        check(packet.passes.size() == 3);
        check(packet.passes[0].layer_depth == 0);
        check(packet.passes[1].layer_depth == 1);
        check(packet.passes[2].layer_depth == 0);
        check(packet.passes[0].preserve_color_on_store);
        check(packet.passes[0].preserve_stencil_on_store);
        check(packet.passes[2].load_stencil);
        check(!packet.passes[2].preserve_color_on_store);
        check(packet.passes[0].batches.size() == 1);
        check(packet.passes[1].batches.size() == 256);
        check(!packet.passes[1].preserve_stencil_on_store);
        check(packet.passes[2].load_action == LoadAction::Load);
        check(packet.passes[2].batches.size() == 1);
        graph.reset();
        graph.begin_pass(1, LoadAction::Clear);
        const auto unclipped = graph.finish({});
        check(unclipped.passes[0].batches.empty());
        check(unclipped.passes[0].preserve_color_on_store);
        check(!unclipped.passes[0].preserve_stencil_on_store);
    }

    it("orders shared and expanded inset masks without aliasing the next draw")
    {
        using namespace gcanvas::frontend;
        PathDraw path{5, 3, true};
        path.inset_sample_count = 2;
        path.shifted_base_count = 4;
        path.shifted_extra_count = 1;
        const auto offsets = [](unsigned i) { return SampleOffset{float(i + 1), 2.0f}; };
        for (auto storage : {SampleStorage::Expanded, SampleStorage::SharedMask})
        {
            std::vector<DrawBatch> batches;
            const auto end = emit_path(path, storage, true, offsets,
                                       [&](const DrawBatch &b) { batches.push_back(b); });
            const bool expanded = storage == SampleStorage::Expanded;
            check(end == (expanded ? 20U : 15U));
            check(batches.size() == 10);
            check(PipelineKey::unpack(batches[0].pipeline).stencil_preset ==
                  StencilPreset::InsetSourceInvert);
            check(PipelineKey::unpack(batches[3].pipeline).stencil_preset ==
                  StencilPreset::InsetTapCoverAndClear);
            check(PipelineKey::unpack(batches[4].pipeline).stencil_preset ==
                  StencilPreset::PathMaskCarve);
            check(batches[5].first_instance == (expanded ? 14U : 8U));
            check(batches[7].first_instance == end - 1);
            check(batches[7].offset_x == (expanded ? 0 : 2));
            check(PipelineKey::unpack(batches[9].pipeline).stencil_preset ==
                  StencilPreset::InsetSourceClear);
            check(batches.back().offset_x == 0);
        }
    }

    it("records clipped paint and path batches in instance order")
    {
        using namespace gcanvas::frontend;
        FrameGraph2D graph;
        const RectI clip{3, 4, 50, 60};
        const auto offset = [](std::uint32_t) { return SampleOffset{}; };
        const auto emit = [&](const DrawBatch &b) { graph.append(b); };
        const std::vector<PathDraw> paths{{5, 2, true}};
        graph.record_range(2, 10, {}, false, 0, 0, paths, offset, emit);
        graph.record_range(2, 10, clip, true, 0, 2, paths, offset, emit);
        const auto batches = graph.finish({}).passes[0].batches;
        check(batches.size() == 5);
        const std::array<StencilPreset, 5> ops{
            StencilPreset::WriteClipBit, StencilPreset::Disabled, StencilPreset::PathMaskInvert,
            StencilPreset::PathCoverAndClear, StencilPreset::Disabled};
        const std::array<unsigned, 5> starts{0, 2, 5, 7, 8};
        const std::array<unsigned, 5> counts{2, 3, 2, 1, 2};
        for (std::size_t n = 0; n < ops.size(); ++n)
        {
            const auto key = PipelineKey::unpack(batches[n].pipeline);
            check(key.clip_active && key.stencil_preset == ops[n]);
            check(batches[n].scissor == clip);
            check(batches[n].first_instance == starts[n]);
            check(batches[n].instance_count == counts[n]);
        }
    }

    it("splits instanced draws at the backend limit")
    {
        std::vector<DrawBatch> ranges;
        gcanvas::frontend::emit_instances(7, 35, 16,
                                          [&](const DrawBatch &b) { ranges.push_back(b); });
        check(ranges.size() == 3);
        check(ranges.back().first_instance == 39);
        check(ranges.back().instance_count == 3);
    }

    it("keeps the stencil bit planes disjoint")
    {
        // Bit 7 convex clip, bit 6 inset shadow source, bits 0..5 path/blur working mask.
        const auto clip = resolveStencilConfig(StencilPreset::WriteClipBit, false).write_mask;
        const auto source = resolveStencilConfig(StencilPreset::InsetSourceWrite, true).write_mask;
        const auto path = resolveStencilConfig(StencilPreset::PathMaskWrite, true).write_mask;
        check((clip & source) == 0);
        check((clip & path) == 0);
        check((source & path) == 0);
        check((clip | source | path) == 0xFF);
    }

    it("resolves the clip bit presets")
    {
        const StencilHwConfig disabled = resolveStencilConfig(StencilPreset::Disabled, false);
        check(!disabled.stencil_test_enable && disabled.color_write_enable);

        const StencilHwConfig clipped = resolveStencilConfig(StencilPreset::Disabled, true);
        check(clipped.stencil_test_enable);
        check(clipped.compare_op == CompareOp::Equal);
        check(clipped.reference == 0x80 && clipped.compare_mask == 0x80);
        check(clipped.write_mask == 0x00);

        const StencilHwConfig test_clip = resolveStencilConfig(StencilPreset::TestClipBit, false);
        check(test_clip.stencil_test_enable && test_clip.compare_op == CompareOp::Equal);
        check(test_clip.reference == 0x80 && test_clip.compare_mask == 0x80);
        check(test_clip.write_mask == 0x00 && test_clip.fail_op == StencilAction::Keep &&
              test_clip.pass_op == StencilAction::Keep);

        const StencilHwConfig clear_clip = resolveStencilConfig(StencilPreset::ClearClipBit, false);
        check(clear_clip.stencil_test_enable && !clear_clip.color_write_enable);
        check(clear_clip.compare_op == CompareOp::Always);
        check(clear_clip.write_mask == 0x80 && clear_clip.pass_op == StencilAction::Zero);

        const StencilHwConfig write_clip = resolveStencilConfig(StencilPreset::WriteClipBit, false);
        check(write_clip.stencil_test_enable && !write_clip.color_write_enable);
        check(write_clip.reference == 0x80 && write_clip.write_mask == 0x80);
        check(write_clip.pass_op == StencilAction::Replace);
    }

    it("resolves the working-mask presets with and without a clip")
    {
        const StencilHwConfig plain_mask =
            resolveStencilConfig(StencilPreset::PathMaskWrite, false);
        check(plain_mask.stencil_test_enable && plain_mask.compare_op == CompareOp::Always);
        check(plain_mask.reference == 0x01 && plain_mask.compare_mask == 0x00);
        check(plain_mask.write_mask == 0x3F && plain_mask.pass_op == StencilAction::Replace);

        const StencilHwConfig clipped_mask =
            resolveStencilConfig(StencilPreset::PathMaskWrite, true);
        check(clipped_mask.compare_op == CompareOp::Equal);
        check(clipped_mask.reference == 0x81 && clipped_mask.compare_mask == 0x80);
        check(clipped_mask.write_mask == 0x3F);

        const StencilHwConfig carve = resolveStencilConfig(StencilPreset::PathMaskCarve, false);
        check(carve.compare_op == CompareOp::Always && carve.pass_op == StencilAction::Zero);
        check(carve.write_mask == 0x3F && !carve.color_write_enable);

        // The cover quad tests the working plane and clears it in place while writing color.
        const StencilHwConfig cover = resolveStencilConfig(StencilPreset::PathCoverAndClear, false);
        check(cover.stencil_test_enable && cover.color_write_enable);
        check(cover.compare_op == CompareOp::NotEqual);
        check(cover.fail_op == StencilAction::Zero && cover.pass_op == StencilAction::Zero);
        check(cover.compare_mask == 0x3F && cover.write_mask == 0x3F);
    }

    it("resolves the inset shadow presets")
    {
        const StencilHwConfig plain_source =
            resolveStencilConfig(StencilPreset::InsetSourceWrite, false);
        check(plain_source.stencil_test_enable && !plain_source.color_write_enable);
        check(plain_source.compare_op == CompareOp::Always);
        check(plain_source.reference == 0x40 && plain_source.write_mask == 0x40);

        const StencilHwConfig clipped_source =
            resolveStencilConfig(StencilPreset::InsetSourceWrite, true);
        check(clipped_source.compare_op == CompareOp::Equal);
        check(clipped_source.reference == 0xC0 && clipped_source.compare_mask == 0x80);
        check(clipped_source.write_mask == 0x40);

        const StencilHwConfig tap =
            resolveStencilConfig(StencilPreset::InsetTapCoverAndClear, false);
        check(tap.color_write_enable && tap.compare_op == CompareOp::Equal);
        check(tap.reference == 0x40 && tap.compare_mask == 0x7F);
        check(tap.write_mask == 0x3F);

        const StencilHwConfig clear = resolveStencilConfig(StencilPreset::InsetSourceClear, false);
        check(clear.compare_op == CompareOp::Always && clear.pass_op == StencilAction::Zero);
        check(clear.write_mask == 0x40 && !clear.color_write_enable);
    }
    it("round-trips every pipeline key field through the packed word")
    {
        const std::array<BlendMode, 4> blends{
            {BlendMode::StraightOverPremul, BlendMode::StraightOverCanvasAdditive,
             BlendMode::AssociatedLayerComposite, BlendMode::SrcCopy}};
        const std::array<VertexLayout, 5> layouts{
            {VertexLayout::AnalyticInstance, VertexLayout::StandardImageInstance,
             VertexLayout::MsdfGlyphVertex, VertexLayout::PathPositionOnly,
             VertexLayout::MaterialQuadVertex}};
        const std::array<PixelFormat, 4> formats{{PixelFormat::RGBA8_UNorm,
                                                  PixelFormat::BGRA8_UNorm, PixelFormat::R8_UNorm,
                                                  PixelFormat::RGBA16_Float}};
        for (BlendMode blend : blends)
        {
            for (VertexLayout layout : layouts)
            {
                for (PixelFormat format : formats)
                {
                    UnpackedPipelineKey key{};
                    key.shader = {7, 0xFF03};
                    key.blend_mode = blend;
                    key.vertex_layout = layout;
                    key.stencil_preset = StencilPreset::InsetTapCoverAndClear;
                    key.clip_active = true;
                    key.target_format = format;
                    key.sample_count = 1;
                    const UnpackedPipelineKey back = PipelineKey::unpack(PipelineKey::pack(key));
                    check(back.shader == key.shader);
                    check(back.blend_mode == key.blend_mode);
                    check(back.vertex_layout == key.vertex_layout);
                    check(back.stencil_preset == key.stencil_preset);
                    check(back.clip_active == key.clip_active);
                    check(back.target_format == key.target_format);
                    check(back.sample_count == key.sample_count);
                }
            }
        }
    }

    it("exposes handle equality and a non-owning span view")
    {
        const TextureHandle tex_a{1, 1};
        const TextureHandle tex_b{1, 1};
        const TextureHandle tex_c{1, 2};
        check(tex_a == tex_b);
        check(!(tex_a == tex_c));
        const ShaderHandle sh_a{2, 2};
        const ShaderHandle sh_c{2, 3};
        check(sh_a == sh_a);
        check(!(sh_c == sh_a));
        const RectI rect{1, 2, 3, 4};
        RectI same_rect{};
        same_rect.x = 1;
        same_rect.y = 2;
        same_rect.width = 3;
        same_rect.height = 4;
        check(rect == same_rect);

        const std::array<uint8_t, 4> bytes{{1, 2, 3, 4}};
        Span<const uint8_t> view(bytes.data(), bytes.size());
        check(view.size() == 4 && !view.empty());
        check(view[0] == 1 && view[3] == 4);
        std::size_t sum = 0;
        for (uint8_t value : view)
            sum += value;
        check(sum == 10);
        const Span<const uint8_t> empty_view;
        check(empty_view.empty());

        DeviceLimits limits{};
        check(limits.max_texture_size >= 4096);
        check(limits.frame_slots >= 1);
        TextureDesc desc{};
        check(desc.width == 1 && desc.height == 1);
        check(desc.format == PixelFormat::RGBA8_UNorm);
    }
}
