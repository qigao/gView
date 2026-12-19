#include "gcanvas/backends/webgpu.hpp"

#include "canvas_shader.hpp"
#include "frontend/quad_context.hpp"
#include "image_webgpu.hpp"
#include "layer_region_plan.hpp"
#include "path_tessellator.hpp"
#include "resources.hpp"
#include "rhi/packet_device.hpp"
#include "text_glyph_layout.hpp"
#include "utf8.hpp"

#include <emscripten/html5.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace gcanvas::webgpu
{
namespace
{
using namespace frontend::quad;
constexpr auto stencil_format = wgpu::TextureFormat::Stencil8;
constexpr auto layer_format = wgpu::TextureFormat::RGBA8Unorm;
constexpr std::uint32_t msaa_sample_count = 4;
struct LayerTarget
{
    wgpu::TextureView color;
    wgpu::TextureView msaa_color;
    wgpu::TextureView stencil;
    wgpu::BindGroup binding;
};

struct ReadbackRequest
{
    // Emdawnwebgpu destroys the device when the last external device handle is dropped.
    wgpu::Instance instance;
    wgpu::Device device;
    PixelReadback result;
};

bool is_composite(Pipeline pipeline)
{
    return pipeline == Pipeline::Composite || pipeline == Pipeline::CompositeClip;
}

class WebGpuContext final : public QuadContext, public rhi::PacketDevice<WebGpuImage>
{
  public:
    explicit WebGpuContext(const CreateInfo &info);
    ~WebGpuContext() override;

    Backend backend() const noexcept override
    {
        return Backend::WebGPU;
    }
    void draw_frame() override;
    void present_frame() override
    {
        frame_texture_ = nullptr;
    }
    std::vector<std::uint8_t> read_pixels() override;
    void read_pixels_async(std::function<void(PixelReadback)> completion);
    void resize_context(int width, int height) override;
    void set_vsync(bool enabled) override;

    Image &create_image(const std::string &file_path, ImageConfig config) override;
    Image &create_image(int w, int h, int components, const unsigned char *data, std::size_t size,
                        ImageConfig config) override;
    Font &create_font(const std::string &file_path) override;
    Font &create_font(const unsigned char *data, std::size_t size) override;

  private:
    void register_image(Image *image) override;
    void register_font(Font *font) override;
    void update_image(Image *image) override
    {
        register_image(image);
    }
    void prepare() override;
    void create_pipelines(TargetAlphaMode alpha);
    void prepare_layer_targets();
    void discard_draws() noexcept;
    void encode_pass(const wgpu::CommandEncoder &encoder, const wgpu::TextureView &canvas,
                     const rhi::RenderPassCmd &segment);
    bool frame_pending() const noexcept override { return bool(frame_texture_); }
    std::size_t retained_layers() const noexcept override { return layer_targets_.size(); }
    void ensure_quad_capacity(std::size_t count) const override;
    void record(Quad quad, Pipeline pipeline, std::uint32_t reference,
                const Image *image) override;
    std::string selector_;
    wgpu::Instance instance_;
    wgpu::Device device_;
    wgpu::Surface surface_;
    wgpu::TextureFormat format_ = wgpu::TextureFormat::Undefined;
    wgpu::TextureView msaa_color_;
    wgpu::TextureView stencil_;
    wgpu::Texture frame_texture_;
    wgpu::BindGroupLayout textures_;
    wgpu::Limits limits_;
    wgpu::Buffer instances_;
    std::uint64_t instance_bytes_ = 0;
    using Pipelines = std::array<wgpu::RenderPipeline, static_cast<std::size_t>(Pipeline::Count)>;
    Pipelines canvas_pipelines_;
    Pipelines layer_pipelines_;
    void upload_packet_texture(WebGpuImage &image) override
    {
        register_image(&image);
    }
    void encode_packet(const rhi::FramePacket &, rhi::SurfaceTarget &) override;
    wgpu::Buffer primitive_instances_, globals_;
    wgpu::BindGroupLayout primitive_layout_;
    std::uint64_t primitive_capacity_ = 0;
    struct Binding
    {
        wgpu::BindGroup regular, primitive;
    };
    std::vector<Quad> quads_;
    std::vector<Binding> bindings_;
    std::vector<LayerTarget> layer_targets_;
    std::weak_ptr<ReadbackRequest> pending_readback_;
};

WebGpuContext::WebGpuContext(const CreateInfo &info)
    : QuadContext(info.metrics, info.resource_limits),
      selector_(info.canvas_selector ? info.canvas_selector : ""), instance_(info.instance),
      device_(info.device)
{
    if (!info.instance || !info.adapter || !device_ || selector_.empty())
        throw std::invalid_argument("gCanvas WebGPU requires an instance, adapter, device "
                                    "and HTML canvas selector");
    int width = 0;
    int height = 0;
    if (emscripten_get_canvas_element_size(selector_.c_str(), &width, &height) !=
        EMSCRIPTEN_RESULT_SUCCESS)
        throw std::invalid_argument("gCanvas WebGPU could not find the HTML canvas");
    if (device_.GetLimits(&limits_) != wgpu::Status::Success)
        throw std::runtime_error("gCanvas WebGPU could not query device limits");

    wgpu::EmscriptenSurfaceSourceCanvasHTMLSelector canvas{};
    canvas.selector = selector_.c_str();
    wgpu::SurfaceDescriptor surface{};
    surface.nextInChain = &canvas;
    surface_ = info.instance.CreateSurface(&surface);
    wgpu::SurfaceCapabilities capabilities{};
    if (!surface_ ||
        surface_.GetCapabilities(info.adapter, &capabilities) != wgpu::Status::Success ||
        capabilities.formatCount == 0)
        throw std::runtime_error("gCanvas WebGPU canvas surface is unavailable");
    format_ = capabilities.formats[0];

    create_pipelines(info.target_alpha);
    device_limits_.max_texture_size = limits_.maxTextureDimension2D;
    device_limits_.uniform_offset_alignment = limits_.minUniformBufferOffsetAlignment;
    device_limits_.texture_row_alignment = 256;
    device_limits_.frame_slots = 1;
    fallback_ = createTexture({}, white_pixel);
    prepare();
    resize_context(width, height);
}

WebGpuContext::~WebGpuContext()
{
    surface_.Unconfigure();
    release_owned_resources();
}

void WebGpuContext::create_pipelines(TargetAlphaMode alpha)
{
    wgpu::BindGroupLayoutEntry bindings[2]{};
    bindings[0].visibility = wgpu::ShaderStage::Fragment;
    bindings[0].texture.sampleType = wgpu::TextureSampleType::Float;
    bindings[0].texture.viewDimension = wgpu::TextureViewDimension::e2D;
    bindings[1].binding = 1;
    bindings[1].visibility = wgpu::ShaderStage::Fragment;
    bindings[1].sampler.type = wgpu::SamplerBindingType::Filtering;
    wgpu::BindGroupLayoutDescriptor bind_group{};
    bind_group.entryCount = 2;
    bind_group.entries = bindings;
    textures_ = device_.CreateBindGroupLayout(&bind_group);

    wgpu::PipelineLayoutDescriptor layout_descriptor{};
    layout_descriptor.bindGroupLayoutCount = 1;
    layout_descriptor.bindGroupLayouts = &textures_;
    const auto layout = device_.CreatePipelineLayout(&layout_descriptor);
    wgpu::BindGroupLayoutEntry slots[6]{};
    for (unsigned i = 0; i < 6; ++i)
    {
        slots[i].binding = i;
        slots[i].visibility = i ? wgpu::ShaderStage::Fragment : wgpu::ShaderStage::Vertex;
        if (i < 2)
        {
            slots[i].buffer.type = wgpu::BufferBindingType::Uniform;
            slots[i].buffer.minBindingSize =
                i ? sizeof(frontend::AnalyticParams) : sizeof(frontend::PassGlobals);
        }
        else if (i < 4)
        {
            slots[i].texture.sampleType = wgpu::TextureSampleType::Float;
            slots[i].texture.viewDimension = wgpu::TextureViewDimension::e2D;
        }
        else
            slots[i].sampler.type = wgpu::SamplerBindingType::Filtering;
    }
    bind_group.entries = slots;
    bind_group.entryCount = 6;
    primitive_layout_ = device_.CreateBindGroupLayout(&bind_group);
    layout_descriptor.bindGroupLayouts = &primitive_layout_;
    const auto primitive_layout = device_.CreatePipelineLayout(&layout_descriptor);
    wgpu::BufferDescriptor globals{};
    globals.size = 256 + sizeof(frontend::AnalyticParams);
    globals.usage = wgpu::BufferUsage::Uniform | wgpu::BufferUsage::CopyDst;
    globals_ = device_.CreateBuffer(&globals);
    const frontend::AnalyticParams params{};
    device_.GetQueue().WriteBuffer(globals_, 256, &params, sizeof(params));
    wgpu::ShaderSourceWGSL source{};
    source.code = canvas_shader;
    wgpu::ShaderModuleDescriptor shader_descriptor{};
    shader_descriptor.nextInChain = &source;
    const auto shader = device_.CreateShaderModule(&shader_descriptor);
    const auto module = [&](std::string_view text) {
        source.code = wgpu::StringView(text.data(), text.size());
        return device_.CreateShaderModule(&shader_descriptor);
    };
    const auto &rect = shader_asset(analytic_), &glyph = shader_asset(glyph_);
    const auto rect_vs = module(rect.wgsl_vert), rect_fs = module(rect.wgsl_frag);
    const auto text_vs = module(glyph.wgsl_vert), text_fs = module(glyph.wgsl_frag);

    constexpr std::array<std::size_t, 7> offsets{
        offsetof(Quad, top),   offsetof(Quad, bottom), offsetof(Quad, uv),    offsetof(Quad, color),
        offsetof(Quad, radii), offsetof(Quad, shape),  offsetof(Quad, effect)};
    std::array<wgpu::VertexAttribute, offsets.size()> attributes{};
    for (std::size_t index = 0; index < attributes.size(); ++index)
    {
        attributes[index].format = wgpu::VertexFormat::Float32x4;
        attributes[index].offset = offsets[index];
        attributes[index].shaderLocation = static_cast<std::uint32_t>(index);
    }
    wgpu::VertexBufferLayout instance_layout{};
    instance_layout.arrayStride = sizeof(Quad);
    instance_layout.stepMode = wgpu::VertexStepMode::Instance;
    instance_layout.attributeCount = attributes.size();
    instance_layout.attributes = attributes.data();

    const auto create = [&](Pipelines &pipelines, wgpu::TextureFormat format,
                            TargetAlphaMode alpha_mode, Pipeline kind, std::uint32_t read_mask,
                            std::uint32_t write_mask, wgpu::StencilOperation operation) {
        const bool composite = is_composite(kind);
        wgpu::BlendState blend{};
        blend.color.srcFactor = composite ? wgpu::BlendFactor::One : wgpu::BlendFactor::SrcAlpha;
        blend.color.dstFactor = wgpu::BlendFactor::OneMinusSrcAlpha;
        blend.alpha.srcFactor = wgpu::BlendFactor::One;
        blend.alpha.dstFactor = alpha_mode == TargetAlphaMode::CanvasAdditive
                                    ? wgpu::BlendFactor::One
                                    : wgpu::BlendFactor::OneMinusSrcAlpha;
        wgpu::ColorTargetState target{};
        target.format = format;
        target.writeMask = write_mask ? wgpu::ColorWriteMask::None : wgpu::ColorWriteMask::All;
        if (!write_mask)
            target.blend = &blend;
        wgpu::FragmentState fragment{};
        fragment.module = shader;
        fragment.entryPoint =
            write_mask ? "stencil_main" : (composite ? "composite_main" : "fragment_main");
        fragment.targetCount = 1;
        fragment.targets = &target;

        wgpu::DepthStencilState stencil{};
        stencil.format = stencil_format;
        stencil.depthWriteEnabled = wgpu::OptionalBool::False;
        stencil.stencilReadMask = read_mask;
        stencil.stencilWriteMask = write_mask;
        stencil.stencilFront.compare =
            read_mask ? wgpu::CompareFunction::Equal : wgpu::CompareFunction::Always;
        stencil.stencilFront.passOp = operation;
        stencil.stencilBack = stencil.stencilFront;

        wgpu::RenderPipelineDescriptor pipeline{};
        pipeline.layout = layout;
        pipeline.vertex.module = shader;
        pipeline.vertex.entryPoint = "vertex_main";
        pipeline.vertex.bufferCount = 1;
        pipeline.vertex.buffers = &instance_layout;
        pipeline.fragment = &fragment;
        pipeline.depthStencil = &stencil;
        pipeline.multisample.count = msaa_sample_count;
        auto vertices = instance_layout;
        const bool text = kind == Pipeline::Glyph || kind == Pipeline::GlyphClip;
        if (text || kind == Pipeline::Analytic || kind == Pipeline::AnalyticClip)
        {
            vertices.arrayStride =
                text ? sizeof(frontend::GlyphVertex) : sizeof(frontend::AnalyticInstance);
            vertices.attributeCount = text ? 5 : 6;
            vertices.stepMode =
                text ? wgpu::VertexStepMode::Vertex : wgpu::VertexStepMode::Instance;
            pipeline.layout = primitive_layout;
            pipeline.vertex.buffers = &vertices;
            pipeline.vertex.module = text ? text_vs : rect_vs;
            pipeline.vertex.entryPoint = "vsMain";
            pipeline.primitive.topology = text ? wgpu::PrimitiveTopology::TriangleList
                                               : wgpu::PrimitiveTopology::TriangleStrip;
            fragment.module = text ? text_fs : rect_fs;
            fragment.entryPoint = "fsMain";
        }
        pipelines[static_cast<std::size_t>(kind)] = device_.CreateRenderPipeline(&pipeline);
    };
    const auto create_set = [&](Pipelines &pipelines, wgpu::TextureFormat format,
                                TargetAlphaMode alpha_mode) {
        using Op = wgpu::StencilOperation;
        const auto add = [&](Pipeline kind, std::uint32_t read, std::uint32_t write, Op operation) {
            create(pipelines, format, alpha_mode, kind, read, write, operation);
        };
        add(Pipeline::Paint, 0, 0, Op::Keep);
        add(Pipeline::PaintClip, clip_bit, 0, Op::Keep);
        add(Pipeline::PaintPath, path_bit, 0, Op::Keep);
        add(Pipeline::PaintPathClip, path_bit | clip_bit, 0, Op::Keep);
        add(Pipeline::InvertPath, 0, path_bit, Op::Invert);
        add(Pipeline::SetPath, 0, path_bit, Op::Replace);
        add(Pipeline::ClearPath, 0, path_bit, Op::Zero);
        add(Pipeline::WriteClip, 0, clip_bit, Op::Replace);
        add(Pipeline::Composite, 0, 0, Op::Keep);
        add(Pipeline::CompositeClip, clip_bit, 0, Op::Keep);
        add(Pipeline::Analytic, 0, 0, Op::Keep);
        add(Pipeline::AnalyticClip, clip_bit, 0, Op::Keep);
        add(Pipeline::Glyph, 0, 0, Op::Keep);
        add(Pipeline::GlyphClip, clip_bit, 0, Op::Keep);
    };
    create_set(canvas_pipelines_, format_, alpha);
    if (format_ == layer_format && alpha == TargetAlphaMode::PremultipliedSourceOver)
        layer_pipelines_ = canvas_pipelines_;
    else if (layer_limits().max_depth != 0)
        create_set(layer_pipelines_, layer_format, TargetAlphaMode::PremultipliedSourceOver);
}

void WebGpuContext::resize_context(int width, int height)
{
    if (width <= 0 || height <= 0 ||
        static_cast<std::uint32_t>(width) > limits_.maxTextureDimension2D ||
        static_cast<std::uint32_t>(height) > limits_.maxTextureDimension2D)
        throw std::invalid_argument("gCanvas WebGPU canvas size is outside device limits");
    if (stencil_ && width == _width && height == _height)
        return;
    if (layer_count_ != 0 || (frame_texture_ && !layer_targets_.empty()))
        throw std::logic_error("Cannot resize with a recorded or open layer frame");
    wgpu::TextureDescriptor msaa_color_desc{};
    msaa_color_desc.format = format_;
    msaa_color_desc.size = {static_cast<std::uint32_t>(width), static_cast<std::uint32_t>(height),
                            1};
    msaa_color_desc.sampleCount = msaa_sample_count;
    msaa_color_desc.usage = wgpu::TextureUsage::RenderAttachment;
    auto msaa_color_view = device_.CreateTexture(&msaa_color_desc).CreateView();

    wgpu::TextureDescriptor stencil{};
    stencil.format = stencil_format;
    stencil.size = msaa_color_desc.size;
    stencil.sampleCount = msaa_sample_count;
    stencil.usage = wgpu::TextureUsage::RenderAttachment;
    auto view = device_.CreateTexture(&stencil).CreateView();
    if (emscripten_set_canvas_element_size(selector_.c_str(), width, height) !=
        EMSCRIPTEN_RESULT_SUCCESS)
        throw std::runtime_error("gCanvas WebGPU could not resize the HTML canvas");
    wgpu::SurfaceConfiguration configuration{};
    configuration.device = device_;
    configuration.format = format_;
    configuration.usage = wgpu::TextureUsage::RenderAttachment | wgpu::TextureUsage::CopySrc;
    configuration.width = stencil.size.width;
    configuration.height = stencil.size.height;
    configuration.alphaMode = wgpu::CompositeAlphaMode::Premultiplied;
    surface_.Configure(&configuration);
    msaa_color_ = std::move(msaa_color_view);
    stencil_ = std::move(view);
    frame_texture_ = nullptr;
    layer_targets_.clear();
    _width = width;
    _height = height;
    discard_draws();
}

void WebGpuContext::draw_frame()
{
    if (layer_depth_ != 0)
        throw std::logic_error("Cannot draw an unbalanced layer scope");
    if (frame_texture_)
        return;
    prepare_layer_targets();
    auto packet = graph_.finish({});
    packet.vertex_bytes = {reinterpret_cast<const std::uint8_t *>(quads_.data()),
                           quads_.size() * sizeof(Quad)};
    packet.primitive_bytes = primitives_.bytes();
    submit(*this, packet);
}

void WebGpuContext::encode_packet(const rhi::FramePacket &packet, rhi::SurfaceTarget &surface)
{
    if (packet.primitive_bytes.size() > limits_.maxBufferSize)
        throw std::length_error("WebGPU primitive buffer limit reached");
    wgpu::SurfaceTexture target{};
    surface_.GetCurrentTexture(&target);
    if (target.status != wgpu::SurfaceGetCurrentTextureStatus::SuccessOptimal &&
        target.status != wgpu::SurfaceGetCurrentTextureStatus::SuccessSuboptimal)
        throw std::runtime_error("gCanvas WebGPU could not acquire the canvas texture");

    const auto queue = device_.GetQueue();
    if (!packet.primitive_bytes.empty())
    {
        const frontend::PassGlobals globals(surface.width(), surface.height(), true);
        queue.WriteBuffer(globals_, 0, &globals, sizeof(globals));
        const auto bytes = packet.primitive_bytes.size();
        if (bytes > primitive_capacity_)
        {
            wgpu::BufferDescriptor desc{};
            desc.usage = wgpu::BufferUsage::Vertex | wgpu::BufferUsage::CopyDst;
            desc.size = std::max<std::uint64_t>(
                bytes, std::min(primitive_capacity_ * 2, limits_.maxBufferSize));
            primitive_instances_ = device_.CreateBuffer(&desc);
            primitive_capacity_ = desc.size;
        }
        queue.WriteBuffer(primitive_instances_, 0, packet.primitive_bytes.data(), bytes);
    }
    if (!packet.vertex_bytes.empty())
    {
        const auto bytes = static_cast<std::uint64_t>(packet.vertex_bytes.size());
        if (bytes > instance_bytes_)
        {
            wgpu::BufferDescriptor descriptor{};
            descriptor.usage = wgpu::BufferUsage::Vertex | wgpu::BufferUsage::CopyDst;
            descriptor.size = std::max(bytes, std::min(instance_bytes_ * 2, limits_.maxBufferSize));
            instances_ = device_.CreateBuffer(&descriptor);
            instance_bytes_ = descriptor.size;
        }
        queue.WriteBuffer(instances_, 0, packet.vertex_bytes.data(), bytes);
    }

    const auto encoder = device_.CreateCommandEncoder();
    const auto canvas = target.texture.CreateView();
    for (const auto &segment : packet.passes)
        encode_pass(encoder, canvas, segment);
    const auto command = encoder.Finish();
    queue.Submit(1, &command);
    frame_texture_ = std::move(target.texture);
    discard_draws();
}

void WebGpuContext::encode_pass(const wgpu::CommandEncoder &encoder,
                                const wgpu::TextureView &canvas, const rhi::RenderPassCmd &segment)
{
    const bool clear = segment.load_action == rhi::LoadAction::Clear;
    if (!clear && segment.batches.empty() && !segment.preserve_color_on_store)
        return;
    const bool canvas_target = segment.layer_depth == 0;
    const auto *layer = canvas_target ? nullptr : &layer_targets_[segment.layer_depth - 1];
    const auto &pipelines = canvas_target ? canvas_pipelines_ : layer_pipelines_;
    wgpu::RenderPassColorAttachment color_attachment{};
    color_attachment.view = canvas_target ? msaa_color_ : layer->msaa_color;
    color_attachment.resolveTarget = canvas_target ? canvas : layer->color;
    color_attachment.loadOp = clear ? wgpu::LoadOp::Clear : wgpu::LoadOp::Load;
    color_attachment.storeOp =
        segment.preserve_color_on_store ? wgpu::StoreOp::Store : wgpu::StoreOp::Discard;
    color_attachment.clearValue = {0, 0, 0, 0};
    if (canvas_target && clear)
    {
        const float alpha = _clear_color.af();
        color_attachment.clearValue = {_clear_color.rf() * alpha, _clear_color.gf() * alpha,
                                       _clear_color.bf() * alpha, alpha};
    }
    wgpu::RenderPassDepthStencilAttachment stencil_attachment{};
    stencil_attachment.view = canvas_target ? stencil_ : layer->stencil;
    stencil_attachment.depthClearValue = 1.0f;
    stencil_attachment.stencilLoadOp =
        segment.load_stencil ? wgpu::LoadOp::Load : wgpu::LoadOp::Clear;
    stencil_attachment.stencilStoreOp =
        segment.preserve_stencil_on_store ? wgpu::StoreOp::Store : wgpu::StoreOp::Discard;
    wgpu::RenderPassDescriptor descriptor{};
    descriptor.colorAttachmentCount = 1;
    descriptor.colorAttachments = &color_attachment;
    descriptor.depthStencilAttachment = &stencil_attachment;

    const auto pass = encoder.BeginRenderPass(&descriptor);
    const auto &white = texture(fallback_);
    for (const auto &draw : segment.batches)
    {
        const auto key = rhi::PipelineKey::unpack(draw.pipeline);
        pass.SetStencilReference(draw.stencil_reference);
        pass.SetScissorRect(draw.scissor.x, draw.scissor.y, draw.scissor.width,
                            draw.scissor.height);
        const auto id = draw.texture_binding;
        if (key.shader.generation)
        {
            const bool text = key.vertex_layout == rhi::VertexLayout::MsdfGlyphVertex;
            const auto kind = text
                                  ? (key.clip_active ? Pipeline::GlyphClip : Pipeline::Glyph)
                                  : (key.clip_active ? Pipeline::AnalyticClip : Pipeline::Analytic);
            pass.SetPipeline(pipelines[static_cast<std::size_t>(kind)]);
            pass.SetVertexBuffer(0, primitive_instances_, draw.vertex_byte_offset);
            pass.SetBindGroup(0, id ? bindings_[id - 1].primitive : white.primitive_binding());
            pass.Draw(text ? 6 * draw.instance_count : 4, text ? 1 : draw.instance_count);
            continue;
        }
        pass.SetVertexBuffer(0, instances_);
        pass.SetPipeline(pipelines[key.shader.index]);
        if (is_composite(static_cast<Pipeline>(key.shader.index)))
            pass.SetBindGroup(0, layer_targets_[segment.layer_depth].binding);
        else
            pass.SetBindGroup(0, id ? bindings_[id - 1].regular : white.binding());
        pass.Draw(6, draw.instance_count, 0, draw.first_instance);
    }
    pass.End();
}

void WebGpuContext::discard_draws() noexcept
{
    quads_.clear();
    primitives_.reset(_width, _height);
    graph_.reset();
    bindings_.clear();
    layer_depth_ = 0;
    layer_count_ = 0;
    layer_peak_ = 0;
    scissor_ = full_rect();
    convex_clip_ = false;
    reset_transient_path_resources();
}

std::vector<std::uint8_t> WebGpuContext::read_pixels()
{
    throw std::logic_error("gCanvas WebGPU does not support synchronous read_pixels()");
}

void WebGpuContext::read_pixels_async(std::function<void(PixelReadback)> completion)
{
    if (!completion)
        throw std::invalid_argument("gCanvas WebGPU readback requires a completion callback");
    if (!frame_texture_)
        throw std::logic_error("gCanvas WebGPU readback requires a submitted frame");
    if (!pending_readback_.expired())
        throw std::logic_error("gCanvas WebGPU already has a pending readback");

    constexpr std::uint64_t alignment = 256;
    const std::uint64_t row_bytes = std::uint64_t(_width) * 4;
    const auto stride = (row_bytes + alignment - 1) / alignment * alignment;
    const auto bytes = stride * _height;
    if (bytes > limits_.maxBufferSize || bytes > std::numeric_limits<std::size_t>::max() ||
        stride > std::numeric_limits<std::uint32_t>::max())
        throw std::length_error("gCanvas WebGPU readback exceeds the device buffer limit");

    auto request = std::make_shared<ReadbackRequest>();
    request->instance = instance_;
    request->device = device_;
    request->result.width = _width;
    request->result.height = _height;
    request->result.pixels.resize(static_cast<std::size_t>(row_bytes * _height));
    const bool bgra = format_ == wgpu::TextureFormat::BGRA8Unorm;

    wgpu::BufferDescriptor descriptor{};
    descriptor.size = bytes;
    descriptor.usage = wgpu::BufferUsage::CopyDst | wgpu::BufferUsage::MapRead;
    const auto buffer = device_.CreateBuffer(&descriptor);
    wgpu::TexelCopyTextureInfo source{};
    source.texture = frame_texture_;
    wgpu::TexelCopyBufferInfo destination{};
    destination.buffer = buffer;
    destination.layout.bytesPerRow = static_cast<std::uint32_t>(stride);
    destination.layout.rowsPerImage = static_cast<std::uint32_t>(_height);
    const wgpu::Extent3D extent{static_cast<std::uint32_t>(_width),
                                static_cast<std::uint32_t>(_height), 1};
    const auto encoder = device_.CreateCommandEncoder();
    encoder.CopyTextureToBuffer(&source, &destination, &extent);
    const auto command = encoder.Finish();
    device_.GetQueue().Submit(1, &command);
    pending_readback_ = request;

    buffer.MapAsync(wgpu::MapMode::Read, 0, static_cast<std::size_t>(bytes),
                    wgpu::CallbackMode::AllowSpontaneous,
                    [buffer, request = std::move(request), completion = std::move(completion), bgra,
                     row_bytes = static_cast<std::size_t>(row_bytes),
                     stride = static_cast<std::size_t>(stride)](wgpu::MapAsyncStatus status,
                                                                wgpu::StringView message) mutable {
                        auto &result = request->result;
                        const bool mapped = status == wgpu::MapAsyncStatus::Success;
                        const auto *data =
                            mapped ? static_cast<const std::uint8_t *>(buffer.GetConstMappedRange())
                                   : nullptr;
                        if (data)
                        {
                            for (int y = 0; y < result.height; ++y)
                            {
                                auto *row = result.pixels.data() + y * row_bytes;
                                std::memcpy(row, data + y * stride, row_bytes);
                                if (bgra)
                                    for (std::size_t x = 0; x < row_bytes; x += 4)
                                        std::swap(row[x], row[x + 2]);
                            }
                        }
                        else
                        {
                            result.pixels.clear();
                            result.error = std::string_view(message);
                            if (result.error.empty())
                                result.error = "gCanvas WebGPU could not map the readback buffer";
                        }
                        if (mapped)
                            buffer.Unmap();
                        auto pixels = std::move(result);
                        request.reset();
                        completion(std::move(pixels));
                    });
}

void WebGpuContext::set_vsync(bool enabled)
{
    if (!enabled)
        throw std::logic_error("gCanvas WebGPU presentation timing is browser-managed");
}

void WebGpuContext::ensure_quad_capacity(std::size_t count) const
{
    const auto maximum = std::min<std::uint64_t>(limits_.maxBufferSize / sizeof(Quad),
                                                 std::numeric_limits<std::uint32_t>::max());
    if (count > maximum - quads_.size())
        throw std::length_error("gCanvas WebGPU instance buffer limit reached");
}

void WebGpuContext::record(Quad quad, Pipeline pipeline, std::uint32_t reference,
                           const Image *source)
{
    const auto *image = static_cast<const WebGpuImage *>(source);
    if (scissor_.empty())
        return;
    ensure_quad_capacity(1);
    const auto first = static_cast<std::uint32_t>(quads_.size());
    const bool paint_pipeline = pipeline == Pipeline::Paint || pipeline == Pipeline::PaintClip;
    const bool text = paint_pipeline && image && quad.shape[3] == 0 && quad.effect[0] == 3;
    const bool rect =
        paint_pipeline && !image && quad.shape[3] == 1 && quad.shape[2] == 0 && quad.effect[1] == 0;
    const auto old_offset = primitives_.offset();
    rhi::UnpackedPipelineKey key;
    key.shader.index = static_cast<std::uint16_t>(pipeline);
    key.sample_count = msaa_sample_count;
    if (rect || text)
    {
        key.shader = text ? glyph_ : analytic_;
        key.vertex_layout =
            text ? rhi::VertexLayout::MsdfGlyphVertex : rhi::VertexLayout::AnalyticInstance;
        key.clip_active = pipeline == Pipeline::PaintClip;
    }
    rhi::DrawBatch batch;
    batch.pipeline = rhi::PipelineKey::pack(key);
    batch.stencil_reference = reference;
    batch.first_instance = first;
    batch.vertex_byte_offset = old_offset;
    batch.scissor = {scissor_.x0, scissor_.y0, scissor_.x1 - scissor_.x0,
                     scissor_.y1 - scissor_.y0};
    const auto previous_size = bindings_.size();
    try
    {
        if (rect || text)
        {
            auto radii = quad.radii;
            if (rect)
            {
                const auto scale = (quad.top[2] - quad.top[0]) * _width * .5f / quad.shape[0];
                for (auto &radius : radii)
                    radius *= scale;
            }
            primitives_.append(
                {quad.top, quad.bottom, quad.uv, quad.color, radii, text ? quad.effect[1] : 0.f});
        }
        else
            quads_.push_back(quad);
        if (image)
        {
            // Retain the exact binding sampled by this draw across later image updates.
            if (bindings_.empty() || bindings_.back().regular.Get() != image->binding().Get())
                bindings_.push_back({image->binding(), image->primitive_binding()});
            batch.texture_binding = static_cast<std::uint32_t>(bindings_.size());
        }
        auto *last = graph_.last_batch();
        if (last && last->pipeline == batch.pipeline && last->stencil_reference == reference &&
            last->texture_binding == batch.texture_binding && last->scissor == batch.scissor)
        {
            ++last->instance_count;
            return;
        }
        graph_.append(batch);
    }
    catch (...)
    {
        bindings_.resize(previous_size);
        quads_.resize(first);
        primitives_.truncate(old_offset);
        throw;
    }
}

void WebGpuContext::prepare_layer_targets()
{
    while (layer_targets_.size() < layer_peak_)
    {
        wgpu::TextureDescriptor descriptor{};
        descriptor.size = {static_cast<std::uint32_t>(_width), static_cast<std::uint32_t>(_height),
                           1};
        descriptor.format = layer_format;
        descriptor.usage =
            wgpu::TextureUsage::RenderAttachment | wgpu::TextureUsage::TextureBinding;
        auto color = device_.CreateTexture(&descriptor).CreateView();
        descriptor.sampleCount = msaa_sample_count;
        descriptor.usage = wgpu::TextureUsage::RenderAttachment;
        auto msaa_color = device_.CreateTexture(&descriptor).CreateView();
        descriptor.format = stencil_format;
        auto stencil = device_.CreateTexture(&descriptor).CreateView();

        wgpu::BindGroupEntry entries[2]{};
        entries[0].textureView = color;
        entries[1].binding = 1;
        entries[1].sampler = device_.CreateSampler();
        wgpu::BindGroupDescriptor bind_group{};
        bind_group.layout = textures_;
        bind_group.entryCount = 2;
        bind_group.entries = entries;
        layer_targets_.push_back({std::move(color), std::move(msaa_color), std::move(stencil),
                                  device_.CreateBindGroup(&bind_group)});
    }
}

Image &WebGpuContext::create_image(const std::string &file_path, ImageConfig config)
{
    auto image = std::make_unique<WebGpuImage>(file_path, config);
    register_image(image.get());
    return own_image(std::move(image));
}

Image &WebGpuContext::create_image(int w, int h, int components, const unsigned char *data,
                                   std::size_t size, ImageConfig config)
{
    auto image = std::make_unique<WebGpuImage>(w, h, components, data, size, config);
    register_image(image.get());
    return own_image(std::move(image));
}

Font &WebGpuContext::create_font(const std::string &file_path)
{
    auto font = std::make_unique<WebGpuFont>(file_path);
    register_font(font.get());
    return own_font(std::move(font));
}

Font &WebGpuContext::create_font(const unsigned char *data, std::size_t size)
{
    auto font = std::make_unique<WebGpuFont>(data, size);
    register_font(font.get());
    return own_font(std::move(font));
}

void WebGpuContext::register_image(Image *image)
{
    auto *texture = static_cast<WebGpuImage *>(image);
    const bool sampled = std::any_of(bindings_.begin(), bindings_.end(), [&](const auto &entry) {
        return entry.regular.Get() == texture->binding().Get();
    });
    texture->upload(device_, textures_, primitive_layout_, globals_, limits_.maxTextureDimension2D,
                    sampled);
}

void WebGpuContext::register_font(Font *font)
{
    register_image(&font->get_image());
    static_cast<WebGpuFont *>(font)->release_uploaded_atlas();
}

void WebGpuContext::prepare()
{
    _default_font = &create_font(default_font.data(), default_font.size());
    use_default_font();
}

} // namespace

std::unique_ptr<Context> create_context(const CreateInfo &info)
{
    return std::make_unique<WebGpuContext>(info);
}

void read_pixels_async(Context &context, std::function<void(PixelReadback)> completion)
{
    auto *webgpu_canvas = dynamic_cast<WebGpuContext *>(&context);
    if (!webgpu_canvas)
        throw std::invalid_argument("Browser readback requires a gCanvas WebGPU context");
    webgpu_canvas->read_pixels_async(std::move(completion));
}
} // namespace gcanvas::webgpu
