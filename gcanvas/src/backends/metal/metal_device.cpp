#import <Metal/Metal.h>
#import <QuartzCore/CAMetalLayer.h>
#import <TargetConditionals.h>

#include "metal_device.hpp"
#include "quad_shader.hpp"
#include <atomic>
#include <cstring>

namespace gcanvas::metal
{
using namespace frontend::quad;

struct Texture
{
    id<MTLTexture> image;
    id<MTLSamplerState> sampler;
};

namespace
{
constexpr auto format = MTLPixelFormatBGRA8Unorm;
constexpr auto stencil_format = MTLPixelFormatStencil8;

struct Target
{
    id<MTLTexture> color;
    id<MTLTexture> stencil;
};

void check_metal(bool success, const char *message)
{
    if (!success)
        throw std::runtime_error(message);
}

id<MTLDepthStencilState> stencil_state(id<MTLDevice> gpu, unsigned read, unsigned write,
                                       MTLStencilOperation operation)
{
    auto face = [MTLStencilDescriptor new];
    face.stencilCompareFunction = read ? MTLCompareFunctionEqual : MTLCompareFunctionAlways;
    face.readMask = read;
    face.writeMask = write;
    face.depthStencilPassOperation = operation;
    auto desc = [MTLDepthStencilDescriptor new];
    desc.backFaceStencil = face;
    desc.frontFaceStencil = face;
    auto state = [gpu newDepthStencilStateWithDescriptor:desc];
    check_metal(state != nil, "Metal stencil creation failed");
    return state;
}

id<MTLRenderPipelineState> create_pipeline(id<MTLDevice> gpu, id<MTLLibrary> library,
                                           bool composite, bool mask, bool additive)
{
    auto desc = [MTLRenderPipelineDescriptor new];
    desc.vertexFunction = [library newFunctionWithName:@"quad_vertex"];
    if (!mask)
        desc.fragmentFunction = [library newFunctionWithName:(composite ? @"composite" : @"paint")];
    desc.stencilAttachmentPixelFormat = stencil_format;
    auto color = desc.colorAttachments[0];
    color.pixelFormat = format;
    color.writeMask = mask ? MTLColorWriteMaskNone : MTLColorWriteMaskAll;
    color.blendingEnabled = !mask;
    color.sourceRGBBlendFactor = composite ? MTLBlendFactorOne : MTLBlendFactorSourceAlpha;
    color.destinationRGBBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
    color.sourceAlphaBlendFactor = MTLBlendFactorOne;
    color.destinationAlphaBlendFactor =
        additive ? MTLBlendFactorOne : MTLBlendFactorOneMinusSourceAlpha;
    NSError *error = nil;
    auto result = [gpu newRenderPipelineStateWithDescriptor:desc error:&error];
    if (!result)
        throw std::runtime_error(error.localizedDescription.UTF8String
                                     ?: "Metal pipeline creation failed");
    return result;
}

struct Timing
{
    std::atomic<std::uint64_t> duration{0};
    std::atomic<bool> failed{false};
};

void submit(id<MTLCommandBuffer> command, std::shared_ptr<Timing> timing)
{
    [command addCompletedHandler:^(id<MTLCommandBuffer> completed) {
      if (completed.status == MTLCommandBufferStatusError)
          timing->failed.store(true);
      const auto seconds = completed.GPUEndTime - completed.GPUStartTime;
      if (completed.GPUStartTime > 0 && seconds > 0)
          timing->duration.store(static_cast<std::uint64_t>(seconds * 1e9));
    }];
    [command commit];
}
} // namespace

struct Device::Impl
{
    CAMetalLayer *layer;
    id<MTLDevice> gpu;
    id<MTLCommandQueue> queue;
    id<CAMetalDrawable> drawable;
    id<MTLCommandBuffer> command;
    id<MTLRenderPipelineState> paint[2], composite[2], mask;
    id<MTLDepthStencilState> stencil[static_cast<unsigned>(Pipeline::Count)];
    id<MTLSamplerState> samplers[4];
    Target root;
    std::vector<Target> layers;
    Binding white;
    std::shared_ptr<Timing> timing = std::make_shared<Timing>();
    int width = 0, height = 0;
    bool additive = false;

    id<MTLTexture> attachment(MTLPixelFormat pixel, int w, int h)
    {
        auto desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:pixel
                                                                       width:w
                                                                      height:h
                                                                   mipmapped:NO];
        desc.storageMode = MTLStorageModePrivate;
        desc.usage = pixel == stencil_format
                         ? MTLTextureUsageRenderTarget
                         : MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        auto image = [gpu newTextureWithDescriptor:desc];
        check_metal(image != nil, "Cannot allocate Metal attachment");
        return image;
    }

    void pass(id<MTLCommandBuffer> buffer, id<MTLBuffer> vertices, Target target,
              const rhi::RenderPassCmd &segment, const std::vector<Binding> &images, color clear)
    {
        auto desc = [MTLRenderPassDescriptor renderPassDescriptor];
        auto output = desc.colorAttachments[0];
        output.texture = target.color;
        output.loadAction =
            segment.load_action == rhi::LoadAction::Clear ? MTLLoadActionClear : MTLLoadActionLoad;
        output.storeAction = MTLStoreActionStore;
        const double a = segment.layer_depth ? 0 : clear.af();
        output.clearColor = MTLClearColorMake(clear.rf() * a, clear.gf() * a, clear.bf() * a, a);
        desc.stencilAttachment.texture = target.stencil;
        desc.stencilAttachment.loadAction =
            segment.load_stencil ? MTLLoadActionLoad : MTLLoadActionClear;
        desc.stencilAttachment.storeAction =
            segment.preserve_stencil_on_store ? MTLStoreActionStore : MTLStoreActionDontCare;
        auto encoder = [buffer renderCommandEncoderWithDescriptor:desc];
        check_metal(encoder != nil, "Cannot create Metal render encoder");
        const unsigned alpha = additive && !segment.layer_depth;
        for (const auto &batch : segment.batches)
        {
            auto index = rhi::PipelineKey::unpack(batch.pipeline).shader.index;
            const auto kind = static_cast<Pipeline>(index);
            const bool merge = kind == Pipeline::Composite || kind == Pipeline::CompositeClip;
            const bool write = kind >= Pipeline::InvertPath && kind <= Pipeline::WriteClip;
            [encoder setRenderPipelineState:(merge   ? composite[alpha]
                                             : write ? mask
                                                     : paint[alpha])];
            [encoder setDepthStencilState:stencil[index]];
            [encoder setStencilReferenceValue:batch.stencil_reference];
            const auto &r = batch.scissor;
            const MTLScissorRect scissor{NSUInteger(r.x), NSUInteger(r.y), NSUInteger(r.width),
                                         NSUInteger(r.height)};
            [encoder setScissorRect:scissor];
            [encoder setVertexBuffer:vertices offset:sizeof(Quad) * batch.first_instance atIndex:0];
            const auto &texture = batch.texture_binding ? images[batch.texture_binding - 1] : white;
            [encoder setFragmentTexture:(merge ? layers[segment.layer_depth].color : texture->image)
                                atIndex:0];
            [encoder setFragmentSamplerState:texture->sampler atIndex:0];
            [encoder drawPrimitives:MTLPrimitiveTypeTriangle
                        vertexStart:0
                        vertexCount:6
                      instanceCount:batch.instance_count];
        }
        [encoder endEncoding];
    }
};

Device::Device(const CreateInfo &info) : impl_(std::make_unique<Impl>())
{
    @autoreleasepool
    {
        auto &p = *impl_;
        p.layer = (__bridge CAMetalLayer *)info.layer;
        check_metal([p.layer isKindOfClass:CAMetalLayer.class], "Expected a CAMetalLayer");
        p.gpu = p.layer.device ?: MTLCreateSystemDefaultDevice();
        p.queue = [p.gpu newCommandQueue];
        check_metal(p.queue != nil, "Metal device or command queue unavailable");
        p.layer.device = p.gpu;
        p.layer.pixelFormat = format;
        p.layer.framebufferOnly = NO;
        set_vsync(info.vsync);
        NSError *error = nil;
        auto library = [p.gpu newLibraryWithSource:[NSString stringWithUTF8String:quad_shader]
                                           options:nil
                                             error:&error];
        if (!library)
            throw std::runtime_error(error.localizedDescription.UTF8String
                                         ?: "MSL compilation failed");
        p.additive = info.target_alpha == TargetAlphaMode::CanvasAdditive;
        for (unsigned i = 0; i <= unsigned(p.additive); ++i)
        {
            p.paint[i] = create_pipeline(p.gpu, library, false, false, i);
            p.composite[i] = create_pipeline(p.gpu, library, true, false, i);
        }
        p.mask = create_pipeline(p.gpu, library, false, true, false);
        auto bind = [&](Pipeline kind, unsigned read, unsigned write, MTLStencilOperation op) {
            p.stencil[static_cast<unsigned>(kind)] = stencil_state(p.gpu, read, write, op);
        };
        bind(Pipeline::Paint, 0, 0, MTLStencilOperationKeep);
        bind(Pipeline::PaintClip, clip_bit, 0, MTLStencilOperationKeep);
        bind(Pipeline::PaintPath, path_bit, 0, MTLStencilOperationKeep);
        bind(Pipeline::PaintPathClip, path_bit | clip_bit, 0, MTLStencilOperationKeep);
        bind(Pipeline::InvertPath, 0, path_bit, MTLStencilOperationInvert);
        bind(Pipeline::SetPath, 0, path_bit, MTLStencilOperationReplace);
        bind(Pipeline::ClearPath, 0, path_bit, MTLStencilOperationZero);
        bind(Pipeline::WriteClip, 0, clip_bit, MTLStencilOperationReplace);
        bind(Pipeline::Composite, 0, 0, MTLStencilOperationKeep);
        bind(Pipeline::CompositeClip, clip_bit, 0, MTLStencilOperationKeep);
        for (unsigned i = 0; i < 4; ++i)
        {
            auto desc = [MTLSamplerDescriptor new];
            desc.minFilter = desc.magFilter =
                i & 1 ? MTLSamplerMinMagFilterLinear : MTLSamplerMinMagFilterNearest;
            if (i & 2)
                desc.mipFilter = MTLSamplerMipFilterLinear;
            p.samplers[i] = [p.gpu newSamplerStateWithDescriptor:desc];
            check_metal(p.samplers[i] != nil, "Metal sampler creation failed");
        }
        p.white = upload(1, 1, white_pixel, {});
    }
}

Device::~Device() = default;

Binding Device::upload(int w, int h, const unsigned char *rgba, ImageConfig config)
{
    @autoreleasepool
    {
        auto &p = *impl_;
        auto desc =
            [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                                                               width:w
                                                              height:h
                                                           mipmapped:config.mipmaps];
        desc.usage = MTLTextureUsageShaderRead;
        auto image = [p.gpu newTextureWithDescriptor:desc];
        check_metal(image != nil, "Metal sampled texture allocation failed");
        [image replaceRegion:MTLRegionMake2D(0, 0, w, h)
                 mipmapLevel:0
                   withBytes:rgba
                 bytesPerRow:4 * w];
        if (config.mipmaps && (w > 1 || h > 1))
        {
            auto command = [p.queue commandBuffer];
            auto blit = [command blitCommandEncoder];
            check_metal(blit != nil, "Cannot create Metal mipmap encoder");
            [blit generateMipmapsForTexture:image];
            [blit endEncoding];
            [command commit];
        }
        auto texture = std::make_shared<Texture>();
        texture->image = image;
        texture->sampler = p.samplers[(config.mipmaps ? 2 : 0) + (config.imagefiltering == LINEAR)];
        return texture;
    }
}

void Device::resize(int width, int height)
{
    @autoreleasepool
    {
        auto &p = *impl_;
        if (width == p.width && height == p.height)
            return;
        auto stencil = p.attachment(stencil_format, width, height);
        p.layer.drawableSize = CGSizeMake(width, height);
        p.width = width;
        p.height = height;
        p.root.stencil = stencil;
        p.layers.clear();
    }
}

void Device::set_vsync(bool enabled)
{
#if TARGET_OS_OSX
    impl_->layer.displaySyncEnabled = enabled;
#else
    if (!enabled)
        throw std::invalid_argument("UIKit controls Metal display synchronization");
#endif
}

bool Device::pending() const noexcept
{
    return impl_->drawable != nil;
}
std::size_t Device::retained_layers() const noexcept
{
    return impl_->layers.size();
}

void Device::encode(const rhi::FramePacket &packet, const std::vector<Binding> &images,
                    std::size_t depth, color clear)
{
    @autoreleasepool
    {
        static_assert(sizeof(Quad) == 112, "MSL Quad layout");
        auto &p = *impl_;
        if (p.timing->failed.exchange(false))
            throw std::runtime_error("Metal command buffer failed");
        while (p.layers.size() < depth)
            p.layers.push_back({p.attachment(format, p.width, p.height),
                                p.attachment(stencil_format, p.width, p.height)});
        id<MTLBuffer> vertices = nil;
        if (!packet.vertex_bytes.empty())
        {
            vertices = [p.gpu newBufferWithBytes:packet.vertex_bytes.data()
                                          length:packet.vertex_bytes.size()
                                         options:MTLResourceStorageModeShared];
            check_metal(vertices != nil, "Metal instance buffer allocation failed");
        }
        auto drawable = [p.layer nextDrawable];
        check_metal(drawable != nil, "CAMetalLayer has no drawable");
        auto command = [p.queue commandBuffer];
        check_metal(command != nil, "Cannot create Metal command buffer");
        for (const auto &segment : packet.passes)
        {
            const Target target = segment.layer_depth ? p.layers[segment.layer_depth - 1]
                                                      : Target{drawable.texture, p.root.stencil};
            p.pass(command, vertices, target, segment, images, clear);
        }
        p.drawable = drawable;
        p.command = command;
    }
}

void Device::present()
{
    @autoreleasepool
    {
        auto &p = *impl_;
        if (!p.drawable)
            return;
        auto command = p.command ?: [p.queue commandBuffer];
        check_metal(command != nil, "Cannot submit Metal presentation");
        [command presentDrawable:p.drawable];
        if (p.command)
            submit(command, p.timing);
        else
            [command commit];
        p.command = nil;
        p.drawable = nil;
    }
}

std::vector<std::uint8_t> Device::read_pixels()
{
    @autoreleasepool
    {
        auto &p = *impl_;
        check_metal(p.drawable != nil, "Read Metal pixels after draw and before present");
        auto command = p.command ?: [p.queue commandBuffer];
        const NSUInteger stride = (NSUInteger(p.width) * 4 + 255) & ~NSUInteger(255);
        auto buffer = [p.gpu newBufferWithLength:stride * p.height
                                         options:MTLResourceStorageModeShared];
        check_metal(buffer != nil, "Metal readback buffer unavailable");
        auto blit = [command blitCommandEncoder];
        check_metal(blit != nil, "Metal readback encoder unavailable");
        [blit copyFromTexture:p.drawable.texture
                         sourceSlice:0
                         sourceLevel:0
                        sourceOrigin:MTLOriginMake(0, 0, 0)
                          sourceSize:MTLSizeMake(p.width, p.height, 1)
                            toBuffer:buffer
                   destinationOffset:0
              destinationBytesPerRow:stride
            destinationBytesPerImage:stride * p.height];
        [blit endEncoding];
        [command commit];
        p.command = nil;
        [command waitUntilCompleted];
        check_metal(command.status == MTLCommandBufferStatusCompleted, "Metal readback failed");
        std::vector<std::uint8_t> result(std::size_t(p.width) * p.height * 4);
        for (int y = 0; y < p.height; ++y)
            std::memcpy(result.data() + std::size_t(y) * p.width * 4,
                        static_cast<const std::uint8_t *>(buffer.contents) + y * stride,
                        p.width * 4);
        for (std::size_t i = 0; i < result.size(); i += 4)
            std::swap(result[i], result[i + 2]);
        return result;
    }
}

bool Device::take_gpu_time_ms(double &ms)
{
    const auto ns = impl_->timing->duration.exchange(0);
    if (!ns)
        return false;
    ms = double(ns) / 1e6;
    return true;
}
} // namespace gcanvas::metal
