#include "image_webgpu.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

#include <stb_image.h>

namespace gcanvas::webgpu
{
namespace
{
std::vector<std::uint8_t> downsample(const std::uint8_t *pixels, std::uint32_t width,
                                     std::uint32_t height, std::uint32_t next_width,
                                     std::uint32_t next_height)
{
    std::vector<std::uint8_t> result(std::size_t(next_width) * next_height * 4);
    for (std::uint32_t y = 0; y < next_height; ++y)
    {
        const auto top = y * height / next_height;
        const auto bottom = (y + 1) * height / next_height;
        for (std::uint32_t x = 0; x < next_width; ++x)
        {
            const auto left = x * width / next_width;
            const auto right = (x + 1) * width / next_width;
            const auto count = (right - left) * (bottom - top);
            for (std::size_t channel = 0; channel < 4; ++channel)
            {
                unsigned sum = 0;
                for (auto row = top; row < bottom; ++row)
                    for (auto column = left; column < right; ++column)
                        sum += pixels[(std::size_t(row) * width + column) * 4 + channel];
                result[(std::size_t(y) * next_width + x) * 4 + channel] =
                    static_cast<std::uint8_t>((sum + count / 2) / count);
            }
        }
    }
    return result;
}
} // namespace

WebGpuImage::WebGpuImage(const std::string &file_path, ImageConfig config)
{
    _imageConfig = config;
    _components = config.channel_mapping == ImageChannelMapping::CoverageR8 ? 1 : 4;
    int source_components = 0;
    std::unique_ptr<stbi_uc, decltype(&stbi_image_free)> data(
        stbi_load(file_path.c_str(), &_width, &_height, &source_components, _components),
        stbi_image_free);
    if (!data)
        throw std::runtime_error("Could not load image: " + file_path);
    if (_components == 1 && source_components != 1)
        throw std::invalid_argument("gCanvas coverage requires one R8 channel");
    assign_pixels(data.get(), required_pixel_bytes());
    set_name(file_path);
}

WebGpuImage::WebGpuImage(int width, int height, int components, const unsigned char *data,
                         std::size_t size, ImageConfig config)
{
    _width = width;
    _height = height;
    _components = components;
    _imageConfig = config;
    assign_pixels(data, size);
}

void WebGpuImage::upload(const wgpu::Device &device, const wgpu::BindGroupLayout &layout,
                         const wgpu::BindGroupLayout &primitive_layout, const wgpu::Buffer &globals,
                         std::uint32_t max_dimension, bool replace)
{
    const auto width = static_cast<std::uint32_t>(_width);
    const auto height = static_cast<std::uint32_t>(_height);
    const auto pixel_count = std::size_t(width) * height;
    if (width > max_dimension || height > max_dimension ||
        pixel_count > std::numeric_limits<std::size_t>::max() / 4)
        throw std::length_error("gCanvas image exceeds WebGPU texture limits");

    std::uint32_t mip_levels = 1;
    if (_imageConfig.mipmaps)
        for (auto dimension = std::max(width, height); dimension > 1; dimension /= 2)
            ++mip_levels;

    // Prepare all CPU levels before changing the GPU-visible image.
    std::vector<std::vector<std::uint8_t>> levels(mip_levels);
    const std::uint8_t *data = _pixels.data();
    if (_components != 4)
    {
        auto &rgba = levels.front();
        rgba.resize(pixel_count * 4);
        const bool coverage = _imageConfig.channel_mapping == ImageChannelMapping::CoverageR8;
        for (std::size_t index = 0; index < pixel_count; ++index)
        {
            const auto *source = data + index * _components;
            auto *target = rgba.data() + index * 4;
            target[0] = coverage ? 255 : source[0];
            target[1] = coverage ? 255 : (_components > 1 ? source[1] : 0);
            target[2] = coverage ? 255 : (_components > 2 ? source[2] : 0);
            target[3] = coverage ? source[0] : 255;
        }
        data = rgba.data();
    }
    for (std::uint32_t level = 1, w = width, h = height; level < mip_levels; ++level)
    {
        const auto next_width = std::max(1u, w / 2);
        const auto next_height = std::max(1u, h / 2);
        levels[level] =
            downsample(level == 1 ? data : levels[level - 1].data(), w, h, next_width, next_height);
        w = next_width;
        h = next_height;
    }

    if (!texture_ || replace)
    {
        wgpu::TextureDescriptor descriptor{};
        descriptor.size = {width, height, 1};
        descriptor.format = wgpu::TextureFormat::RGBA8Unorm;
        descriptor.usage = wgpu::TextureUsage::CopyDst | wgpu::TextureUsage::TextureBinding;
        descriptor.mipLevelCount = mip_levels;
        const auto texture = device.CreateTexture(&descriptor);

        wgpu::SamplerDescriptor sampler{};
        if (_imageConfig.imagefiltering == LINEAR)
        {
            sampler.magFilter = wgpu::FilterMode::Linear;
            sampler.minFilter = wgpu::FilterMode::Linear;
            sampler.mipmapFilter = wgpu::MipmapFilterMode::Linear;
        }
        wgpu::BindGroupEntry entries[2]{};
        entries[0].textureView = texture.CreateView();
        entries[1].binding = 1;
        entries[1].sampler = device.CreateSampler(&sampler);
        wgpu::BindGroupDescriptor bind_group{};
        bind_group.layout = layout;
        bind_group.entryCount = 2;
        bind_group.entries = entries;
        binding_ = device.CreateBindGroup(&bind_group);
        wgpu::BindGroupEntry slots[6]{};
        for (unsigned i = 0; i < 6; ++i)
        {
            slots[i].binding = i;
            if (i < 2)
            {
                slots[i].buffer = globals;
                slots[i].offset = i * 256;
                slots[i].size = i ? 32 : 48;
            }
            else if (i < 4)
                slots[i].textureView = entries[0].textureView;
            else
                slots[i].sampler = entries[1].sampler;
        }
        bind_group.layout = primitive_layout;
        bind_group.entryCount = 6;
        bind_group.entries = slots;
        primitive_binding_ = device.CreateBindGroup(&bind_group);
        texture_ = texture;
    }

    const auto queue = device.GetQueue();
    for (std::uint32_t level = 0, w = width, h = height; level < mip_levels; ++level)
    {
        wgpu::TexelCopyTextureInfo destination{};
        destination.texture = texture_;
        destination.mipLevel = level;
        wgpu::TexelCopyBufferLayout rows{};
        rows.bytesPerRow = w * 4;
        rows.rowsPerImage = h;
        const wgpu::Extent3D extent{w, h, 1};
        queue.WriteTexture(&destination, level == 0 ? data : levels[level].data(),
                           std::size_t(w) * h * 4, &rows, &extent);
        w = std::max(1u, w / 2);
        h = std::max(1u, h / 2);
    }
}

std::unique_ptr<Image> WebGpuFont::create_atlas(int width, int height, int components,
                                                const unsigned char *data)
{
    ImageConfig config{};
    if (components == 1)
        config.channel_mapping = ImageChannelMapping::CoverageR8;
    const auto size = std::size_t(width) * height * components;
    return std::make_unique<WebGpuImage>(width, height, components, data, size, config);
}
} // namespace gcanvas::webgpu
