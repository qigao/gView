#pragma once

#include "gcanvas/font.hpp"

#include <webgpu/webgpu_cpp.h>

namespace gcanvas::webgpu
{
class WebGpuImage final : public Image
{
  public:
    WebGpuImage(const std::string &file_path, ImageConfig config);
    WebGpuImage(int width, int height, int components, const unsigned char *data, std::size_t size,
                ImageConfig config);

    void upload(const wgpu::Device &device, const wgpu::BindGroupLayout &layout,
                const wgpu::BindGroupLayout &primitive_layout, const wgpu::Buffer &globals,
                std::uint32_t max_dimension, bool replace = false);
    const wgpu::BindGroup &primitive_binding() const
    {
        return primitive_binding_;
    }
    const wgpu::BindGroup &binding() const
    {
        return binding_;
    }

  private:
    wgpu::Texture texture_;
    wgpu::BindGroup binding_, primitive_binding_;
};

class WebGpuFont final : public Font
{
  public:
    explicit WebGpuFont(const std::string &file_path)
    {
        load_from_file(file_path);
    }
    WebGpuFont(const unsigned char *data, std::size_t size)
    {
        load_from_memory(data, size);
    }
    void release_uploaded_atlas()
    {
        release_atlas_pixels();
    }

  private:
    std::unique_ptr<Image> create_atlas(int width, int height, int components,
                                        const unsigned char *data) override;
};
} // namespace gcanvas::webgpu
