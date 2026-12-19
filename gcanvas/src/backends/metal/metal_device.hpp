#pragma once
#include "frontend/quad_context.hpp"
#include "gcanvas/backends/metal.hpp"

namespace gcanvas::metal
{
struct Texture;
using Binding = std::shared_ptr<Texture>;

// The command encoder retains all submitted resources until GPU completion.
class Device
{
  public:
    explicit Device(const CreateInfo &info);
    ~Device();
    Binding upload(int w, int h, const unsigned char *rgba, ImageConfig config);
    void resize(int width, int height);
    void set_vsync(bool enabled);
    void encode(const rhi::FramePacket &packet, const std::vector<Binding> &images,
                std::size_t depth, color clear);
    bool pending() const noexcept;
    std::size_t retained_layers() const noexcept;
    void present();
    std::vector<std::uint8_t> read_pixels();
    bool take_gpu_time_ms(double &ms);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace gcanvas::metal
