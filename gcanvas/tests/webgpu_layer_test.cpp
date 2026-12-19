#include "gcanvas/backends/webgpu.hpp"

#include <emscripten.h>
#include <emscripten/html5.h>

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace
{
void report(const char *state, const char *message)
{
    EM_ASM(
        {
            const status = document.getElementById('status');
            if (status.dataset.state != 'error')
            {
                status.dataset.state = UTF8ToString($0);
                status.textContent = UTF8ToString($1);
            }
        },
        state, message);
}

void report_gpu_error(wgpu::StringView message)
{
    const std::string text{std::string_view(message)};
    report("error", text.c_str());
}

template <typename Exception, typename Call> void require_throws(Call call, const char *failure)
{
    try
    {
        call();
    }
    catch (const Exception &)
    {
        return;
    }
    throw std::runtime_error(failure);
}

void check_pixel(const gcanvas::webgpu::PixelReadback &result, int x, int y,
                 std::array<int, 4> expected)
{
    const auto offset = (static_cast<std::size_t>(y) * result.width + x) * 4;
    for (std::size_t channel = 0; channel < 4; ++channel)
    {
        if (std::abs(static_cast<int>(result.pixels[offset + channel]) - expected[channel]) > 1)
            throw std::runtime_error("Layer pixel mismatch at " + std::to_string(x) + ", " +
                                     std::to_string(y) + ", channel " + std::to_string(channel) +
                                     ". Expected " + std::to_string(expected[channel]) + ", got " +
                                     std::to_string(result.pixels[offset + channel]));
    }
}

bool test(double, void *userdata)
{
    using gcanvas::color;
    using gcanvas::webgpu::read_pixels_async;
    std::unique_ptr<gcanvas::Context> canvas(static_cast<gcanvas::Context *>(userdata));
    try
    {
        canvas->resize_context(65, 39);
        canvas->set_metrics({65, 39});
        canvas->set_clear_color(color(0, 0, 0, 0));
        canvas->set_convex_mask({{0, 0}, {32, 0}, {32, 25}, {0, 25}});
        canvas->begin_layer(0.5f);
        require_throws<std::logic_error>([&] { canvas->draw_frame(); },
                                         "Unbalanced layer accepted draw_frame");
        canvas->set_fill_color(color(255, 0, 0));
        canvas->fill_rect(4, 4, 40, 18);
        canvas->set_rect_mask(7, 7, 15, 12);
        canvas->begin_layer(0.5f);
        require_throws<std::length_error>([&] { canvas->begin_layer(0.5f); },
                                          "Layer nesting budget was exceeded");
        canvas->set_fill_color(color(0, 255, 0));
        canvas->fill_rect(0, 0, 60, 40);
        canvas->end_layer();
        canvas->end_layer();
        require_throws<std::logic_error>([&] { canvas->resize_context(66, 39); },
                                         "Recorded layer frame permitted resize");

        canvas->set_fill_color(color(0, 0, 255));
        canvas->fill_rect(30, 5, 6, 14);
        canvas->set_convex_mask({});
        canvas->fill_rect(0, 0, 65, 39);
        canvas->remove_rect_mask();
        canvas->begin_layer(0.25f);
        canvas->set_fill_color(color(255, 255, 255));
        canvas->fill_rect(45, 30, 20, 9);
        canvas->end_layer();
        const std::array<unsigned char, 4> red{255, 0, 0, 255};
        const std::array<unsigned char, 4> green{0, 255, 0, 255};
        auto &image = canvas->create_image(1, 1, 4, red.data(), red.size());
        canvas->draw_image(0, 29, 10, 10, image);
        image.update_data(green.data(), green.size());
        canvas->draw_image(10, 29, 10, 10, image);
        canvas->draw_frame();
        read_pixels_async(*canvas, [](gcanvas::webgpu::PixelReadback result) {
            try
            {
                if (!result.error.empty())
                    throw std::runtime_error(result.error);
                if (result.width != 65 || result.height != 39 ||
                    result.pixels.size() != 65 * 39 * 4)
                    throw std::runtime_error("Unexpected readback dimensions or row padding");
                check_pixel(result, 2, 2, {0, 0, 0, 0});
                check_pixel(result, 5, 8, {128, 0, 0, 128});
                check_pixel(result, 10, 10, {64, 64, 0, 128});
                check_pixel(result, 30, 8, {0, 0, 255, 255});
                check_pixel(result, 33, 8, {0, 0, 0, 0});
                check_pixel(result, 56, 38, {64, 64, 64, 64});
                check_pixel(result, 5, 34, {255, 0, 0, 255});
                check_pixel(result, 15, 34, {0, 255, 0, 255});
                report("ready", "WebGPU layer and readback tests passed");
            }
            catch (const std::exception &error)
            {
                report("error", error.what());
            }
        });
        require_throws<std::logic_error>([&] { read_pixels_async(*canvas, [](auto) {}); },
                                         "Concurrent readback was accepted");
        canvas->present_frame();
        require_throws<std::logic_error>([&] { read_pixels_async(*canvas, [](auto) {}); },
                                         "Closed frame permitted readback");
        // The canvas is destroyed before the map callback runs.
    }
    catch (const std::exception &error)
    {
        report("error", error.what());
    }
    return false;
}
} // namespace

int main()
{
    const auto instance = wgpu::CreateInstance();
    instance.RequestAdapter(
        nullptr, wgpu::CallbackMode::AllowSpontaneous,
        [instance](wgpu::RequestAdapterStatus status, wgpu::Adapter adapter,
                   wgpu::StringView error) {
            if (status != wgpu::RequestAdapterStatus::Success)
            {
                report_gpu_error(error);
                return;
            }
            wgpu::DeviceDescriptor descriptor{};
            descriptor.SetUncapturedErrorCallback(
                [](const wgpu::Device &, wgpu::ErrorType, wgpu::StringView message) {
                    report_gpu_error(message);
                });
            adapter.RequestDevice(
                &descriptor, wgpu::CallbackMode::AllowSpontaneous,
                [instance, adapter](wgpu::RequestDeviceStatus device_status, wgpu::Device device,
                                    wgpu::StringView message) {
                    if (device_status != wgpu::RequestDeviceStatus::Success)
                    {
                        report_gpu_error(message);
                        return;
                    }
                    try
                    {
                        gcanvas::webgpu::CreateInfo info{instance, adapter, device};
                        info.resource_limits.max_layer_depth = 2;
                        auto canvas = gcanvas::webgpu::create_context(info);
                        if (emscripten_request_animation_frame(test, canvas.get()) > 0)
                            canvas.release();
                        else
                            report("error", "Could not schedule browser test");
                    }
                    catch (const std::exception &exception)
                    {
                        report("error", exception.what());
                    }
                });
        });
}
