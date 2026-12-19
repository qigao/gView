#pragma once

#include "tinytest.hpp"

#include <gcanvas/context.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace gcanvas::test
{
    // Real framebuffer oracle shared by the existing desktop and EGL tests.
    // The atlas is deliberately five bytes wide, with unequal rows and a
    // cropped three-texel span. No backend-private texture access is needed.
    inline void verify_r8_coverage_pixels(Context& canvas)
    {
        if (canvas.metrics().width < 32 || canvas.metrics().height < 32)
            check(false, "%s", (std::string("R8 coverage test requires a 32x32 canvas")).c_str());

        const ImageConfig coverage_config{false, NEAREST, ImageChannelMapping::CoverageR8};
        const std::array<std::uint8_t, 4> rgba{255, 255, 255, 255};
        bool rejected = false;
        try
        {
            canvas.create_image(1, 1, 4, rgba.data(), rgba.size(), coverage_config);
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }
        if (!rejected)
            check(false, "%s", (std::string("R8 coverage accepted a multichannel image")).c_str());

        const std::array<std::uint8_t, 10> source{
            19, 0, 128, 255, 43,
            71, 255, 128, 0, 103};
        const std::array<std::uint8_t, 10> changed{
            19, 255, 128, 0, 43,
            71, 0, 128, 255, 103};
        auto& mask = canvas.create_image(5, 2, 1, source.data(), source.size(), coverage_config);
        auto& native = canvas.create_image(5, 2, 1, source.data(), source.size(),
                                           ImageConfig{false, NEAREST});
        if (mask.get_channels() != 1 || mask.pixels() !=
            std::vector<std::uint8_t>(source.begin(), source.end()))
            check(false, "%s", (std::string("R8 coverage changed retained source storage")).c_str());

        using RGB = std::array<int, 3>;
        const auto expected_ink = [](int coverage) -> RGB {
            const double alpha = (static_cast<double>(coverage) / 255.0) * (128.0 / 255.0);
            return {static_cast<int>(std::lround(200.0 * alpha)),
                    static_cast<int>(std::lround(100.0 * alpha)),
                    static_cast<int>(std::lround(50.0 * alpha))};
        };
        const auto check_pixel = [&](const std::vector<std::uint8_t>& pixels,
                                     int logical_x, int logical_y, const RGB& expected) {
            const auto& metrics = canvas.metrics();
            const int width = canvas.get_width();
            const int height = canvas.get_height();
            const int x = static_cast<int>(std::lround(
                (logical_x + metrics.offset_x) * metrics.scale_x * metrics.dpi_scale));
            const int top_y = static_cast<int>(std::lround(
                (logical_y + metrics.offset_y) * metrics.scale_y * metrics.dpi_scale));
            const bool bottom_up = canvas.backend() == Backend::OpenGL ||
                                   canvas.backend() == Backend::OpenGLES;
            const int y = bottom_up ? height - 1 - top_y : top_y;
            if (pixels.size() != static_cast<std::size_t>(width) * height * 4U ||
                x < 0 || x >= width || y < 0 || y >= height)
                check(false, "%s", (std::string("R8 coverage readback extent mismatch")).c_str());
            const std::size_t offset = (static_cast<std::size_t>(y) * width + x) * 4U;
            // Only RGB is compared: the ordinary canvas's framebuffer-alpha
            // policy is independently qualified and is not changed here.
            for (std::size_t channel = 0; channel < expected.size(); ++channel)
            {
                const int actual = pixels[offset + channel];
                if (std::abs(actual - expected[channel]) > 8)
                    check(false, "%s", (std::string("R8 coverage pixel (" + std::to_string(logical_x) +
                        "," + std::to_string(logical_y) + ") channel " +
                        std::to_string(channel) + ": actual=" + std::to_string(actual) +
                        " expected=" + std::to_string(expected[channel]))).c_str());
            }
        };
        const auto frame = [&](bool clipped) {
            canvas.set_clear_color(color(0, 0, 0, 255));
            canvas.set_fill_color(color(200, 100, 50, 128));
            if (clipped)
                canvas.set_rect_mask(2, 2, 12, 12);
            canvas.draw_image(2, 2, 18, 12, mask, 1, 0, 3, 2, true);
            if (clipped)
                canvas.remove_rect_mask();
            canvas.draw_image(22, 2, 6, 6, native, 2, 0, 1, 1, false);
            canvas.draw_frame();
            auto pixels = canvas.read_pixels();
            canvas.present_frame();
            return pixels;
        };

        auto pixels = frame(false);
        for (int row = 0; row < 2; ++row)
            for (int col = 0; col < 3; ++col)
                check_pixel(pixels, 5 + col * 6, 5 + row * 6,
                    expected_ink(source[static_cast<std::size_t>(row * 5 + col + 1)]));
        check_pixel(pixels, 25, 5, {128, 0, 0});
        check_pixel(pixels, 20, 18, {0, 0, 0});

        mask.update_data(changed.data(), changed.size());
        if (mask.pixels() != std::vector<std::uint8_t>(changed.begin(), changed.end()))
            check(false, "%s", (std::string("R8 coverage update changed retained byte extent")).c_str());
        pixels = frame(true);
        for (int row = 0; row < 2; ++row)
            for (int col = 0; col < 3; ++col)
                check_pixel(pixels, 5 + col * 6, 5 + row * 6,
                    expected_ink(col == 2 ? 0 :
                        changed[static_cast<std::size_t>(row * 5 + col + 1)]));
        check_pixel(pixels, 25, 5, {128, 0, 0});
    }
} // namespace gcanvas::test
