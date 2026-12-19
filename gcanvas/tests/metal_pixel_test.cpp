#include "gcanvas/window.hpp"
#include "coverage_pixel_cases.hpp"

suite("gcanvas native Metal")
{
    it("draws coverage masks and composites clipped nested layers on a Cocoa drawable")
    {
        gcanvas::WindowConfig config{"Metal pixel test", 64, 64};
        config.backend = gcanvas::Backend::Metal;
        config.visible = false;
        config.vsync = true;
        auto window = gcanvas::Window::create(config);
        auto& canvas = window->create_context();
        check(canvas.backend() == gcanvas::Backend::Metal);
        gcanvas::test::verify_r8_coverage_pixels(canvas);
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.set_rect_mask(0, 0, 32, 64);
        canvas.begin_layer(0.5f);
        canvas.begin_layer(0.5f);
        canvas.set_fill_color(gcanvas::color(255, 0, 0, 255));
        canvas.fill_rounded_rect(0, 0, 64, 64, 6);
        canvas.end_layer();
        canvas.end_layer();
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        canvas.present_frame();
        const auto width = canvas.get_width();
        const auto height = canvas.get_height();
        check(pixels.size() == std::size_t(width) * height * 4);
        const auto left = 4 * ((height / 2) * width + width / 4);
        check(std::abs(int(pixels.at(left)) - 64) <= 2);
        check(pixels.at(left + 2) == 0);
        check(pixels.at(left + 2 * width) == 0);
    }
}
