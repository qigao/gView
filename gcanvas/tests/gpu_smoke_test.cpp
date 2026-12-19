#define TINYTEST_NO_MAIN

namespace
{
    const char* g_backend = nullptr;
}

#include "gcanvas/window.hpp"
#include "native_window_callbacks.hpp"
#include "window_impl.hpp"
#include "material_pixel_cases.hpp"
#include "coverage_pixel_cases.hpp"
#if defined(GCANVAS_TEST_OPENGL)
#include <glad/glad.h>
#include "gcanvas/backends/opengl.hpp"
#include "capture_pixel_cases.hpp"
#endif
#if defined(GCANVAS_TEST_VULKAN)
#include "gcanvas/backends/vulkan.hpp"
#include "vulkan_capture_pixel_cases.hpp"
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#ifdef GCANVAS_HAS_X11
#define GLFW_EXPOSE_NATIVE_X11
#include <GLFW/glfw3native.h>
#include <X11/XKBlib.h>
#include <xkbcommon/xkbcommon.h>
#endif

namespace
{
#ifdef GCANVAS_HAS_X11
    void verify_x11_pointer_capture(gcanvas::Window& window, gcanvas::WindowConfig config)
    {
        auto* native = static_cast<gcanvas::WindowImpl&>(window)._glfw_window;
        // Xvfb/native X11 tests use a mapped window and a separate actual X client.
        glfwShowWindow(native);
        Display* display = glfwGetX11Display();
        XSync(display, False);
        const auto xid = glfwGetX11Window(native);
        std::unique_ptr<Display, decltype(&XCloseDisplay)> peer(XOpenDisplay(nullptr), XCloseDisplay);
        if (!peer) check(false, "%s", (std::string("cannot open independent X11 test client")).c_str());
        const auto root = DefaultRootWindow(peer.get());
        config.title = "gCanvas X11 capture sibling";
        config.visible = true;
        auto sibling = gcanvas::Window::create(config);
        auto* sibling_native = static_cast<gcanvas::WindowImpl&>(*sibling)._glfw_window;
        const auto sibling_xid = glfwGetX11Window(sibling_native);
        XSync(display, False);
        XSetInputFocus(peer.get(), xid, RevertToPointerRoot, CurrentTime);
        XSync(peer.get(), False);
        window.poll_events();
        if (!window.supports_pointer_capture())
            check(false, "%s", (std::string("X11 capture unavailable")).c_str());

        const auto peer_grab = [&] {
            return XGrabPointer(peer.get(), root, False, ButtonPressMask | ButtonReleaseMask,
                                GrabModeAsync, GrabModeAsync, None, None, CurrentTime);
        };
        const auto peer_release = [&] {
            XUngrabPointer(peer.get(), CurrentTime);
            XSync(peer.get(), False);
        };
        // Establish that native acquisition errors propagate and do not publish ownership.
        if (peer_grab() != GrabSuccess)
            check(false, "%s", (std::string("peer could not acquire initial X11 pointer grab")).c_str());
        bool rejected = false;
        try { window.set_pointer_capture(true); }
        catch (const std::runtime_error&) { rejected = true; }
        peer_release();
        if (!rejected || window.has_pointer_capture())
            check(false, "%s", (std::string("failed X11 grab published capture ownership")).c_str());

        window.set_pointer_capture(true);
        window.set_pointer_capture(true);
        if (!window.has_pointer_capture() || peer_grab() != AlreadyGrabbed)
            check(false, "%s", (std::string("X11 capture did not own the server grab")).c_str());

        bool sibling_rejected = false;
        try { sibling->set_pointer_capture(true); }
        catch (const std::logic_error&) { sibling_rejected = true; }
        sibling->set_pointer_capture(false);
        if (!sibling_rejected || sibling->has_pointer_capture() ||
            !window.has_pointer_capture() || peer_grab() != AlreadyGrabbed)
            check(false, "%s", (std::string("X11 sibling changed another window's capture")).c_str());

        // Move the real pointer outside the client rectangle. GLFW must still
        // deliver the motion to the original gCanvas window, unconstrained.
        std::optional<gcanvas::mouse_move_event> moved;
        auto motion = window.subscribe_mouse_move_listener(
            [&](gcanvas::mouse_move_event event) { moved = event; });
        int root_x = 0, root_y = 0;
        ::Window child = None;
        XTranslateCoordinates(display, xid, DefaultRootWindow(display), 0, 0,
                              &root_x, &root_y, &child);
        const int screen_width = DisplayWidth(peer.get(), DefaultScreen(peer.get()));
        const int outside_x = root_x > 1 ? root_x - 1 : screen_width - 1;
        XWarpPointer(peer.get(), None, root, 0, 0, 0, 0, outside_x, root_y);
        XSync(peer.get(), False);
        window.poll_events();
        if (!moved || (moved->x >= 0 && moved->x < window.get_width()))
            check(false, "%s", (std::string("X11 grab did not deliver outside-window motion")).c_str());

        bool focus_lost = false;
        auto focus = window.subscribe_focus_listener([&](gcanvas::focus_event event) {
            if (!event.focused)
                focus_lost = !window.has_pointer_capture();
        });
        XSetInputFocus(peer.get(), sibling_xid, RevertToPointerRoot, CurrentTime);
        XSync(peer.get(), False);
        window.poll_events();
        if (!focus_lost || window.has_pointer_capture() || peer_grab() != GrabSuccess)
            check(false, "%s", (std::string("X11 focus loss did not release server grab before notification")).c_str());
        peer_release();

        sibling->set_pointer_capture(true);
        if (!sibling->has_pointer_capture() || window.has_pointer_capture() ||
            peer_grab() != AlreadyGrabbed)
            check(false, "%s", (std::string("X11 sibling did not acquire its own capture")).c_str());
        sibling->close();
        if (sibling->has_pointer_capture() || peer_grab() != GrabSuccess)
            check(false, "%s", (std::string("Closing the X11 sibling retained the server grab")).c_str());
        peer_release();
        sibling.reset();
        if (config.backend == gcanvas::Backend::OpenGL)
            glfwMakeContextCurrent(native);

        XSetInputFocus(peer.get(), xid, RevertToPointerRoot, CurrentTime);
        XSync(peer.get(), False);
        window.poll_events();
        window.set_pointer_capture(true);
        window.set_pointer_capture(false);
        window.set_pointer_capture(false);
        if (window.has_pointer_capture() || peer_grab() != GrabSuccess)
            check(false, "%s", (std::string("X11 explicit release retained server grab")).c_str());
        peer_release();
        glfwHideWindow(native);
        window.poll_events();
    }
#endif

    bool near_channel(std::uint8_t actual, std::uint8_t expected)
    {
        constexpr int tolerance = 8;
        return std::abs(static_cast<int>(actual) - static_cast<int>(expected)) <= tolerance;
    }

    bool verify_uniform_color(const std::vector<std::uint8_t>& pixels, gcanvas::color expected)
    {
        if (pixels.size() < 4 || pixels.size() % 4 != 0)
        {
            return false;
        }
        const std::size_t center = (pixels.size() / 8U) * 4U;
        return near_channel(pixels[center], expected.r()) &&
               near_channel(pixels[center + 1U], expected.g()) &&
               near_channel(pixels[center + 2U], expected.b()) &&
               near_channel(pixels[center + 3U], expected.a());
    }

    bool render_and_verify(gcanvas::Context& canvas, int width, int height, gcanvas::color color)
    {
        canvas.set_clear_color(color);
        canvas.set_fill_color(color);
        canvas.fill_rect(0.0f, 0.0f, static_cast<float>(width), static_cast<float>(height));
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        const bool verified = verify_uniform_color(pixels, color);
        canvas.present_frame();
        return verified;
    }

    bool render_image_and_verify(gcanvas::Context& canvas, gcanvas::Image& image, int width,
                                 int height, gcanvas::color expected)
    {
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.draw_image(0.0f, 0.0f, static_cast<float>(width), static_cast<float>(height), image);
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        const bool verified = verify_uniform_color(pixels, expected);
        canvas.present_frame();
        return verified;
    }

#if defined(GCANVAS_TEST_OPENGL)
    void verify_rejected_image_update(GLFWwindow* window)
    {
        struct Host
        {
            GLFWwindow* window;
            bool reject_update = false;
        } host{window};
        gcanvas::opengl::CreateInfo info{};
        int width = 0;
        int height = 0;
        glfwGetFramebufferSize(window, &width, &height);
        info.metrics.width = width;
        info.metrics.height = height;
        info.presentation = gcanvas::opengl::PresentationMode::External;
        info.host.user_data = &host;
        info.host.get_proc_address = [](void*, const char* name) {
            return glfwGetProcAddress(name);
        };
        info.host.framebuffer_size = [](void* user_data, int* width, int* height) {
            glfwGetFramebufferSize(static_cast<Host*>(user_data)->window, width, height);
        };
        struct RejectedUpdate {};
        info.host.make_current = [](void* user_data) {
            auto& host = *static_cast<Host*>(user_data);
            if (host.reject_update)
            {
                host.reject_update = false;
                throw RejectedUpdate{};
            }
            glfwMakeContextCurrent(host.window);
        };

        auto canvas = gcanvas::opengl::create_context(info);
        const std::vector<std::uint8_t> red{255, 0, 0, 255};
        const std::vector<std::uint8_t> green{0, 255, 0, 255};
        auto& image = canvas->create_image(1, 1, 4, red.data(), red.size());
        const auto* original_pixels = image.pixels().data();
        if (!render_image_and_verify(*canvas, image, width, height, {255, 0, 0, 255}))
            check(false, "%s", (std::string("initial OpenGL image pixels differ")).c_str());

        host.reject_update = true;
        bool rejected = false;
        try
        {
            image.update_data(green.data(), green.size());
        }
        catch (const RejectedUpdate&)
        {
            rejected = true;
        }
        host.reject_update = false;
        if (!rejected || image.pixels() != red || image.pixels().data() != original_pixels)
            check(false, "%s", (std::string("rejected OpenGL upload changed retained CPU pixels")).c_str());
        if (!render_image_and_verify(*canvas, image, width, height, {255, 0, 0, 255}))
            check(false, "%s", (std::string("rejected OpenGL upload changed the texture")).c_str());

        bool invalid_span = false;
        try
        {
            image.update_data(green.data(), green.size() - 1);
        }
        catch (const std::invalid_argument&)
        {
            invalid_span = true;
        }
        if (!invalid_span || image.pixels() != red || image.pixels().data() != original_pixels)
            check(false, "%s", (std::string("invalid update span changed retained CPU pixels")).c_str());
        image.update_data(image.pixels().data(), image.pixels().size());
        if (image.pixels() != red)
            check(false, "%s", (std::string("aliased OpenGL update changed its source pixels")).c_str());

        image.update_data(green.data(), green.size());
        if (image.pixels() != green ||
            !render_image_and_verify(*canvas, image, width, height, {0, 255, 0, 255}))
            check(false, "%s", (std::string("OpenGL image retry failed to commit both copies")).c_str());

        // A failed make_current during teardown must abandon both the queued
        // texture version and its replacement without terminating the process.
        canvas->draw_image(0, 0, 1, 1, image);
        image.update_data(red.data(), red.size());
        host.reject_update = true;
        canvas.reset();
        check(!host.reject_update);
    }
#endif

    std::array<std::uint8_t, 4> sample_pixel(const std::vector<std::uint8_t>& pixels,
                                             const std::string& backend, int width, int height,
                                             int x, int y)
    {
        const int storage_y = backend == "opengl" ? height - 1 - y : y;
        const std::size_t offset = (static_cast<std::size_t>(storage_y) * width + x) * 4U;
        return {pixels[offset], pixels[offset + 1U], pixels[offset + 2U], pixels[offset + 3U]};
    }

    std::array<std::uint8_t, 4> sample_logical_pixel(const gcanvas::Context& canvas,
                                                     const std::vector<std::uint8_t>& pixels,
                                                     const std::string& backend, int width,
                                                     int height, float x, float y)
    {
        const gcanvas::CanvasMetrics& metrics = canvas.metrics();
        const int physical_x = static_cast<int>(
            std::lround((x + metrics.offset_x) * metrics.scale_x * metrics.dpi_scale));
        const int physical_y = static_cast<int>(
            std::lround((y + metrics.offset_y) * metrics.scale_y * metrics.dpi_scale));
        return sample_pixel(pixels, backend, width, height, physical_x, physical_y);
    }

    void verify_rounded_fill_antialiasing(gcanvas::Context& canvas, const std::string& backend,
                                         int width, int height)
    {
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.set_fill_color(gcanvas::color(255, 255, 255, 255));
        canvas.fill_rounded_rect(9.25f, 11.25f, 38.0f, 32.0f, 12.0f);
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        canvas.present_frame();
        if (pixels.size() != static_cast<std::size_t>(width) * height * 4U)
            check(false, "%s", (std::string("rounded fill readback extent mismatch")).c_str());

        const auto sample = [&](int x, int y) {
            return sample_pixel(pixels, backend, width, height, x, y)[0];
        };
        int partial_corner_pixels = 0;
        for (int y = 12; y < 23; ++y)
            for (int x = 10; x < 21; ++x)
                if (const auto red = sample(x, y); red > 8 && red < 247)
                    ++partial_corner_pixels;
        if (sample(10, 12) > 8 || sample(28, 27) < 247 || partial_corner_pixels < 3)
            check(false, "%s", (std::string("rounded fill lacks antialiased corner coverage")).c_str());
        std::cout << backend << " rounded fill corner antialiasing PASS\n";
    }

    void verify_gl_sampler_lifetime(gcanvas::Context& canvas)
    {
        std::array<gcanvas::Image*, 12> images{};
        std::array<std::array<std::uint8_t, 4>, 12> colors{};
        for (std::size_t i = 0; i < images.size(); ++i)
        {
            colors[i] = {static_cast<std::uint8_t>(20 + 16 * i), 80, 200, 255};
            images[i] = &canvas.create_image(1, 1, 4, colors[i].data(), colors[i].size());
        }

        for (int frame = 0; frame < 2; ++frame)
        {
            const auto index = [&](int slot) { return frame == 0 ? slot : 11 - slot; };
            for (int slot = 0; slot < 10; ++slot)
            {
                canvas.draw_rounded_image(2.0f + 12.0f * (slot % 5), 2.0f + 12.0f * (slot / 5),
                                          10.0f, 10.0f, *images[index(slot)], 1.0f);
            }
            canvas.draw_frame();
            const auto pixels = canvas.read_pixels();
            const int extent = static_cast<int>(std::lround(std::sqrt(pixels.size() / 4U)));
            for (int slot = 0; slot < 10; ++slot)
            {
                const auto pixel = sample_logical_pixel(
                    canvas, pixels, "opengl", extent, extent, 7.0f + 12.0f * (slot % 5),
                    7.0f + 12.0f * (slot / 5));
                if (pixel != colors[index(slot)])
                    check(false, "%s", (std::string("OpenGL sampled the wrong image after reusing slots")).c_str());
            }
            canvas.present_frame();
        }
    }

    bool verify_zero_framebuffer_discards_commands(gcanvas::Window& window,
                                                   gcanvas::Context& canvas,
                                                   const std::string& backend, int width,
                                                   int height)
    {
        canvas.resize_context(0, 0);
        canvas.set_fill_color(gcanvas::color(231, 76, 60, 255));
        canvas.fill_rect(4.0f, 4.0f, 12.0f, 12.0f);
        canvas.draw_frame();
        canvas.present_frame();

        window.set_size(width + 1, height + 1);
        window.poll_events();
        window.set_size(width, height);
        window.poll_events();
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.set_fill_color(gcanvas::color(46, 204, 113, 255));
        canvas.fill_rect(40.0f, 20.0f, 12.0f, 12.0f);
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        const std::size_t pixel_count = pixels.size() / 4U;
        const int framebuffer_width = static_cast<int>(std::lround(std::sqrt(
            static_cast<double>(pixel_count) * static_cast<double>(width) /
            static_cast<double>(height))));
        const int framebuffer_height = static_cast<int>(
            pixel_count / static_cast<std::size_t>(framebuffer_width));
        const auto discarded = sample_logical_pixel(
            canvas, pixels, backend, framebuffer_width, framebuffer_height, 8.0f, 8.0f);
        const auto current = sample_logical_pixel(
            canvas, pixels, backend, framebuffer_width, framebuffer_height, 44.0f, 24.0f);
        canvas.present_frame();

        return discarded[0] < 20 && discarded[1] < 20 && discarded[2] < 20 &&
               current[0] < 70 && current[1] > 180 && current[2] < 130;
    }

    bool render_affine_image_and_verify(gcanvas::Context& canvas, gcanvas::Image& image,
                                        const std::string& backend, int width, int height)
    {
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        const gcanvas::Transform transform =
            gcanvas::Transform::translation(50.0f, 10.0f) *
            gcanvas::Transform::rotation(3.14159265358979323846f * 0.5f);
        canvas.draw_image(0.0f, 0.0f, 20.0f, 8.0f, image, transform);
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        const auto inside =
            sample_logical_pixel(canvas, pixels, backend, width, height, 46.0f, 20.0f);
        const auto outside =
            sample_logical_pixel(canvas, pixels, backend, width, height, 20.0f, 20.0f);
        canvas.present_frame();
        const bool verified = inside[0] >= 40 && inside[0] <= 70 && inside[1] > 130 &&
                              inside[2] > 200 && outside[0] < 20 && outside[1] < 20 &&
                              outside[2] < 20;
        if (!verified)
        {
            std::cerr << backend << " affine image samples: inside=(" << static_cast<int>(inside[0])
                      << ',' << static_cast<int>(inside[1]) << ',' << static_cast<int>(inside[2])
                      << ',' << static_cast<int>(inside[3]) << ") outside=("
                      << static_cast<int>(outside[0]) << ',' << static_cast<int>(outside[1]) << ','
                      << static_cast<int>(outside[2]) << ',' << static_cast<int>(outside[3])
                      << ")\n";
        }
        return verified;
    }

    std::size_t count_bright_pixels(const gcanvas::Context& canvas,
                                    const std::vector<std::uint8_t>& pixels,
                                    const std::string& backend, int width, int height,
                                    int minimum_x, int minimum_y, int maximum_x, int maximum_y)
    {
        std::size_t count = 0;
        for (int y = minimum_y; y < maximum_y; ++y)
        {
            for (int x = minimum_x; x < maximum_x; ++x)
            {
                const auto pixel =
                    sample_logical_pixel(canvas, pixels, backend, width, height,
                                         static_cast<float>(x), static_cast<float>(y));
                if (pixel[0] > 180 && pixel[1] > 180 && pixel[2] > 180)
                    ++count;
            }
        }
        return count;
    }

    bool render_affine_text_and_verify(gcanvas::Context& canvas, const std::string& backend,
                                       int width, int height)
    {
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.set_fill_color(gcanvas::color(255, 255, 255, 255));
        canvas.set_font_size(24);
        const gcanvas::Transform transform =
            gcanvas::Transform::translation(75.0f, 5.0f) *
            gcanvas::Transform::rotation(3.14159265358979323846f * 0.5f);
        canvas.use_default_font();
        const auto& font = canvas.get_default_font();
        const auto advance = canvas.measure_text("HI");
        const auto covered = canvas.text_quad_bounds("HI", font, 24, 0.0f, 0.0f, transform);
        const auto smaller = canvas.text_quad_bounds("HI", font, 12, 0.0f, 0.0f, transform);
        if (covered.empty() || smaller.empty() || canvas.measure_text("HI") != advance ||
            !canvas.text_quad_bounds("", font, 24, 0.0f, 0.0f, transform).empty())
        {
            std::cerr << backend << " glyph bounds query changed text state or failed\n";
            return false;
        }
        canvas.draw_text(0.0f, 0.0f, "HI", transform);
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        const std::size_t rotated =
            count_bright_pixels(canvas, pixels, backend, width, height, 48, 6, 73, 30);
        const std::size_t untransformed =
            count_bright_pixels(canvas, pixels, backend, width, height, 80, 6, 95, 32);
        canvas.present_frame();
        const auto proves_coverage = [&](const std::vector<std::uint8_t>& frame,
                                         gcanvas::LayerPixelRect bounds) {
            if (frame.size() != static_cast<std::size_t>(width) * height * 4U)
                return false;
            bool visible = false;
            for (int y = 0; y < height; ++y)
            {
                for (int x = 0; x < width; ++x)
                {
                    const auto pixel = sample_pixel(frame, backend, width, height, x, y);
                    if (!(pixel[0] || pixel[1] || pixel[2]))
                        continue;
                    visible = true;
                    if (x < bounds.x0 || x >= bounds.x1 || y < bounds.y0 || y >= bounds.y1)
                        return false;
                }
            }
            return visible;
        };
        if (!proves_coverage(pixels, covered))
        {
            std::cerr << backend << " affine glyph bounds do not contain rendered pixels\n";
            return false;
        }
        std::cout << backend << " affine glyph bounds contain all rendered pixels\n";

        const auto offscreen = gcanvas::Transform::translation(-64.0f, 0.0f);
        const gcanvas::Context::SampledQuadShadow shadow{82.0f, 0.0f, 2.0f, 0.0f, 1.0f, false};
        const auto bounds_at = [&](const gcanvas::Transform& at) {
            return canvas.text_quad_bounds("HI", font, 24, 0.0f, 4.0f, at);
        };
        const auto sampled = canvas.sampled_quad_bounds(offscreen, 0.0f, 1.0f, shadow, bounds_at);
        if (!bounds_at(offscreen).empty() || sampled.empty())
            check(false, "%s", (std::string("Offscreen glyphs did not report their visible shadow")).c_str());
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.draw_text_shadow(0.0f, 4.0f, "HI", shadow.blur_radius, shadow.spread_radius,
                                gcanvas::Transform::translation(shadow.offset_x, shadow.offset_y) *
                                    offscreen);
        canvas.draw_frame();
        const auto shadow_pixels = canvas.read_pixels();
        canvas.present_frame();
        if (!proves_coverage(shadow_pixels, sampled))
            check(false, "%s", (std::string("Sampled glyph bounds do not contain rendered shadow pixels")).c_str());
        std::cout << backend << " offscreen glyph shadow bounds PASS\n";
        if (rotated < 8U || untransformed != 0U)
        {
            std::cerr << backend << " affine text coverage mismatch: rotated=" << rotated
                      << " untransformed=" << untransformed << '\n';
            return false;
        }
        return true;
    }

    void verify_physical_rect_clip(gcanvas::Context& canvas, const std::string& backend,
                                   int width, int height)
    {
        using namespace gcanvas;
        const auto saved = canvas.metrics();
        for (const float dpi : {1.0f, 1.25f, 2.0f})
        {
            canvas.set_metrics({static_cast<int>(width / dpi), static_cast<int>(height / dpi),
                                1.0f, 1.0f, 2.0f, 3.0f, dpi});
            canvas.set_clear_color(color(0, 0, 0, 255));
            canvas.set_rect_mask(6.0f, 5.0f, 16.0f, 12.0f);
            canvas.set_fill_color(color(255, 0, 0, 255));
            canvas.fill_rect(0, 0, 60, 50);
            canvas.remove_rect_mask();

            canvas.set_rect_mask(31.5f, 8.5f, 0.0f, 10.0f);
            canvas.set_fill_color(color(0, 255, 0, 255));
            canvas.fill_rect(25, 0, 30, 30);
            canvas.remove_rect_mask();
            canvas.draw_frame();
            const auto pixels = canvas.read_pixels();
            canvas.present_frame();
            if (pixels.size() != static_cast<std::size_t>(width) * height * 4U)
                check(false, "%s", (std::string("Physical clip readback extent changed")).c_str());

            const int x0 = static_cast<int>(std::floor(8 * dpi));
            const int y0 = static_cast<int>(std::floor(8 * dpi));
            const int x1 = static_cast<int>(std::ceil(24 * dpi));
            const int y1 = static_cast<int>(std::ceil(20 * dpi));
            for (int y = 0; y < height; ++y)
            {
                for (int x = 0; x < width; ++x)
                {
                    const auto pixel = sample_pixel(pixels, backend, width, height, x, y);
                    const bool inside = x >= x0 && x < x1 && y >= y0 && y < y1;
                    if ((inside ? pixel[0] < 250 : pixel[0] > 2) ||
                        pixel[1] > 2 || pixel[2] > 2 || pixel[3] < 250)
                        check(false,
                              "Physical clip pixel mismatch dpi=%.2f at (%d,%d) inside=%d rgba=(%u,%u,%u,%u)",
                              static_cast<double>(dpi), x, y, inside ? 1 : 0,
                              pixel[0], pixel[1], pixel[2], pixel[3]);
                }
            }
        }
        canvas.set_metrics(saved);
        std::cout << backend << " physical clip offsets, fractional DPI, and empty mask PASS\n";
    }

    bool verify_alpha_features(gcanvas::Context& canvas, gcanvas::Image& image,
                               const std::string& backend, int width, int height)
    {
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.set_fill_color(gcanvas::color(255, 255, 255, 128));
        canvas.draw_image(4.0f, 4.0f, 24.0f, 16.0f, image, true);
        canvas.draw_frame();
        auto pixels = canvas.read_pixels();
        const auto tinted_image =
            sample_logical_pixel(canvas, pixels, backend, width, height, 12.0f, 12.0f);
        canvas.present_frame();
        const bool image_ok = tinted_image[0] >= 20 && tinted_image[0] <= 34 &&
                              tinted_image[1] >= 68 && tinted_image[1] <= 86 &&
                              tinted_image[2] >= 100 && tinted_image[2] <= 120;
        if (!image_ok)
        {
            std::cerr << backend << " tinted image alpha mismatch\n";
            return false;
        }

        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.set_stroke_color(gcanvas::color(255, 0, 0, 128));
        canvas.set_line_width(4.0f);
        canvas.stroke_rect(36.0f, 4.0f, 24.0f, 16.0f);
        canvas.draw_frame();
        pixels = canvas.read_pixels();
        const auto stroke =
            sample_logical_pixel(canvas, pixels, backend, width, height, 38.0f, 12.0f);
        canvas.present_frame();
        const bool stroke_ok =
            stroke[0] >= 110 && stroke[0] <= 145 && stroke[1] < 16 && stroke[2] < 16;
        if (!stroke_ok)
        {
            std::cerr << backend << " stroke alpha mismatch: sample=("
                      << static_cast<int>(stroke[0]) << ',' << static_cast<int>(stroke[1]) << ','
                      << static_cast<int>(stroke[2]) << ',' << static_cast<int>(stroke[3]) << ")\n";
            return false;
        }

        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.set_fill_color(gcanvas::color(255, 255, 255, 128));
        canvas.use_default_font();
        canvas.set_font_size(24);
        canvas.draw_text(64.0f, 0.0f, "A");
        canvas.draw_frame();
        pixels = canvas.read_pixels();
        std::uint8_t brightest_text = 0;
        for (int y = 0; y < 32; ++y)
        {
            for (int x = 62; x < width; ++x)
            {
                const auto pixel = sample_pixel(pixels, backend, width, height, x, y);
                brightest_text = (std::max)(brightest_text, pixel[0]);
            }
        }
        canvas.present_frame();
        const bool text_ok = brightest_text >= 110 && brightest_text <= 145;
        if (!text_ok)
        {
            std::cerr << backend
                      << " text alpha mismatch: brightest=" << static_cast<int>(brightest_text)
                      << '\n';
        }
        return text_ok;
    }

    bool verify_shadow_features(gcanvas::Context& canvas, const std::string& backend, int width,
                                int height)
    {
        bool rejected_negative_blur = false;
        try
        {
            canvas.draw_rect_shadow(24.0f, 14.0f, 24.0f, 16.0f, -1.0f);
        }
        catch (const std::invalid_argument&)
        {
            rejected_negative_blur = true;
        }
        if (!rejected_negative_blur)
        {
            std::cerr << backend << " accepted a negative shadow blur radius\n";
            return false;
        }

        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.set_fill_color(gcanvas::color(255, 255, 255, 255));
        canvas.draw_rect_shadow(24.0f, 14.0f, 24.0f, 16.0f, 6.0f);
        canvas.draw_frame();
        auto pixels = canvas.read_pixels();
        const auto interior =
            sample_logical_pixel(canvas, pixels, backend, width, height, 30.0f, 22.0f);
        const auto falloff =
            sample_logical_pixel(canvas, pixels, backend, width, height, 21.0f, 22.0f);
        const auto exterior =
            sample_logical_pixel(canvas, pixels, backend, width, height, 16.0f, 22.0f);
        canvas.present_frame();
        const bool rect_ok =
            interior[0] > 240 && falloff[0] > 45 && falloff[0] < 210 && exterior[0] < 16;
        if (!rect_ok)
        {
            std::cerr << backend
                      << " rect shadow samples: interior=" << static_cast<int>(interior[0])
                      << " falloff=" << static_cast<int>(falloff[0])
                      << " exterior=" << static_cast<int>(exterior[0]) << '\n';
            return false;
        }

        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        canvas.draw_rounded_rect_shadow(58.0f, 12.0f, 20.0f, 20.0f, 6.0f, 4.0f);
        canvas.draw_circle_shadow(40.0f, 24.0f, 7.0f, 4.0f);
        canvas.draw_frame();
        pixels = canvas.read_pixels();
        const auto rounded_center =
            sample_logical_pixel(canvas, pixels, backend, width, height, 68.0f, 22.0f);
        const auto circle_center =
            sample_logical_pixel(canvas, pixels, backend, width, height, 40.0f, 24.0f);
        const auto circle_falloff =
            sample_logical_pixel(canvas, pixels, backend, width, height, 49.0f, 24.0f);
        canvas.present_frame();
        const bool primitive_ok = rounded_center[0] > 240 && circle_center[0] > 240 &&
                                  circle_falloff[0] > 20 && circle_falloff[0] < 235;
        if (!primitive_ok)
        {
            std::cerr << backend << " rounded/circle shadow coverage mismatch\n";
        }
        return primitive_ok;
    }

    void verify_prepared_paths(gcanvas::Context& canvas, const std::string& backend,
                               int width, int height)
    {
        using namespace gcanvas;
        Path path;
        path.move_to(0, 7).cubic_to(2, -3, 18, -3, 20, 7).line_to(13, 15).close();
        const auto gradient = Paint::linear_gradient(0, 0, 20, 0,
            {{0.0f, color(255, 0, 0, 255)}, {1.0f, color(0, 0, 255, 255)}});
        const auto stroke = Paint::solid(color(0, 255, 0, 255));
        const auto transform = Transform::translation(12, 7) * Transform::rotation(0.2f);
        constexpr float line_width = 3.0f;
        const auto original_budget = canvas.prepared_path_quad_budget();
        auto remaining = original_budget;
        const auto fill = canvas.prepare_path(path, gradient, 0.0f, transform, remaining);
        const auto after_fill = remaining;
        const auto edge = canvas.prepare_path(path, stroke, line_width, transform, remaining);
        if (fill.bounds().empty() || edge.bounds().empty() ||
            !(remaining < after_fill && after_fill < original_budget))
            check(false, "%s", (std::string("Prepared path bounds or accumulated mesh charge is missing")).c_str());

        std::size_t exhausted = 1;
        bool refused = false;
        try { (void)canvas.prepare_path(path, gradient, 0.0f, transform, exhausted); }
        catch (const std::length_error&) { refused = true; }
        if (!refused || exhausted != 1)
            check(false, "%s", (std::string("Prepared path did not preserve an exhausted budget")).c_str());

        const auto metrics = canvas.metrics();
        auto shifted = metrics;
        shifted.offset_x += 1.0f;
        canvas.set_metrics(shifted);
        bool stale = false;
        try { canvas.submit_prepared_path(fill); }
        catch (const std::logic_error&) { stale = true; }
        canvas.set_metrics(metrics);
        if (!stale)
            check(false, "%s", (std::string("Prepared geometry accepted a changed projection")).c_str());

        const auto read_frame = [&] {
            canvas.draw_frame();
            auto pixels = canvas.read_pixels();
            canvas.present_frame();
            return pixels;
        };
        canvas.set_clear_color(color(0, 0, 0, 255));
        canvas.fill_path(path, gradient, transform);
        canvas.stroke_path(path, stroke, line_width, transform);
        const auto direct = read_frame();

        path.clear();
        canvas.set_clear_color(color(0, 0, 0, 255));
        canvas.submit_prepared_path(fill);
        canvas.submit_prepared_path(edge);
        const auto replay = read_frame();
        if (replay != direct || replay.size() != static_cast<std::size_t>(width) * height * 4U)
            check(false, "%s", (std::string("Prepared path pixels differ from direct fill and stroke")).c_str());

        const auto bounds = edge.bounds();
        bool visible = false;
        for (int y = 0; y < height; ++y)
        {
            for (int x = 0; x < width; ++x)
            {
                const auto pixel = sample_pixel(replay, backend, width, height, x, y);
                if (!pixel[0] && !pixel[1] && !pixel[2])
                    continue;
                visible = true;
                if (x < bounds.x0 || x >= bounds.x1 || y < bounds.y0 || y >= bounds.y1)
                    check(false, "%s", (std::string("Prepared path pixels escaped their physical bounds")).c_str());
            }
        }
        if (!visible)
            check(false, "%s", (std::string("Prepared path did not render visible pixels")).c_str());
        std::cout << backend << " prepared path replay and physical bounds PASS\n";
    }

    bool verify_path_features(gcanvas::Context& canvas, const std::string& backend, int width,
                              int height)
    {
        const auto sample_logical = [&](const std::vector<std::uint8_t>& pixels, float x, float y) {
            return sample_logical_pixel(canvas, pixels, backend, width, height, x, y);
        };
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        gcanvas::Path gradient_rect;
        gradient_rect.rect(8.0f, 8.0f, 80.0f, 24.0f);
        const gcanvas::Paint gradient =
            gcanvas::Paint::linear_gradient(8.0f, 8.0f, 88.0f, 8.0f,
                                            {{0.0f, gcanvas::color(255, 0, 0, 255)},
                                             {0.5f, gcanvas::color(0, 255, 0, 255)},
                                             {1.0f, gcanvas::color(0, 0, 255, 255)}});
        canvas.fill_path(gradient_rect, gradient);
        canvas.draw_frame();
        auto pixels = canvas.read_pixels();
        const auto left = sample_logical(pixels, 16.0f, 20.0f);
        const auto right = sample_logical(pixels, 80.0f, 20.0f);
        const bool gradient_ok =
            left[0] > left[2] && right[2] > right[0] && left[3] > 240 && right[3] > 240;
        canvas.present_frame();
        if (!gradient_ok)
        {
            int min_x = width;
            int min_y = height;
            int max_x = -1;
            int max_y = -1;
            for (int y = 0; y < height; ++y)
            {
                for (int x = 0; x < width; ++x)
                {
                    const auto pixel = sample_pixel(pixels, backend, width, height, x, y);
                    if (pixel[0] != 0 || pixel[1] != 0 || pixel[2] != 0)
                    {
                        min_x = std::min(min_x, x);
                        min_y = std::min(min_y, y);
                        max_x = std::max(max_x, x);
                        max_y = std::max(max_y, y);
                    }
                }
            }
            std::cerr << backend << " gradient samples: left=(" << static_cast<int>(left[0]) << ','
                      << static_cast<int>(left[1]) << ',' << static_cast<int>(left[2]) << ','
                      << static_cast<int>(left[3]) << ") right=(" << static_cast<int>(right[0])
                      << ',' << static_cast<int>(right[1]) << ',' << static_cast<int>(right[2])
                      << ',' << static_cast<int>(right[3]) << ") bounds=(" << min_x << ',' << min_y
                      << ")-(" << max_x << ',' << max_y << ") logical=(" << width << ','
                      << height << ") dpi=" << canvas.metrics().dpi_scale
                      << " pixel_bytes=" << pixels.size() << '\n';
            return false;
        }

        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        gcanvas::Path rotated_rect;
        rotated_rect.rect(0.0f, 0.0f, 20.0f, 8.0f);
        const gcanvas::Transform transform =
            gcanvas::Transform::translation(50.0f, 10.0f) *
            gcanvas::Transform::rotation(3.14159265358979323846f * 0.5f);
        canvas.fill_path(rotated_rect, gcanvas::Paint::solid(gcanvas::color(0, 255, 0, 255)),
                         transform);
        canvas.draw_frame();
        pixels = canvas.read_pixels();
        const auto inside = sample_logical(pixels, 46.0f, 20.0f);
        const auto outside = sample_logical(pixels, 20.0f, 20.0f);
        const bool transform_ok = inside[1] > 220 && inside[0] < 20 && outside[0] < 20 &&
                                  outside[1] < 20 && outside[2] < 20;
        canvas.present_frame();
        if (!transform_ok)
        {
            int min_x = width;
            int min_y = height;
            int max_x = -1;
            int max_y = -1;
            for (int y = 0; y < height; ++y)
            {
                for (int x = 0; x < width; ++x)
                {
                    const auto pixel = sample_pixel(pixels, backend, width, height, x, y);
                    if (pixel[1] > 32)
                    {
                        min_x = std::min(min_x, x);
                        min_y = std::min(min_y, y);
                        max_x = std::max(max_x, x);
                        max_y = std::max(max_y, y);
                    }
                }
            }
            std::cerr << backend << " transform samples: inside=(" << static_cast<int>(inside[0])
                      << ',' << static_cast<int>(inside[1]) << ',' << static_cast<int>(inside[2])
                      << ',' << static_cast<int>(inside[3]) << ") outside=("
                      << static_cast<int>(outside[0]) << ',' << static_cast<int>(outside[1]) << ','
                      << static_cast<int>(outside[2]) << ',' << static_cast<int>(outside[3])
                      << ") bounds=(" << min_x << ',' << min_y << ")-(" << max_x << ',' << max_y
                      << ")\n";
        }
        if (!transform_ok)
            return false;

        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        gcanvas::Path even_odd;
        even_odd.rect(4.0f, 4.0f, 28.0f, 28.0f);
        even_odd.rect(11.0f, 11.0f, 14.0f, 14.0f);
        canvas.fill_path(even_odd, gcanvas::Paint::solid(gcanvas::color(255, 0, 255, 255)));
        canvas.draw_frame();
        pixels = canvas.read_pixels();
        const auto ring = sample_logical(pixels, 7.0f, 18.0f);
        const auto hole = sample_logical(pixels, 18.0f, 18.0f);
        const bool even_odd_ok =
            ring[0] > 220 && ring[2] > 220 && hole[0] < 20 && hole[1] < 20 && hole[2] < 20;
        canvas.present_frame();
        if (!even_odd_ok)
        {
            std::cerr << backend << " even-odd path pixel mismatch\n";
            return false;
        }

        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        gcanvas::Path ellipse;
        ellipse.ellipse(20.0f, 18.0f, 8.0f, 5.0f);
        canvas.fill_path(ellipse,
                         gcanvas::Paint::radial_gradient(20.0f, 18.0f, 0.0f, 8.0f,
                                                         {{0.0f, gcanvas::color(255, 0, 0, 255)},
                                                          {1.0f, gcanvas::color(0, 0, 255, 255)}}));
        gcanvas::Path line;
        line.move_to(35.0f, 10.0f).line_to(55.0f, 30.0f);
        canvas.stroke_path(line, gcanvas::Paint::solid(gcanvas::color(255, 255, 255, 255)), 3.0f);
        gcanvas::Path cubic;
        cubic.move_to(60.0f, 30.0f).cubic_to(65.0f, 5.0f, 80.0f, 5.0f, 85.0f, 30.0f);
        canvas.stroke_path(cubic, gcanvas::Paint::solid(gcanvas::color(255, 255, 0, 255)), 2.0f);
        canvas.draw_frame();
        pixels = canvas.read_pixels();
        const auto ellipse_center = sample_logical(pixels, 20.0f, 18.0f);
        const auto ellipse_edge = sample_logical(pixels, 26.0f, 18.0f);
        const auto line_center = sample_logical(pixels, 45.0f, 20.0f);
        const auto cubic_center = sample_logical(pixels, 72.5f, 11.25f);
        const bool shapes_ok =
            ellipse_center[0] > ellipse_center[2] && ellipse_edge[2] > ellipse_edge[0] &&
            line_center[0] > 220 && line_center[1] > 220 && line_center[2] > 220 &&
            cubic_center[0] > 220 && cubic_center[1] > 220 && cubic_center[2] < 32;
        canvas.present_frame();
        if (!shapes_ok)
        {
            std::cerr << backend << " ellipse/line/cubic pixel mismatch\n";
        }
        return shapes_ok;
    }
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
    void verify_managed_vulkan_layers(gcanvas::Context& canvas, bool queued)
    {
        using namespace gcanvas;
        const unsigned char blue[] = {0, 0, 255, 255};
        auto& image = canvas.create_image(1, 1, 4, blue, sizeof(blue));
        // Multiple submissions without readback exercise the real managed
        // frame ring before verifying a fresh, differently colored frame.
        if (queued)
        {
            for (int i = 0; i < 5; ++i)
            {
                canvas.set_clear_color(color(0, 0, 0, 0));
                canvas.begin_layer(0.5f);
                canvas.begin_layer(0.5f);
                canvas.set_fill_color(color(255, i * 30, 255, 255));
                canvas.fill_rect(0, 0, 32, 32);
                canvas.end_layer();
                canvas.end_layer();
                canvas.draw_frame();
                canvas.present_frame();
            }
        }
        canvas.set_clear_color(color(0, 0, 0, 0));
        canvas.set_fill_color(color(0, 255, 0, 128));
        canvas.fill_rect(0, 0, 8, 20);
        canvas.set_rect_mask(0, 0, 28, 28);
        canvas.begin_layer(0.5f);
        Path red;
        red.rect(2, 2, 18, 18);
        canvas.fill_path(red, Paint::solid(color(255, 0, 0, 128)));
        canvas.set_convex_mask({vec2(0,0), vec2(24,0), vec2(24,20), vec2(0,20)});
        canvas.begin_layer(0.5f);
        canvas.set_rect_mask(0, 0, 30, 14);
        canvas.draw_image(12, 2, 18, 18, image);
        canvas.end_layer();
        canvas.set_fill_color(color(0, 255, 0, 255));
        canvas.fill_rect(22, 15, 6, 4);
        canvas.remove_rect_mask();
        canvas.end_layer();
        canvas.remove_rect_mask();
        canvas.begin_layer(0.25f);
        canvas.set_fill_color(color(255, 255, 255, 255));
        canvas.fill_rect(2, 24, 6, 6);
        canvas.end_layer();
        canvas.begin_layer(1.0f);
        canvas.end_layer();
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        canvas.present_frame();

        const auto expect = [&](int x, int y, std::array<int, 4> expected)
        {
            const auto actual = sample_logical_pixel(canvas, pixels, "vulkan",
                canvas.get_width(), canvas.get_height(), static_cast<float>(x), static_cast<float>(y));
            for (std::size_t channel = 0; channel < expected.size(); ++channel)
                if (std::abs(static_cast<int>(actual[channel]) - expected[channel]) > 3)
                    check(false, "%s", (std::string("managed Vulkan layer pixel " +
                        std::to_string(x) + "," + std::to_string(y) + " channel " +
                        std::to_string(channel) + " expected " + std::to_string(expected[channel]) +
                        " actual " + std::to_string(actual[channel]))).c_str());
        };
        // Root alpha deliberately stays additive; inner alpha must be
        // source-over. This differentiates both primitive and material variants.
        expect(5, 8, {64, 96, 0, 192});
        expect(15, 8, {32, 0, 64, 96});
        expect(22, 8, {0, 0, 64, 64});
        expect(25, 8, {0, 0, 0, 0});
        expect(23, 16, {0, 128, 0, 128});
        expect(26, 16, {0, 0, 0, 0});
        expect(5, 26, {64, 64, 64, 64});
    }

    void verify_managed_vulkan_gaussian(gcanvas::Context& canvas)
    {
        using namespace gcanvas;
        // Exercise slot reuse without intermediate readback, then a physical
        // impulse with the independent H/V UNORM8 oracle. Same function runs
        // after actual swapchain resize to prove target/parameter recreation.
        const auto& asset = shader::gaussian5_asset();
        const auto saved = canvas.metrics();
        const int width = canvas.get_width(), height = canvas.get_height();
        canvas.set_metrics(CanvasMetrics{width, height});
        for (int i = 0; i < 5; ++i)
        {
            canvas.set_clear_color(color(0,0,0,0));
            canvas.begin_gaussian_layer(0.5f, asset);
            canvas.set_fill_color(color(255, i * 30, 0, 255));
            canvas.fill_rect(2,2,16,16);
            canvas.end_layer();
            canvas.draw_frame();
            canvas.present_frame();
        }
        canvas.set_clear_color(color(0,0,0,0));
        canvas.begin_gaussian_layer(1.0f, asset);
        canvas.set_fill_color(color(255,255,255,255));
        canvas.fill_rect(8,8,1,1);
        canvas.end_layer();
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        canvas.present_frame();
        std::array<double, 5> kernel{};
        double total = 0;
        for (int k = -2; k <= 2; ++k)
            total += kernel[k + 2] = std::exp(-0.5 * k * k);
        for (auto& w : kernel) w /= total;
        for (int y = 4; y <= 12; ++y)
            for (int x = 4; x <= 12; ++x)
            {
                const auto actual = sample_logical_pixel(canvas, pixels, "vulkan",
                    width, height, static_cast<float>(x), static_cast<float>(y));
                const int dx = x - 8, dy = y - 8;
                const int expected = std::abs(dx) <= 2 && std::abs(dy) <= 2
                    ? static_cast<int>(std::lround(std::lround(255.0 * kernel[dx + 2]) *
                                                   kernel[dy + 2]))
                    : 0;
                for (const auto channel : actual)
                    if (std::abs(static_cast<int>(channel) - expected) > 3)
                        check(false, "%s", (std::string("managed Vulkan Gaussian impulse mismatch at " +
                            std::to_string(x) + "," + std::to_string(y))).c_str());
            }
        canvas.set_metrics(saved);
        std::cout << "Vulkan managed Gaussian impulse / frame-slot pixels PASS\n";
    }

#if defined(GCANVAS_TEST_VULKAN)
    void verify_managed_variable_gaussian(gcanvas::Context& canvas,
                                           const gcanvas::ShaderAsset& asset)
    {
        using namespace gcanvas;
        const auto saved = canvas.metrics();
        const int width = canvas.get_width(), height = canvas.get_height();
        canvas.set_metrics(CanvasMetrics{width, height});
        // Cycle both managed slots with changing weight snapshots, without
        // intermediate readback. Then prove the final two-axis impulse.
        for (int i = 0; i < 5; ++i)
        {
            canvas.set_clear_color(color(0,0,0,0));
            const LayerEffectStage stages[] = {
                {LayerFilterAbi::Gaussian5, &shader::gaussian5_asset()},
                {LayerFilterAbi::Gaussian17, &asset, 4 + i, 1.0 + i * 0.5}};
            canvas.begin_effect_layer(1.0f, stages, 2U);
            canvas.set_fill_color(color(255, i * 30, 0, 255));
            canvas.fill_rect(2,2,16,16);
            canvas.end_layer();
            canvas.draw_frame();
            canvas.present_frame();
        }
        canvas.set_clear_color(color(0,0,0,0));
        const LayerEffectStage stages[] = {
            {LayerFilterAbi::Gaussian17, &asset, 0, 1.0},
            {LayerFilterAbi::Gaussian17, &asset, 4, 2.0}};
        canvas.begin_effect_layer(1.0f, stages, 2U);
        canvas.set_fill_color(color(255,255,255,255));
        canvas.fill_rect(10,10,1,1);
        canvas.end_layer();
        canvas.draw_frame();
        const auto pixels = canvas.read_pixels();
        canvas.present_frame();
        double total = 0.0;
        const auto weight = [](int k) { return std::exp(-0.5 * k * k / 4.0); };
        for (int k = -4; k <= 4; ++k) total += weight(k);
        for (int y = 4; y <= 16; ++y)
            for (int x = 4; x <= 16; ++x)
            {
                const auto actual = sample_logical_pixel(canvas, pixels, "vulkan",
                    width, height, static_cast<float>(x), static_cast<float>(y));
                const int dx = x - 10, dy = y - 10;
                const int expected = std::abs(dx) <= 4 && std::abs(dy) <= 4
                    ? static_cast<int>(std::lround(std::lround(255.0 * weight(dx) / total) *
                                                    weight(dy) / total)) : 0;
                for (const auto channel : actual)
                    if (std::abs(static_cast<int>(channel) - expected) > 3)
                        check(false, "%s", (std::string("managed Vulkan variable Gaussian impulse mismatch")).c_str());
            }
        // The two managed slots currently hold full-target pools. Replace
        // them independently at completion, then alternate translated and
        // resized local tiles without intermediate readback.
        const auto& fixed = shader::gaussian5_asset();
        for (int i = 0; i < 5; ++i)
        {
            const int x = 8+i, y = 9+i;
            const LayerEffectStage chain[] = {
                {LayerFilterAbi::Gaussian5, &fixed},
                {LayerFilterAbi::Gaussian17, &asset, i+2, 1.0+i*.25}};
            canvas.set_clear_color(color(0,0,0,0));
            canvas.begin_local_effect_layer(1.0f, chain, 2U,
                {x,y,x+1,y+1}, {0,0,width,height});
            canvas.set_fill_color(color(255,255,255,255));
            canvas.fill_rect(x,y,1,1);
            canvas.end_layer();
            canvas.draw_frame();
            canvas.present_frame();
        }
        canvas.set_clear_color(color(0,0,0,0));
        canvas.begin_local_effect_layer(1.0f, stages, 2U,
            {10,10,11,11}, {0,0,width,height});
        canvas.set_fill_color(color(255,255,255,255));
        canvas.fill_rect(10,10,1,1);
        canvas.end_layer();
        canvas.draw_frame();
        const auto local = canvas.read_pixels();
        canvas.present_frame();
        if (pixels.size() != local.size())
            check(false, "%s", (std::string("Managed Vulkan local readback extent mismatch")).c_str());
        for (std::size_t i = 0; i < local.size(); ++i)
            if (std::abs(static_cast<int>(local[i])-static_cast<int>(pixels[i])) > 2)
                check(false, "%s", (std::string("Managed Vulkan local/full frame mismatch")).c_str());
        // Previous slot: source (12,13), halo 10, unpadded bounds
        // [2,3,23,24). Current slot: source (10,10), halo 16, bounds
        // [0,0,27,27). Account for actual root-lattice padding after
        // clipping. Both pools retain a layer and a scratch attachment.
        const int first_right = (std::min)(width,23);
        const int first_bottom = (std::min)(height,24);
        const int last_right = (std::min)(width,27);
        const int last_bottom = (std::min)(height,27);
        const auto expected_pool = 2U * (
            static_cast<std::size_t>(first_right-2) *
                static_cast<std::size_t>(first_bottom+(height-first_bottom)%2-2) +
            static_cast<std::size_t>(last_right) *
                static_cast<std::size_t>(last_bottom+(height-last_bottom)%2));
        if (canvas.layer_limits().retained_local_pixels != expected_pool)
            check(false, "%s", (std::string("Managed Vulkan local slot pool extent mismatch")).c_str());
        canvas.set_metrics(saved);
        std::cout << "Vulkan managed Gaussian17 effect-chain / frame-slot pixels PASS\n";
        std::cout << "Vulkan managed local effect / mixed extent frame-slot pixels PASS\n";
    }
#endif
#endif
} // namespace

suite("gcanvas gpu smoke") {
    it("renders through the selected backend") {

    try
    {
        constexpr int initial_width = 64;
        constexpr int initial_height = 64;
        gcanvas::WindowConfig config{"gCanvas GPU test", initial_width, initial_height};
        config.visible = false;
        config.decorated = false;
        config.vsync = false;
        const std::string backend = g_backend;
        if (backend == "opengl")
        {
            config.backend = gcanvas::Backend::OpenGL;
        }
        else if (backend == "vulkan")
        {
            config.backend = gcanvas::Backend::Vulkan;
        }
        else
        {
            std::cerr << "unknown backend: " << backend << '\n';
check(false, "unsatisfied scenario guard");
        }

#if defined(GCANVAS_TEST_VULKAN)
        std::shared_ptr<gcanvas::vulkan::DeviceLease> device;
        if (backend == "vulkan")
        {
            bool rejected = false;
            try
            {
                device = gcanvas::vulkan::retain_device();
            }
            catch (const std::logic_error&)
            {
                rejected = true;
            }
            check(rejected);
        }
#endif
        // Use a separate actual context so the existing resource-limit cases
        // retain their original texture budget.
        {
            auto coverage_window = gcanvas::Window::create(config);
            auto& coverage = coverage_window->create_context();
#if defined(GCANVAS_TEST_VULKAN)
            if (backend == "vulkan")
                device = gcanvas::vulkan::retain_device();
#endif
#ifdef GCANVAS_TEST_OPENGL
            if (backend == "opengl")
                verify_gl_sampler_lifetime(coverage);
#endif
            auto metrics = coverage.metrics();
            metrics.width /= 2;
            metrics.height /= 2;
            metrics.dpi_scale *= 2.0f;
            // Exercise framebuffer-space clipping on every display.
            coverage.set_metrics(metrics);
            gcanvas::test::verify_r8_coverage_pixels(coverage);
        }
        std::cout << backend << " R8 positioned coverage pixels PASS\n";

        auto window = gcanvas::Window::create(config);
        gcanvas::Context& canvas = window->create_context();
#if defined(GCANVAS_TEST_VULKAN)
        // The new context now owns its reference independently of the lease.
        device.reset();
#endif
        if (backend == "vulkan")
        {
            double ms = -1.0;
            check(!canvas.take_gpu_time_ms(ms));
            check(ms == -1.0);
            int samples = 0;
            for (int i = 0; i < 8; ++i)
            {
                canvas.fill_rect(0, 0, 16, 16);
                canvas.draw_frame();
                canvas.present_frame();
                if (canvas.take_gpu_time_ms(ms))
                {
                    ++samples;
                    check(std::isfinite(ms) && ms > 0.0);
                    check(!canvas.take_gpu_time_ms(ms));
                }
            }
            std::cout << "Vulkan asynchronous timestamp samples: " << samples << "/8\n";
        }
        verify_rounded_fill_antialiasing(canvas, backend, canvas.get_width(), canvas.get_height());
        std::optional<gcanvas::resize_event> observed_resize;
        auto resize_subscription = window->subscribe_resize_listener(
            [&](gcanvas::resize_event event) { observed_resize = event; });
        if (window->get_width() != initial_width || window->get_height() != initial_height ||
            canvas.metrics().width != initial_width || canvas.metrics().height != initial_height)
        {
            std::cerr << backend << " initial logical viewport mismatch: window=("
                      << window->get_width() << ',' << window->get_height() << ") canvas=("
                      << canvas.metrics().width << ',' << canvas.metrics().height << ")\n";
check(false, "unsatisfied scenario guard");
        }
#ifdef _WIN32
        // Actual owner-window clipboard, not an application-local mock.
        if (!window->supports_clipboard()) check(false, "%s", (std::string("Win32 clipboard unavailable")).c_str());
        const std::string clipboard_text = "gCanvas \xe4\xb8\xad\xf0\x9f\x98\x80";
        window->write_clipboard_text(clipboard_text, 1024U);
        if (window->read_clipboard_text(1024U) != clipboard_text)
            check(false, "%s", (std::string("native clipboard Unicode round trip failed")).c_str());
        bool bounded = false;
        try { (void)window->read_clipboard_text(1U); }
        catch (const std::length_error&) { bounded = true; }
        if (!bounded) check(false, "%s", (std::string("native clipboard read exceeded bound")).c_str());
        window->write_clipboard_text("", 1024U);
        if (!window->read_clipboard_text(1024U).empty())
            check(false, "%s", (std::string("native clipboard empty read returned stale text")).c_str());
        if (!window->supports_pointer_capture())
        {
            std::cerr << "Win32 window did not report native pointer capture support\n";
check(false, "unsatisfied scenario guard");
        }
        window->set_pointer_capture(true);
        window->set_pointer_capture(true);
        if (!window->has_pointer_capture())
        {
            std::cerr << "Win32 window did not acquire native pointer capture\n";
check(false, "unsatisfied scenario guard");
        }

        bool observed_focus_loss = false;
        bool capture_released_before_focus_listener = false;
        auto focus_subscription = window->subscribe_focus_listener(
            [&](gcanvas::focus_event event) {
                observed_focus_loss = !event.focused;
                capture_released_before_focus_listener = !window->has_pointer_capture();
            });
        auto* window_impl = static_cast<gcanvas::WindowImpl*>(window.get());
        gcanvas::focus_callback(window_impl->_glfw_window, 0);
        if (!observed_focus_loss || !capture_released_before_focus_listener)
        {
            std::cerr << "Win32 focus loss did not release native capture before notification\n";
check(false, "unsatisfied scenario guard");
        }
        if (window->has_pointer_capture())
        {
            std::cerr << "Win32 focus loss retained native pointer capture\n";
check(false, "unsatisfied scenario guard");
        }

        window->set_pointer_capture(false);
        window->set_pointer_capture(false);
        if (window->has_pointer_capture())
        {
            std::cerr << "Win32 window did not release native pointer capture\n";
check(false, "unsatisfied scenario guard");
        }
#else
#ifdef GCANVAS_HAS_X11
        if (glfwGetPlatform() == GLFW_PLATFORM_X11)
            verify_x11_pointer_capture(*window, config);
        else
#endif
        {
        if (window->supports_pointer_capture())
        {
            std::cerr << "unsupported platform reported native pointer capture support\n";
check(false, "unsatisfied scenario guard");
        }
        bool capture_rejected = false;
        try
        {
            window->set_pointer_capture(true);
        }
        catch (const std::logic_error&)
        {
            capture_rejected = true;
        }
        if (!capture_rejected)
        {
            std::cerr << "unsupported platform accepted native pointer capture\n";
check(false, "unsatisfied scenario guard");
        }
        }
#endif
        if (!render_and_verify(canvas, canvas.get_width(), canvas.get_height(),
                               gcanvas::color(231, 76, 60, 255)))
        {
            std::cerr << backend << " initial pixel readback mismatch\n";
check(false, "unsatisfied scenario guard");
        }

        // Exercise the real native cursor provider on the existing Window.
        // A standard cursor must be created on its first use, reused on
        // subsequent calls and never replaced by an implicit default.
        auto& cursor_owner = static_cast<gcanvas::WindowImpl&>(*window);
        window->set_cursor(gcanvas::IBEAM_CURSOR);
        const auto text_cursor = cursor_owner._default_cursors.at(gcanvas::IBEAM_CURSOR);
        if (!text_cursor)
            check(false, "%s", (std::string("first standard cursor creation failed")).c_str());
        window->set_cursor(gcanvas::IBEAM_CURSOR);
        if (cursor_owner._default_cursors.at(gcanvas::IBEAM_CURSOR) != text_cursor ||
            cursor_owner._default_cursors.size() != 1U)
            check(false, "%s", (std::string("standard cursor was recreated")).c_str());

        // The old code always read 16x16 pixels even for smaller images.
        gcanvas::Cursor custom{8, 12, 3, 5, std::vector<std::uint8_t>(8U * 12U * 4U, 255U)};
        window->set_cursor(custom);
        const auto previous = cursor_owner._custom_cursor;
        if (!previous) check(false, "%s", (std::string("custom native cursor creation failed")).c_str());
        custom.pixels.pop_back();
        bool invalid_extent = false;
        try { window->set_cursor(custom); }
        catch (const std::invalid_argument&) { invalid_extent = true; }
        if (!invalid_extent || cursor_owner._custom_cursor != previous)
            check(false, "%s", (std::string("invalid cursor image changed native ownership")).c_str());
        custom.pixels.push_back(255U);
        custom.hot_x = 8;
        bool invalid_hotspot = false;
        try { window->set_cursor(custom); }
        catch (const std::invalid_argument&) { invalid_hotspot = true; }
        if (!invalid_hotspot || cursor_owner._custom_cursor != previous)
            check(false, "%s", (std::string("invalid cursor hotspot changed native ownership")).c_str());
        custom.hot_x = 2;
        window->set_cursor(custom);
        if (!cursor_owner._custom_cursor || cursor_owner._custom_cursor == previous)
            check(false, "%s", (std::string("replacement cursor did not replace its native handle")).c_str());
        window->set_cursor(gcanvas::ARROW_CURSOR);
        if (cursor_owner._custom_cursor || !cursor_owner._default_cursors.at(gcanvas::ARROW_CURSOR) ||
            cursor_owner._default_cursors.at(gcanvas::IBEAM_CURSOR) != text_cursor)
            check(false, "%s", (std::string("standard selection did not retire the custom cursor")).c_str());

#if defined(GCANVAS_TEST_OPENGL) || defined(GCANVAS_HAS_X11)
        // Exercise the production key callback with a real GLFW layout query.
        // A second listener's native query must not invalidate the first event.
        const int scan = glfwGetKeyScancode(GLFW_KEY_A);
        const char* layout_name = glfwGetKeyName(GLFW_KEY_A, scan);
        if (!layout_name) check(false, "%s", (std::string("printable native layout key unavailable")).c_str());
        const std::string expected_name(layout_name);
        std::optional<gcanvas::key_event> received_key;
        int text_events = 0;
        auto query_key = window->subscribe_key_listener([](gcanvas::key_event) {
            (void)glfwGetKeyName(GLFW_KEY_B, glfwGetKeyScancode(GLFW_KEY_B));
        });
        auto observed_key = window->subscribe_key_listener([&](gcanvas::key_event event) {
            received_key = std::move(event);
        });
        auto observed_text = window->subscribe_text_listener([&](gcanvas::text_input_event) {
            ++text_events;
        });
        gcanvas::key_callback(cursor_owner._glfw_window, GLFW_KEY_A, scan, GLFW_PRESS, 0);
        window->poll_events();
        if (!received_key || received_key->key != gcanvas::KEY_A ||
            received_key->scancode != scan || received_key->key_name != expected_name || text_events != 0)
            check(false, "%s", (std::string("native layout key identity or text separation failed")).c_str());
#ifdef GCANVAS_HAS_X11
        if (glfwGetPlatform() == GLFW_PLATFORM_X11)
        {
            // Compare with the real server's configured layout, not a US
            // keyboard table. Check all three phases and ignore current lock/
            // control bits for this Shift-only identity.
            Display* display = glfwGetX11Display();
            XkbStateRec state{};
            if (XkbGetState(display, XkbUseCoreKbd, &state) != Success)
                check(false, "%s", (std::string("native XKB state unavailable")).c_str());
            unsigned int remaining = 0;
            KeySym sym = NoSymbol;
            if (!XkbLookupKeySym(display, static_cast<::KeyCode>(scan),
                                 XkbBuildCoreState(ShiftMask, state.group),
                                 &remaining, &sym))
                check(false, "%s", (std::string("native XKB printable key unavailable")).c_str());
            char expected_shifted[8]{};
            if (xkb_keysym_to_utf8(static_cast<xkb_keysym_t>(sym),
                                   expected_shifted, sizeof(expected_shifted)) <= 1)
                check(false, "%s", (std::string("native XKB shifted name unavailable")).c_str());

            if (received_key->shifted_key_name != expected_shifted)
                check(false, "%s", (std::string("XKB shifted press identity mismatch")).c_str());
            for (const int phase : {GLFW_REPEAT, GLFW_RELEASE})
            {
                gcanvas::key_callback(cursor_owner._glfw_window, GLFW_KEY_A, scan, phase,
                                      GLFW_MOD_CONTROL | GLFW_MOD_CAPS_LOCK);
                window->poll_events();
                if (!received_key || received_key->shifted_key_name != expected_shifted ||
                    received_key->action != static_cast<gcanvas::input_action>(phase))
                    check(false, "%s", (std::string("XKB shifted repeat/release identity mismatch")).c_str());
            }
            const int function_scan = glfwGetKeyScancode(GLFW_KEY_F1);
            gcanvas::key_callback(cursor_owner._glfw_window, GLFW_KEY_F1, function_scan, GLFW_PRESS, 0);
            window->poll_events();
            if (!received_key || received_key->key != gcanvas::KEY_F1 ||
                !received_key->shifted_key_name.empty() || text_events != 0)
                check(false, "%s", (std::string("XKB nonprintable key or text separation mismatch")).c_str());
            XkbStateRec after{};
            if (XkbGetState(display, XkbUseCoreKbd, &after) != Success ||
                after.group != state.group || after.mods != state.mods ||
                after.locked_mods != state.locked_mods)
                check(false, "%s", (std::string("XKB identity query modified native keyboard state")).c_str());
        }
#endif
        query_key.reset();
        observed_key.reset();
        observed_text.reset();
#endif

        // Frame submission is a single-use protocol. Repeated presentation and an empty frame
        // must remain no-ops instead of reusing an acquired image or consumed semaphore.
        canvas.present_frame();
        canvas.draw_frame();
        canvas.present_frame();
        if (!render_and_verify(canvas, canvas.get_width(), canvas.get_height(),
                               gcanvas::color(155, 89, 182, 255)))
        {
            std::cerr << backend << " did not recover from idle frame calls\n";
check(false, "unsatisfied scenario guard");
        }
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        gcanvas::test::MaterialPixelCases material_cases(canvas);
        material_cases.run();
        if (backend == "vulkan")
        {
            verify_managed_vulkan_layers(canvas, true);
            verify_managed_vulkan_gaussian(canvas);
        }
#endif

        bool rejected_negative_framebuffer = false;
        try
        {
            canvas.resize_context(-1, canvas.get_height());
        }
        catch (const std::invalid_argument&)
        {
            rejected_negative_framebuffer = true;
        }
        if (!rejected_negative_framebuffer)
        {
            std::cerr << backend << " accepted a negative framebuffer extent\n";
check(false, "unsatisfied scenario guard");
        }

        if (!verify_zero_framebuffer_discards_commands(
                *window, canvas, backend, window->get_width(), window->get_height()))
        {
            std::cerr << backend << " retained commands while its framebuffer was empty\n";
check(false, "unsatisfied scenario guard");
        }

        if (backend == "vulkan")
        {
            const std::array<gcanvas::color, 5> queued_colors = {
                gcanvas::color(26, 188, 156, 255), gcanvas::color(52, 152, 219, 255),
                gcanvas::color(241, 196, 15, 255), gcanvas::color(230, 126, 34, 255),
                gcanvas::color(149, 165, 166, 255)};
            for (const gcanvas::color& frame_color : queued_colors)
            {
                canvas.set_clear_color(frame_color);
                canvas.set_fill_color(frame_color);
                canvas.fill_rect(0.0f, 0.0f, static_cast<float>(canvas.get_width()),
                                 static_cast<float>(canvas.get_height()));
                canvas.draw_frame();
                canvas.present_frame();
            }
            if (!render_and_verify(canvas, canvas.get_width(), canvas.get_height(),
                                   gcanvas::color(142, 68, 173, 255)))
            {
                std::cerr << "vulkan frame-ring reuse corrupted the next frame\n";
check(false, "unsatisfied scenario guard");
            }
        }

        int callback_after_failure_calls = 0;
        auto throwing_resize = window->subscribe_resize_listener(
            [](gcanvas::resize_event) {
                throw std::runtime_error("native resize listener failed");
            });
        auto callback_after_failure = window->subscribe_resize_listener(
            [&](gcanvas::resize_event) { ++callback_after_failure_calls; });
        bool deferred_resize_failure = false;
        try
        {
            window->set_size(80, 56);
            window->poll_events();
        }
        catch (const std::runtime_error& error)
        {
            deferred_resize_failure =
                std::string(error.what()) == "native resize listener failed";
        }
        throwing_resize.reset();
        callback_after_failure.reset();
        if (!deferred_resize_failure)
        {
            std::cerr << backend << " did not defer a native callback failure\n";
check(false, "unsatisfied scenario guard");
        }
        if (callback_after_failure_calls != 0)
        {
            std::cerr << backend << " dispatched callbacks after a native callback failure\n";
check(false, "unsatisfied scenario guard");
        }

        constexpr int resized_width = 96;
        constexpr int resized_height = 48;
        observed_resize.reset();
        window->set_size(resized_width, resized_height);
        window->poll_events();
        if (!observed_resize || observed_resize->width != resized_width ||
            observed_resize->height != resized_height || window->get_width() != resized_width ||
            window->get_height() != resized_height || canvas.metrics().width != resized_width ||
            canvas.metrics().height != resized_height)
        {
            std::cerr << backend << " logical resize contract mismatch: event=("
                      << (observed_resize ? observed_resize->width : -1) << ','
                      << (observed_resize ? observed_resize->height : -1) << ") window=("
                      << window->get_width() << ',' << window->get_height() << ") canvas=("
                      << canvas.metrics().width << ',' << canvas.metrics().height << ")\n";
check(false, "unsatisfied scenario guard");
        }
        const int actual_width = canvas.get_width();
        const int actual_height = canvas.get_height();
        if (!render_and_verify(canvas, actual_width, actual_height,
                               gcanvas::color(46, 204, 113, 255)))
        {
            std::cerr << backend << " resized pixel readback mismatch\n";
check(false, "unsatisfied scenario guard");
        }
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        material_cases.verify_after_resize();
        if (backend == "vulkan")
        {
            verify_managed_vulkan_layers(canvas, true);
            verify_managed_vulkan_gaussian(canvas);
            std::cout << "Vulkan managed nested layer / frame-slot / resize pixels PASS\n";
        }
#endif

        verify_physical_rect_clip(canvas, backend, actual_width, actual_height);

        if (!verify_path_features(canvas, backend, actual_width, actual_height))
        {
            std::cerr << backend << " path/gradient/transform pixel mismatch\n";
check(false, "unsatisfied scenario guard");
        }

        verify_prepared_paths(canvas, backend, actual_width, actual_height);

        check(!(!render_affine_text_and_verify(canvas, backend, actual_width, actual_height)));

        std::array<std::uint8_t, 16> image_pixels = {231, 76, 60, 255, 52, 152, 219, 255,
                                                     231, 76, 60, 255, 52, 152, 219, 255};
        bool rejected_short_span = false;
        try
        {
            canvas.create_image(2, 2, 4, image_pixels.data(), image_pixels.size() - 1U);
        }
        catch (const std::invalid_argument&)
        {
            rejected_short_span = true;
        }
        if (!rejected_short_span)
        {
            std::cerr << backend << " accepted a short image span\n";
check(false, "unsatisfied scenario guard");
        }

        gcanvas::Image& image =
            canvas.create_image(2, 2, 4, image_pixels.data(), image_pixels.size());
        canvas.set_clear_color(gcanvas::color(0, 0, 0, 255));
        gcanvas::Path pattern_rect;
        pattern_rect.rect(8.0f, 8.0f, 24.0f, 16.0f);
        canvas.fill_path(pattern_rect,
                         gcanvas::Paint::image_pattern(image, 8.0f, 8.0f, 8.0f, 16.0f));
        canvas.draw_frame();
        const auto pattern_pixels = canvas.read_pixels();
        const auto pattern_left = sample_logical_pixel(canvas, pattern_pixels, backend,
                                                       actual_width, actual_height, 10.0f, 16.0f);
        const auto pattern_right = sample_logical_pixel(canvas, pattern_pixels, backend,
                                                        actual_width, actual_height, 14.0f, 16.0f);
        const auto pattern_repeated = sample_logical_pixel(
            canvas, pattern_pixels, backend, actual_width, actual_height, 18.0f, 16.0f);
        const auto pattern_outside = sample_logical_pixel(
            canvas, pattern_pixels, backend, actual_width, actual_height, 48.0f, 16.0f);
        const bool pattern_ok = pattern_left[0] > pattern_left[2] &&
                                pattern_right[2] > pattern_right[0] && pattern_outside[0] < 20 &&
                                pattern_outside[1] < 20 && pattern_outside[2] < 20 &&
                                pattern_repeated[0] > pattern_repeated[2];
        canvas.present_frame();
        if (!pattern_ok)
        {
            std::cerr << backend << " image pattern pixel mismatch\n";
check(false, "unsatisfied scenario guard");
        }
        image_pixels = {52, 152, 219, 255, 52, 152, 219, 255, 52, 152, 219, 255, 52, 152, 219, 255};
        image.update_data(image_pixels.data(), image_pixels.size());
        if (!render_image_and_verify(canvas, image, actual_width, actual_height,
                                     gcanvas::color(52, 152, 219, 255)))
        {
            std::cerr << backend << " dynamic image pixel mismatch\n";
check(false, "unsatisfied scenario guard");
        }

        if (!render_affine_image_and_verify(canvas, image, backend, actual_width, actual_height))
        {
            std::cerr << backend << " affine image pixel mismatch\n";
check(false, "unsatisfied scenario guard");
        }

        check(!(!verify_alpha_features(canvas, image, backend, actual_width, actual_height)));

        check(!(!verify_shadow_features(canvas, backend, actual_width, actual_height)));

        image_pixels = {241, 196, 15, 255, 241, 196, 15, 255, 241, 196, 15, 255, 241, 196, 15, 255};
        image.update_data(image_pixels.data(), image_pixels.size());
        // Image updates must not retroactively affect earlier draws. Exercise
        // both material bindings and the path sampler array in one submission.
        canvas.draw_image(0, 0, 16, 16, image);
        gcanvas::Path version_rect;
        version_rect.rect(16, 0, 16, 16);
        canvas.fill_path(version_rect, gcanvas::Paint::image_pattern(image, 16, 0, 16, 16));
        const std::array<std::uint8_t, 16> green_pixels{
            0, 255, 0, 255, 0, 255, 0, 255, 0, 255, 0, 255, 0, 255, 0, 255};
        image.update_data(green_pixels.data(), green_pixels.size());
        canvas.draw_image(32, 0, 16, 16, image);
        image.update_data(image_pixels.data(), image_pixels.size());
        canvas.draw_image(48, 0, 16, 16, image);
        canvas.draw_frame();
        const auto versions = canvas.read_pixels();
        for (int x : {8, 24, 40, 56})
        {
            const auto pixel = sample_logical_pixel(canvas, versions, backend, actual_width,
                                                    actual_height, static_cast<float>(x), 8);
            check(x == 40 ? pixel[0] < 10 && pixel[1] > 245 : pixel[0] > 230 && pixel[1] > 180,
                  "%s image version mismatch at %d", backend.c_str(), x);
        }
        canvas.present_frame();
        if (!render_image_and_verify(canvas, image, actual_width, actual_height,
                                     gcanvas::color(241, 196, 15, 255)))
        {
            std::cerr << backend << " updated image pixel mismatch\n";
check(false, "unsatisfied scenario guard");
        }

#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        {
            auto foreign_window = gcanvas::Window::create(config);
            material_cases.verify_foreign_context(foreign_window->create_context());
        }
        material_cases.verify_after_resize();
        material_cases.verify_limits(gcanvas::ResourceLimits{});
        std::cout << backend << " material pixel, ownership, cache and resource limits PASS\n";
#endif

        if (backend == "vulkan")
        {
#if !defined(GCANVAS_ENABLE_SHADER_RUNTIME)
            bool layer_rejected = false;
            try { canvas.begin_layer(0.5f); }
            catch (const std::logic_error&) { layer_rejected = true; }
            if (!layer_rejected)
                check(false, "%s", (std::string("Vulkan layer accepted without Shader/Material")).c_str());
#endif
#if defined(GCANVAS_TEST_VULKAN)
            gcanvas::test::verify_vulkan_capture_pixels();
            std::cout << "Vulkan borrowed capture / legacy alpha pixels PASS\n";
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
            {
                // Keep a separate small window for the managed slot/resize
                // sequence; both filter identities now coexist in its Context.
                const auto& asset = gcanvas::shader::gaussian17_asset();
                auto variable_window = gcanvas::Window::create(config);
                auto& variable = variable_window->create_context();
                verify_managed_variable_gaussian(variable, asset);
                const int previous_width = variable.get_width();
                const int previous_height = variable.get_height();
                variable_window->set_size(96, 48);
                variable_window->poll_events();
                auto* native = static_cast<gcanvas::WindowImpl&>(*variable_window)._glfw_window;
                int framebuffer_width = 0, framebuffer_height = 0;
                glfwGetFramebufferSize(native, &framebuffer_width, &framebuffer_height);
                if ((framebuffer_width == previous_width && framebuffer_height == previous_height) ||
                    variable.get_width() != framebuffer_width ||
                    variable.get_height() != framebuffer_height)
                    check(false, "%s", (std::string("managed Gaussian17 resize did not publish physical extent")).c_str());
                verify_managed_variable_gaussian(variable, asset);
            }
#endif
#endif
            constexpr std::size_t vulkan_draw_capacity = 65536U * 2U;
            bool rejected_overflow = false;
            try
            {
                for (std::size_t index = 0; index <= vulkan_draw_capacity; ++index)
                    canvas.fill_rect(0.0f, 0.0f, 1.0f, 1.0f);
            }
            catch (const std::length_error&)
            {
                rejected_overflow = true;
            }
            if (!rejected_overflow)
            {
                std::cerr << "vulkan accepted draw records beyond its GPU buffer capacity\n";
check(false, "unsatisfied scenario guard");
            }
        }
#if defined(GCANVAS_TEST_OPENGL)
        if (backend == "opengl")
        {
            auto* native = static_cast<gcanvas::WindowImpl*>(window.get());
            glfwMakeContextCurrent(native->_glfw_window);
            verify_rejected_image_update(native->_glfw_window);
            gcanvas::test::verify_capture_pixels([](gcanvas::TargetAlphaMode mode,
                                                    gcanvas::test::CaptureExtent& extent,
                                                    const gcanvas::ResourceLimits& limits) {
                gcanvas::opengl::CreateInfo info{};
                info.metrics.width = extent.width;
                info.metrics.height = extent.height;
                info.resource_limits = limits;
                info.host.user_data = &extent;
                info.presentation = gcanvas::opengl::PresentationMode::External;
                info.target_alpha = mode;
                info.host.get_proc_address = [](void*, const char* name) {
                    return glfwGetProcAddress(name);
                };
                info.host.framebuffer_size = gcanvas::test::capture_framebuffer_size;
                return gcanvas::opengl::create_context(info);
            });
            std::cout << "OpenGL borrowed FBO capture / legacy alpha pixels PASS\n";
        }
#endif
    }
    catch (const std::exception& error)
    {
        std::cerr << "GPU test failed: " << error.what() << '\n';
check(false, "unsatisfied scenario guard");
    }
    }
}


int main(int argc, char** argv)
{
    char* filtered[64];
    int count = 0;
    filtered[count++] = argv[0];
    for (int i = 1; i < argc && count < 63; ++i)
    {
        const std::string candidate = argv[i];
        if (candidate == "opengl" || candidate == "vulkan")
        {
            g_backend = argv[i];
            continue;
        }
        filtered[count++] = argv[i];
    }
    if (!g_backend)
    {
        std::fprintf(stderr, "usage: gcanvas_gpu_test <opengl|vulkan>\n");
        return 2;
    }
    return ttest_main__(count, filtered, ttest_invoke_spec_cpp__, TT_USE_COLOR != 0,
                        TT_USE_TAP != 0, TTEST_IS_ATTY__() != 0, TTEST_PRINT_TRACE_DEFAULT__);
}
