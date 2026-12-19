#include "window_impl.hpp"

#include "native_window_callbacks.hpp"
#ifdef _WIN32
#include "ime_win32.hpp"
#endif

#include "stb_image.h"
#include <cmath>
#include <algorithm>
#include <exception>
#include <system_error>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

#include "gcanvas/context.hpp"
#ifdef GCANVAS_HAS_OPENGL
#include "gcanvas/backends/opengl.hpp"
#endif
#ifdef GCANVAS_HAS_VULKAN
#include "gcanvas/backends/vulkan.hpp"
#endif

// The Window target follows the explicitly selected renderer components.
// GLFW's Vulkan declarations are needed only by its Vulkan surface adapter.
#define GLFW_INCLUDE_NONE
#ifdef GCANVAS_HAS_VULKAN
#define GLFW_INCLUDE_VULKAN
#endif
#include <GLFW/glfw3.h>
#ifdef _MSC_VER
#include <malloc.h>
#endif
#ifdef _WIN32
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
#elif defined(__APPLE__)
#include "ime_macos.hpp"
#ifdef GCANVAS_HAS_METAL
#import <AppKit/AppKit.h>
#import <QuartzCore/CAMetalLayer.h>
#define GLFW_EXPOSE_NATIVE_COCOA
#include <GLFW/glfw3native.h>
#include "gcanvas/backends/metal.hpp"
#endif
#elif defined(GCANVAS_HAS_X11)
#define GLFW_EXPOSE_NATIVE_X11
#include <GLFW/glfw3native.h>
#include <X11/XKBlib.h>
#include <xkbcommon/xkbcommon.h>
#endif

namespace gcanvas
{
    namespace
    {
        std::uint32_t window_count = 0;
        std::uint32_t minimized_window_count = 0;

        void trim_idle_process_memory() noexcept
        {
            if (window_count == 0 || minimized_window_count != window_count)
                return;
#ifdef _WIN32
#ifdef _MSC_VER
            _heapmin();
#endif
            HeapCompact(GetProcessHeap(), 0);
            SetProcessWorkingSetSize(GetCurrentProcess(),
                                     static_cast<SIZE_T>(-1),
                                     static_cast<SIZE_T>(-1));
#endif
        }
#ifdef GCANVAS_HAS_X11
        // X11 has one active pointer grab per server. Only gCanvas owns this
        // explicit grab on the GLFW connection, on the native owner thread.
        WindowImpl* x11_capture_owner = nullptr;

        std::string x11_shifted_key_name(int scancode)
        {
            Display* display = glfwGetX11Display();
            int first = 0, last = 0;
            XDisplayKeycodes(display, &first, &last);
            if (scancode < first || scancode > last)
                return {};

            // Query the current effective layout group; do not apply the
            // currently held Ctrl/Alt/Lock modifiers or advance XIM state.
            XkbStateRec state{};
            if (XkbGetState(display, XkbUseCoreKbd, &state) != Success)
                throw std::runtime_error("XkbGetState failed");
            unsigned int remaining_modifiers = 0;
            KeySym symbol = NoSymbol;
            if (!XkbLookupKeySym(display, static_cast<::KeyCode>(scancode),
                                 XkbBuildCoreState(ShiftMask, state.group),
                                 &remaining_modifiers, &symbol))
                return {};

            // XKB includes historical non-Unicode keysyms. Let libxkbcommon
            // perform the canonical conversion; never reinterpret the keysym
            // as a codepoint or manufacture an ASCII uppercase character.
            const auto scalar = xkb_keysym_to_utf32(static_cast<xkb_keysym_t>(symbol));
            if (scalar < 0x20U || (scalar >= 0x7fU && scalar < 0xa0U))
                return {};
            char utf8[8]{};
            const int bytes = xkb_keysym_to_utf8(static_cast<xkb_keysym_t>(symbol),
                                                utf8, sizeof(utf8));
            if (bytes <= 0)
                throw std::runtime_error("XKB Unicode keysym conversion failed");
            return std::string(utf8, static_cast<std::size_t>(bytes - 1));
        }
#endif

#ifdef GCANVAS_HAS_OPENGL
        opengl::ProcAddress glfw_get_proc_address(void*, const char* name)
        {
            return reinterpret_cast<opengl::ProcAddress>(glfwGetProcAddress(name));
        }

        void glfw_make_current(void* user_data)
        {
            glfwMakeContextCurrent(static_cast<GLFWwindow*>(user_data));
        }

        void glfw_swap_buffers(void* user_data)
        {
            glfwSwapBuffers(static_cast<GLFWwindow*>(user_data));
        }

        void glfw_set_swap_interval(void*, int interval)
        {
            glfwSwapInterval(interval);
        }

        void glfw_framebuffer_size(void* user_data, int* width, int* height)
        {
            glfwGetFramebufferSize(static_cast<GLFWwindow*>(user_data), width, height);
        }
#endif

#ifdef GCANVAS_HAS_VULKAN
        const char* const* glfw_required_vulkan_extensions(void*, std::uint32_t* count)
        {
            return glfwGetRequiredInstanceExtensions(count);
        }

        int glfw_create_vulkan_surface(void* user_data, std::uintptr_t instance,
                                       std::uint64_t* surface)
        {
            VkSurfaceKHR created_surface = VK_NULL_HANDLE;
            const VkResult result = glfwCreateWindowSurface(reinterpret_cast<VkInstance>(instance),
                                                            static_cast<GLFWwindow*>(user_data),
                                                            nullptr, &created_surface);
            static_assert(sizeof(created_surface) <= sizeof(*surface));
            *surface = 0;
            std::memcpy(surface, &created_surface, sizeof(created_surface));
            return static_cast<int>(result);
        }
#endif
    } // namespace

    /* ------------------------ DOWNCAST ------------------------ */

    inline WindowImpl* getImpl(Window* ptr)
    {
        return (WindowImpl*)ptr;
    }
    inline const WindowImpl* getImpl(const Window* ptr)
    {
        return (const WindowImpl*)ptr;
    }

    void release_pointer_capture_on_window_loss(WindowImpl* impl) noexcept
    {
#ifdef _WIN32
        HWND native_window = glfwGetWin32Window(impl->_glfw_window);
        if (GetCapture() == native_window)
            ReleaseCapture();
#elif defined(GCANVAS_HAS_X11)
        if (x11_capture_owner == impl)
        {
            x11_capture_owner = nullptr;
            Display* display = glfwGetX11Display();
            XUngrabPointer(display, CurrentTime);
            XSync(display, False);
        }
#else
        (void)impl;
#endif
    }

    template <typename Callback>
    void native_callback_boundary(GLFWwindow* window, Callback&& callback) noexcept
    {
        WindowImpl* impl = static_cast<WindowImpl*>(glfwGetWindowUserPointer(window));
        if (impl->_native_callback_errors.pending())
            return;
        try
        {
            std::forward<Callback>(callback)();
        }
        catch (...)
        {
            impl->_native_callback_errors.capture_current();
        }
    }

    /* ------------------------ PUBLIC IMPLEMENTATION ------------------------ */

    std::unique_ptr<Window> Window::create(WindowConfig config)
    {
        return std::make_unique<WindowImpl>(config);
    }

    WindowListenerSubscription::WindowListenerSubscription(
        std::weak_ptr<detail::WindowListenerState> state, std::uint64_t id) noexcept
        : _state(std::move(state)), _id(id)
    {
    }

    WindowListenerSubscription::~WindowListenerSubscription()
    {
        reset();
    }

    WindowListenerSubscription::WindowListenerSubscription(
        WindowListenerSubscription&& other) noexcept
        : _state(std::move(other._state)), _id(std::exchange(other._id, 0))
    {
    }

    WindowListenerSubscription& WindowListenerSubscription::operator=(
        WindowListenerSubscription&& other) noexcept
    {
        if (this != &other)
        {
            reset();
            _state = std::move(other._state);
            _id = std::exchange(other._id, 0);
        }
        return *this;
    }

    void WindowListenerSubscription::reset() noexcept
    {
        const std::uint64_t id = std::exchange(_id, 0);
        if (id == 0)
            return;
        if (const auto state = _state.lock())
            state->remove(id);
        _state.reset();
    }

    bool WindowListenerSubscription::active() const noexcept
    {
        if (_id == 0)
            return false;
        const auto state = _state.lock();
        return state != nullptr && state->contains(_id);
    }

    void Window::set_title(const std::string& title)
    {
        WindowImpl* impl = getImpl(this);
        glfwSetWindowTitle(impl->_glfw_window, title.c_str());
    }

    void Window::set_position(int x, int y)
    {
        WindowImpl* impl = getImpl(this);
        glfwSetWindowPos(impl->_glfw_window, x, y);
    }

    void Window::set_size(int width, int height)
    {
        if (width <= 0 || height <= 0)
        {
            throw std::invalid_argument("gCanvas logical window dimensions must be positive");
        }
        WindowImpl* impl = getImpl(this);
        const gcanvas::vec2 to_logical = impl->window_to_logical_scale();
        const double window_width = static_cast<double>(width) / to_logical.get_x();
        const double window_height = static_cast<double>(height) / to_logical.get_y();
        constexpr double maximum_window_dimension =
            static_cast<double>((std::numeric_limits<int>::max)());
        if (!std::isfinite(window_width) || !std::isfinite(window_height) ||
            window_width > maximum_window_dimension || window_height > maximum_window_dimension)
        {
            throw std::overflow_error("gCanvas logical window dimensions exceed platform limits");
        }
        glfwSetWindowSize(impl->_glfw_window, static_cast<int>(std::lround(window_width)),
                          static_cast<int>(std::lround(window_height)));
        impl->_native_callback_errors.rethrow_pending();
        impl->refresh_window_metrics();
        impl->sync_context_metrics();
        if (_context != nullptr)
        {
            impl->sync_framebuffer_extent(impl->_framebuffer_width,
                                          impl->_framebuffer_height);
        }
    }

    void Window::set_vsync(bool vsync)
    {
        _vsync = vsync;
        if (_context != nullptr)
        {
            _context->set_vsync(vsync);
        }
    }

    void Window::set_scale(float x, float y)
    {
        WindowImpl* impl = getImpl(this);
        impl->_x_scale = x;
        impl->_y_scale = y;
        impl->sync_context_metrics();
    }

    void Window::set_scale(float scalar)
    {
        WindowImpl* impl = getImpl(this);
        impl->_x_scale = scalar;
        impl->_y_scale = scalar;
        impl->sync_context_metrics();
    }

    void Window::set_offset(float x, float y)
    {
        WindowImpl* impl = getImpl(this);
        impl->_x_offset = x; // * impl->_dpi_scale;
        impl->_y_offset = y; // * impl->_dpi_scale;
        impl->sync_context_metrics();
    }

    void Window::set_fullscreen(bool fullscreen)
    {
        WindowImpl* impl = getImpl(this);

        if (is_fullscreen() == fullscreen)
            return;

        release_pointer_capture_on_window_loss(impl);
        if (fullscreen)
        {
            GLFWmonitor* monitor = glfwGetPrimaryMonitor();
            const GLFWvidmode* mode = glfwGetVideoMode(monitor);

            glfwGetWindowPos(impl->_glfw_window, &impl->_last_x_pos, &impl->_last_y_pos);
            glfwGetWindowSize(impl->_glfw_window, &impl->_last_x_scale, &impl->_last_y_scale);

            glfwSetWindowMonitor(impl->_glfw_window, monitor, 0, 0, mode->width, mode->height, 0);
        }
        else
        {
            glfwSetWindowMonitor(impl->_glfw_window, nullptr, impl->_last_x_pos, impl->_last_y_pos,
                                 impl->_last_x_scale, impl->_last_y_scale, 0);
        }
        impl->_native_callback_errors.rethrow_pending();
    }

    bool Window::is_fullscreen()
    {
        WindowImpl* impl = getImpl(this);
        return glfwGetWindowMonitor(impl->_glfw_window) != nullptr;
    }

    bool Window::is_minimized() const noexcept
    {
        const WindowImpl* impl = getImpl(this);
        if (impl->_glfw_window == nullptr)
            return false;
        if (impl->_minimized ||
            glfwGetWindowAttrib(impl->_glfw_window, GLFW_ICONIFIED) == GLFW_TRUE)
            return true;
        int fb_width = 0;
        int fb_height = 0;
        glfwGetFramebufferSize(impl->_glfw_window, &fb_width, &fb_height);
        return fb_width == 0 || fb_height == 0;
    }

    void Window::add_resize_listener(std::function<void(resize_event)> callback)
    {
        WindowImpl* impl = getImpl(this);
        impl->_listeners->add_resize(std::move(callback));
    }

    void Window::add_mouse_move_listener(std::function<void(mouse_move_event)> callback)
    {
        WindowImpl* impl = getImpl(this);
        impl->_listeners->add_mouse_move(std::move(callback));
    }

    void Window::add_mouse_click_listener(std::function<void(mouse_button_event)> callback)
    {
        WindowImpl* impl = getImpl(this);
        impl->_listeners->add_mouse_button(std::move(callback));
    }

    void Window::add_key_listener(std::function<void(key_event)> callback)
    {
        WindowImpl* impl = getImpl(this);
        impl->_listeners->add_key(std::move(callback));
    }

    void Window::add_key_input_complete_listener(std::function<void(key_input_complete_event)> callback)
    {
        getImpl(this)->_listeners->add_key_input_complete(std::move(callback));
    }

    void Window::add_text_listener(std::function<void(text_input_event)> callback)
    {
        WindowImpl* impl = getImpl(this);
        impl->_listeners->add_text(std::move(callback));
    }

    void Window::add_scroll_listener(std::function<void(scroll_event)> callback)
    {
        WindowImpl* impl = getImpl(this);
        impl->_listeners->add_scroll(std::move(callback));
    }

    bool Window::supports_pointer_capture() const noexcept
    {
#ifdef _WIN32
        return true;
#elif defined(GCANVAS_HAS_X11)
        return glfwGetPlatform() == GLFW_PLATFORM_X11;
#else
        return false;
#endif
    }

    bool Window::has_pointer_capture() const noexcept
    {
#ifdef _WIN32
        const WindowImpl* impl = getImpl(this);
        return GetCapture() == glfwGetWin32Window(impl->_glfw_window);
#elif defined(GCANVAS_HAS_X11)
        // A grab is automatically lost when its window becomes unviewable.
        // Retire that lease; no X11 API can query another client's grab.
        if (x11_capture_owner &&
            !glfwGetWindowAttrib(x11_capture_owner->_glfw_window, GLFW_VISIBLE))
            x11_capture_owner = nullptr;
        return x11_capture_owner == getImpl(this);
#else
        return false;
#endif
    }

    void Window::set_pointer_capture(bool captured)
    {
#ifdef _WIN32
        WindowImpl* impl = getImpl(this);
        HWND native_window = glfwGetWin32Window(impl->_glfw_window);
        if (captured)
        {
            if (GetCapture() != native_window)
                SetCapture(native_window);
            if (GetCapture() != native_window)
                throw std::runtime_error("failed to acquire Win32 pointer capture");
            return;
        }

        if (GetCapture() == native_window)
        {
            ReleaseCapture();
            if (GetCapture() == native_window)
                throw std::runtime_error("failed to release Win32 pointer capture");
        }
#elif defined(GCANVAS_HAS_X11)
        if (!supports_pointer_capture())
            throw std::logic_error("native pointer capture is not supported on this platform");
        auto* impl = getImpl(this);
        const bool owns = has_pointer_capture();
        if (!captured)
        {
            if (owns) release_pointer_capture_on_window_loss(impl);
            return;
        }
        if (owns) return;
        if (x11_capture_owner)
            throw std::logic_error("another gCanvas window owns pointer capture");
        if (!glfwGetWindowAttrib(impl->_glfw_window, GLFW_FOCUSED))
            throw std::logic_error("X11 pointer capture requires a focused window");
        // No cursor confinement (confine_to=None), no cursor replacement.
        // Route pointer events to the grabbing window even outside its bounds.
        const int status = XGrabPointer(glfwGetX11Display(), glfwGetX11Window(impl->_glfw_window),
            False, ButtonPressMask | ButtonReleaseMask | PointerMotionMask |
                EnterWindowMask | LeaveWindowMask,
            GrabModeAsync, GrabModeAsync, None, None, CurrentTime);
        if (status != GrabSuccess)
            throw std::runtime_error("XGrabPointer failed: " + std::to_string(status));
        x11_capture_owner = impl;
#else
        (void)captured;
        throw std::logic_error("native pointer capture is not supported on this platform");
#endif
    }

#ifdef _WIN32
    namespace
    {
        [[noreturn]] void clipboard_native_error(const char* operation)
        {
            throw std::system_error(static_cast<int>(GetLastError()), std::system_category(), operation);
        }

        // Explicit retirement on success; on an earlier exception each still
        // owned native obligation is released once, never retried.
        class ClipboardSession
        {
        public:
            explicit ClipboardSession(HWND window)
            {
                if (!OpenClipboard(window)) clipboard_native_error("OpenClipboard");
            }
            ~ClipboardSession()
            {
                if (opened_ && !CloseClipboard()) std::terminate();
            }
            void close()
            {
                opened_ = false;
                if (!CloseClipboard()) clipboard_native_error("CloseClipboard");
            }
            ClipboardSession(const ClipboardSession&) = delete;
            ClipboardSession& operator=(const ClipboardSession&) = delete;
        private:
            bool opened_ = true;
        };

        class ClipboardStorage
        {
        public:
            explicit ClipboardStorage(std::size_t bytes)
                : handle_(GlobalAlloc(GMEM_MOVEABLE, bytes))
            {
                if (!handle_) throw std::bad_alloc();
            }
            ~ClipboardStorage()
            {
                if (handle_ && GlobalFree(handle_) != nullptr) std::terminate();
            }
            HGLOBAL get() const noexcept { return handle_; }
            void transfer() noexcept { handle_ = nullptr; }
            ClipboardStorage(const ClipboardStorage&) = delete;
            ClipboardStorage& operator=(const ClipboardStorage&) = delete;
        private:
            HGLOBAL handle_;
        };

        class ClipboardLock
        {
        public:
            explicit ClipboardLock(HGLOBAL handle) : handle_(handle), data_(GlobalLock(handle))
            {
                if (!data_) clipboard_native_error("GlobalLock");
            }
            ~ClipboardLock() { if (handle_) unlock(); }
            void* data() const noexcept { return data_; }
            void unlock() noexcept
            {
                // A still-locked buffer cannot safely be freed/closed. Treat
                // an actual native unlock failure as an ownership invariant.
                SetLastError(NO_ERROR);
                if (!GlobalUnlock(handle_) && GetLastError() != NO_ERROR) std::terminate();
                handle_ = nullptr;
            }
            ClipboardLock(const ClipboardLock&) = delete;
            ClipboardLock& operator=(const ClipboardLock&) = delete;
        private:
            HGLOBAL handle_;
            void* data_;
        };

        void admit_clipboard_limit(std::size_t maximum)
        {
            if (maximum == 0 || maximum >= static_cast<std::size_t>(std::numeric_limits<int>::max()))
                throw std::invalid_argument("invalid clipboard text limit");
        }
    }
#endif

    void Window::synchronize_text_input(const text_input_target& target)
    {
#ifdef _WIN32
        auto* impl = getImpl(this);
        if (!impl->_ime)
            throw std::logic_error("text input synchronization requires a Window context");
        const auto active = impl->_ime->active_id();
        if (!active)
            return;
        POINT caret{};
        if (target.composition_id == active)
        {
            // Use the inverse of the same window-to-logical mapping as
            // pointer delivery. IMM expects client-window coordinates.
            const auto scale = impl->window_to_logical_scale();
            const double x = target.caret_x / scale.get_x();
            const double y = target.caret_y / scale.get_y();
            constexpr double minimum = static_cast<double>((std::numeric_limits<LONG>::min)());
            constexpr double maximum = static_cast<double>((std::numeric_limits<LONG>::max)());
            if (!std::isfinite(x) || !std::isfinite(y) ||
                x < minimum || x > maximum || y < minimum || y > maximum)
                throw std::invalid_argument("native IME caret is outside the coordinate range");
            caret = {static_cast<LONG>(std::lround(x)), static_cast<LONG>(std::lround(y))};
        }
        impl->_ime->synchronize(target.composition_id, caret);
        impl->_native_callback_errors.rethrow_pending();
#elif defined(__APPLE__)
        auto* impl = getImpl(this);
        if (!impl->_ime)
            throw std::logic_error("text input synchronization requires a Window context");
        if (!impl->_ime->active_id()) return;
        double x = 0.0, y = 0.0;
        if (target.composition_id == impl->_ime->active_id())
        {
            const auto scale = impl->window_to_logical_scale();
            x = target.caret_x / scale.get_x();
            y = target.caret_y / scale.get_y();
        }
        impl->_ime->synchronize(target.composition_id, x, y);
        impl->_native_callback_errors.rethrow_pending();
#else
        if (target.composition_id)
            throw std::logic_error("native composition is unavailable on this platform");
#endif
    }

    bool Window::supports_clipboard() const noexcept
    {
#if defined(_WIN32) || defined(__APPLE__)
        return true;
#else
        return false;
#endif
    }

#ifndef __APPLE__
    void Window::write_clipboard_text(std::string_view text, std::size_t maximum)
    {
#ifdef _WIN32
        admit_clipboard_limit(maximum);
        if (text.size() > maximum) throw std::length_error("clipboard text exceeds limit");
        if (text.find('\0') != std::string_view::npos)
            throw std::invalid_argument("clipboard text contains NUL");
        const int units = text.empty() ? 0 :
            MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, text.data(),
                                static_cast<int>(text.size()), nullptr, 0);
        if (!text.empty() && units == 0) clipboard_native_error("clipboard UTF-8 conversion");
        ClipboardStorage storage((static_cast<std::size_t>(units) + 1U) * sizeof(wchar_t));
        {
            ClipboardLock lock(storage.get());
            auto* wide = static_cast<wchar_t*>(lock.data());
            if (units != 0 &&
                MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, text.data(),
                                    static_cast<int>(text.size()), wide, units) != units)
                clipboard_native_error("clipboard UTF-8 conversion");
            wide[units] = L'\0';
        }
        // Allocate and validate before mutating the real system clipboard.
        ClipboardSession session(glfwGetWin32Window(getImpl(this)->_glfw_window));
        if (!EmptyClipboard()) clipboard_native_error("EmptyClipboard");
        if (!SetClipboardData(CF_UNICODETEXT, storage.get()))
            clipboard_native_error("SetClipboardData");
        storage.transfer();
        session.close();
#else
        (void)text; (void)maximum;
        throw std::logic_error("native clipboard is unavailable on this platform");
#endif
    }

    std::string Window::read_clipboard_text(std::size_t maximum)
    {
#ifdef _WIN32
        admit_clipboard_limit(maximum);
        ClipboardSession session(glfwGetWin32Window(getImpl(this)->_glfw_window));
        if (!IsClipboardFormatAvailable(CF_UNICODETEXT))
        {
            session.close();
            return {};
        }
        HGLOBAL memory = GetClipboardData(CF_UNICODETEXT);
        if (!memory) clipboard_native_error("GetClipboardData");
        const std::size_t extent = GlobalSize(memory);
        if (extent < sizeof(wchar_t) || extent % sizeof(wchar_t) != 0)
            throw std::runtime_error("invalid native clipboard text storage");
        std::string text;
        {
            ClipboardLock lock(memory);
            const auto* wide = static_cast<const wchar_t*>(lock.data());
            const std::size_t capacity = extent / sizeof(wchar_t);
            const std::size_t scan = std::min(capacity, maximum + 1U);
            std::size_t units = 0;
            while (units < scan && wide[units] != L'\0') ++units;
            if (units == scan)
            {
                if (capacity > maximum) throw std::length_error("clipboard text exceeds limit");
                throw std::runtime_error("unterminated native clipboard text");
            }
            if (units != 0)
            {
                const int bytes = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wide,
                    static_cast<int>(units), nullptr, 0, nullptr, nullptr);
                if (bytes == 0) clipboard_native_error("clipboard UTF-16 conversion");
                if (static_cast<std::size_t>(bytes) > maximum)
                    throw std::length_error("clipboard text exceeds limit");
                text.resize(static_cast<std::size_t>(bytes));
                if (WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wide,
                    static_cast<int>(units), text.data(), bytes, nullptr, nullptr) != bytes)
                    clipboard_native_error("clipboard UTF-16 conversion");
            }
        }
        session.close();
        return text;
#else
        (void)maximum;
        throw std::logic_error("native clipboard is unavailable on this platform");
#endif
    }

#endif // !__APPLE__

    void Window::add_focus_listener(std::function<void(focus_event)> callback)
    {
        WindowImpl* impl = getImpl(this);
        impl->_listeners->add_focus(std::move(callback));
    }

    void Window::add_close_listener(std::function<void(close_event)> callback)
    {
        WindowImpl* impl = getImpl(this);
        impl->_listeners->add_close(std::move(callback));
    }

    WindowListenerSubscription Window::subscribe_resize_listener(
        std::function<void(resize_event)> callback)
    {
        return getImpl(this)->_listeners->subscribe_resize(std::move(callback));
    }

    WindowListenerSubscription Window::subscribe_mouse_move_listener(
        std::function<void(mouse_move_event)> callback)
    {
        return getImpl(this)->_listeners->subscribe_mouse_move(std::move(callback));
    }

    WindowListenerSubscription Window::subscribe_mouse_click_listener(
        std::function<void(mouse_button_event)> callback)
    {
        return getImpl(this)->_listeners->subscribe_mouse_button(std::move(callback));
    }

    WindowListenerSubscription Window::subscribe_key_listener(
        std::function<void(key_event)> callback)
    {
        return getImpl(this)->_listeners->subscribe_key(std::move(callback));
    }

    WindowListenerSubscription Window::subscribe_key_input_complete_listener(
        std::function<void(key_input_complete_event)> callback)
    {
        return getImpl(this)->_listeners->subscribe_key_input_complete(std::move(callback));
    }

    WindowListenerSubscription Window::subscribe_text_listener(
        std::function<void(text_input_event)> callback)
    {
        return getImpl(this)->_listeners->subscribe_text(std::move(callback));
    }

    WindowListenerSubscription Window::subscribe_scroll_listener(
        std::function<void(scroll_event)> callback)
    {
        return getImpl(this)->_listeners->subscribe_scroll(std::move(callback));
    }

    WindowListenerSubscription Window::subscribe_focus_listener(
        std::function<void(focus_event)> callback)
    {
        return getImpl(this)->_listeners->subscribe_focus(std::move(callback));
    }

    WindowListenerSubscription Window::subscribe_close_listener(
        std::function<void(close_event)> callback)
    {
        return getImpl(this)->_listeners->subscribe_close(std::move(callback));
    }

    void Window::reset_listener()
    {
        WindowImpl* impl = getImpl(this);
        impl->_listeners->reset();
    }

    namespace
    {
        using NativeCursor = std::unique_ptr<GLFWcursor, decltype(&glfwDestroyCursor)>;

        [[noreturn]] void cursor_failure(const char* operation, const char* description)
        {
            throw std::runtime_error(std::string(operation) +
                (description ? std::string(": ") + description : std::string(" failed")));
        }

        NativeCursor own_cursor(GLFWcursor* cursor, const char* operation)
        {
            if (!cursor)
            {
                const char* description = nullptr;
                glfwGetError(&description);
                cursor_failure(operation, description);
            }
            return NativeCursor(cursor, glfwDestroyCursor);
        }

        void apply_cursor(GLFWwindow* window, GLFWcursor* cursor)
        {
            // GLFW errors are thread-local and sticky. Isolate the error
            // from this void native operation rather than a previous call.
            glfwGetError(nullptr);
            glfwSetCursor(window, cursor);
            const char* description = nullptr;
            if (glfwGetError(&description) != GLFW_NO_ERROR)
                cursor_failure("glfwSetCursor", description);
        }
    }

    void Window::set_cursor(CURSOR_TYPE cursor_type)
    {
        auto* impl = getImpl(this);
        auto it = impl->_default_cursors.find(cursor_type);
        if (it == impl->_default_cursors.end())
        {
            auto native = own_cursor(glfwCreateStandardCursor(cursor_type),
                                     "glfwCreateStandardCursor");
            // The handle is still owned if map allocation throws.
            it = impl->_default_cursors.emplace(cursor_type, native.get()).first;
            native.release();
        }
        apply_cursor(impl->_glfw_window, it->second);
        if (impl->_custom_cursor)
            glfwDestroyCursor(std::exchange(impl->_custom_cursor, nullptr));
    }

    void Window::set_cursor(const Cursor& cursor)
    {
        if (cursor.width <= 0 || cursor.height <= 0 ||
            cursor.hot_x < 0 || cursor.hot_x >= cursor.width ||
            cursor.hot_y < 0 || cursor.hot_y >= cursor.height)
            throw std::invalid_argument("invalid native cursor dimensions or hotspot");

        // GLFW backends use int-sized pixel dimensions. Bound the byte
        // product before conversion or access to caller-owned image bytes.
        const auto width = static_cast<std::size_t>(cursor.width);
        const auto height = static_cast<std::size_t>(cursor.height);
        constexpr auto max_bytes = static_cast<std::size_t>((std::numeric_limits<int>::max)());
        if (height > max_bytes / 4U / width)
            throw std::length_error("native cursor image is too large");
        if (cursor.pixels.size() != width * height * 4U)
            throw std::invalid_argument("native cursor RGBA8 extent mismatch");

        auto* impl = getImpl(this);
        // GLFW takes a non-const pixel pointer in GLFWimage but copies the
        // data before returning; it does not mutate the supplied bytes.
        GLFWimage image{cursor.width, cursor.height,
                        const_cast<unsigned char*>(cursor.pixels.data())};
        auto native = own_cursor(glfwCreateCursor(&image, cursor.hot_x, cursor.hot_y),
                                 "glfwCreateCursor");
        apply_cursor(impl->_glfw_window, native.get());
        auto* retired = std::exchange(impl->_custom_cursor, native.release());
        if (retired) glfwDestroyCursor(retired);
    }

    void Window::minimize()
    {
        WindowImpl* impl = getImpl(this);
        release_pointer_capture_on_window_loss(impl);
        glfwIconifyWindow(impl->_glfw_window);
        impl->_native_callback_errors.rethrow_pending();
    }

    void Window::maximize()
    {
        WindowImpl* impl = getImpl(this);
        glfwMaximizeWindow(impl->_glfw_window);
        impl->_native_callback_errors.rethrow_pending();
    }

    void Window::restore()
    {
        WindowImpl* impl = getImpl(this);
        glfwRestoreWindow(impl->_glfw_window);
        impl->_native_callback_errors.rethrow_pending();
    }

    void Window::close()
    {
        WindowImpl* impl = getImpl(this);
        release_pointer_capture_on_window_loss(impl);
        glfwSetWindowShouldClose(impl->_glfw_window, GLFW_TRUE);
    }

    bool Window::get_vsync()
    {
        return _vsync;
    }

    int Window::refresh_rate_hz()
    {
        auto* window = getImpl(this)->_glfw_window;
        auto* selected = glfwGetWindowMonitor(window);
        if (!selected)
        {
            int x, y, w, h, count = 0;
            glfwGetWindowPos(window, &x, &y);
            glfwGetWindowSize(window, &w, &h);
            auto** monitors = glfwGetMonitors(&count);
            double largest = 0;
            for (int i = 0; i < count; ++i)
            {
                int mx, my, mw, mh;
                glfwGetMonitorWorkarea(monitors[i], &mx, &my, &mw, &mh);
                const double dx = (std::min)(double(x) + w, double(mx) + mw) - (std::max)(x, mx);
                const double dy = (std::min)(double(y) + h, double(my) + mh) - (std::max)(y, my);
                if (dx > 0 && dy > 0 && dx * dy > largest)
                {
                    largest = dx * dy;
                    selected = monitors[i];
                }
            }
        }
        const auto* mode = selected ? glfwGetVideoMode(selected) : nullptr;
        return mode ? mode->refreshRate : 0;
    }

    int Window::get_width()
    {
        WindowImpl* impl = getImpl(this);
        return impl->_logical_width;
    }

    int Window::get_height()
    {
        WindowImpl* impl = getImpl(this);
        return impl->_logical_height;
    }

    gcanvas::vec2 Window::get_content_scale()
    {
        WindowImpl* impl = getImpl(this);
        return gcanvas::vec2(impl->_content_scale_x, impl->_content_scale_y);
    }

    gcanvas::vec2 Window::get_position()
    {
        WindowImpl* impl = getImpl(this);
        int x, y;
        glfwGetWindowPos(impl->_glfw_window, &x, &y);
        return gcanvas::vec2(x, y);
    }

    bool Window::is_running()
    {
        WindowImpl* impl = getImpl(this);
        return !glfwWindowShouldClose(impl->_glfw_window);
    }

    gcanvas::vec2 Window::get_scale()
    {
        WindowImpl* impl = getImpl(this);
        return gcanvas::vec2(impl->_x_scale, impl->_y_scale);
    }

    gcanvas::vec2 Window::get_offset()
    {
        WindowImpl* impl = getImpl(this);
        return gcanvas::vec2(impl->_x_offset, impl->_y_offset);
    }

    float Window::get_dpi_scale()
    {
        WindowImpl* impl = getImpl(this);
        return impl->_dpi_scale;
    }

    double Window::now()
    {
        return glfwGetTime();
    }

    void Window::poll_events()
    {
        WindowImpl* impl = getImpl(this);
        glfwPollEvents();
        impl->_native_callback_errors.rethrow_pending();
    }

    void Window::wait_events()
    {
        WindowImpl* impl = getImpl(this);
        glfwWaitEvents();
        impl->_native_callback_errors.rethrow_pending();
    }

    void Window::wait_events(float time)
    {
        WindowImpl* impl = getImpl(this);
        glfwWaitEventsTimeout(time);
        impl->_native_callback_errors.rethrow_pending();
    }

    void Window::trigger_events() noexcept
    {
        glfwPostEmptyEvent();
    }

    Context& Window::create_context()
    {
        WindowImpl* impl = getImpl(this);
        if (_context != nullptr)
        {
            return *_context;
        }

        std::unique_ptr<Context> context;
        switch (_backend)
        {
        case Backend::OpenGL:
#ifdef GCANVAS_HAS_OPENGL
            context = opengl::create_context(
                {impl->canvas_metrics(),
                 {},
                 {impl->_glfw_window, glfw_get_proc_address, glfw_make_current, glfw_swap_buffers,
                  glfw_set_swap_interval, glfw_framebuffer_size}});
            break;
#else
            throw std::logic_error("gCanvas was built without the OpenGL backend");
#endif
        case Backend::Vulkan:
#ifdef GCANVAS_HAS_VULKAN
            context = vulkan::create_context(
                {impl->canvas_metrics(),
                 {},
                 {impl->_glfw_window, glfw_required_vulkan_extensions, glfw_create_vulkan_surface},
                 _vsync});
            break;
#else
            throw std::logic_error("gCanvas was built without the Vulkan backend");
#endif
        case Backend::Metal:
#ifdef GCANVAS_HAS_METAL
        {
            NSWindow* window = glfwGetCocoaWindow(impl->_glfw_window);
            NSView* view = window.contentView;
            CAMetalLayer* layer = [CAMetalLayer layer];
            layer.contentsScale = window.backingScaleFactor;
            view.wantsLayer = YES;
            view.layer = layer;
            context = metal::create_context(
                {impl->canvas_metrics(), {}, (__bridge void*)layer, _vsync});
            break;
        }
#else
            throw std::logic_error("gCanvas was built without the Metal backend");
#endif
        case Backend::OpenGLES:
        case Backend::WebGPU:
            throw std::logic_error("gCanvas::Window requires a GLFW backend");
        }
#ifdef _WIN32
        impl->_ime = std::make_unique<detail::Win32Ime>(
            glfwGetWin32Window(impl->_glfw_window), *impl->_listeners,
            impl->_native_callback_errors);
#elif defined(__APPLE__)
        impl->_ime = std::make_unique<detail::MacIme>(
            impl->_glfw_window, *impl->_listeners, impl->_native_callback_errors);
#endif
        _context = std::move(context);

        glfwSetWindowUserPointer(impl->_glfw_window, impl);
        glfwSetWindowSizeCallback(impl->_glfw_window, on_window_resize);
        glfwSetFramebufferSizeCallback(impl->_glfw_window, on_framebuffer_resize);
        glfwSetWindowContentScaleCallback(impl->_glfw_window, on_content_scale);
        glfwSetWindowIconifyCallback(impl->_glfw_window, on_window_iconify);
        glfwSetCursorPosCallback(impl->_glfw_window, mouse_position_callback);
        glfwSetMouseButtonCallback(impl->_glfw_window, mouse_button_callback);
        glfwSetKeyCallback(impl->_glfw_window, key_callback);
#ifndef __APPLE__
        glfwSetCharCallback(impl->_glfw_window, char_callback);
#endif
        glfwSetScrollCallback(impl->_glfw_window, scroll_callback);
        glfwSetWindowFocusCallback(impl->_glfw_window, focus_callback);
        glfwSetWindowCloseCallback(impl->_glfw_window, close_callback);

        int framebuffer_width = 0;
        int framebuffer_height = 0;
        glfwGetFramebufferSize(impl->_glfw_window, &framebuffer_width, &framebuffer_height);
        impl->sync_framebuffer_extent(framebuffer_width, framebuffer_height);

        return *_context;
    }

    Context* Window::get_context()
    {
        return _context.get();
    }

    Backend Window::get_backend() const noexcept
    {
        return _backend;
    }

    /* ------------------------ PRIVATE IMPLEMENTATION ------------------------ */

    WindowImpl::WindowImpl(const WindowConfig& config)
    {
        if (config.width <= 0 || config.height <= 0)
        {
            throw std::invalid_argument("gCanvas window dimensions must be positive");
        }
        _native_pixel_size = config.native_pixel_size;
        _backend = config.backend;
        if (_backend == Backend::OpenGLES)
        {
            throw std::invalid_argument(
                "OpenGLES requires an external platform host; gCanvas::Window uses GLFW");
        }
        if (_backend == Backend::WebGPU)
        {
            throw std::invalid_argument(
                "WebGPU requires an HTML canvas. Use gcanvas::webgpu::create_context.");
        }
#ifndef GCANVAS_HAS_OPENGL
        if (_backend == Backend::OpenGL)
        {
            throw std::invalid_argument("OpenGL was not enabled in this gCanvas build");
        }
#endif
#ifndef GCANVAS_HAS_METAL
        if (_backend == Backend::Metal)
        {
            throw std::invalid_argument("Metal was not enabled in this gCanvas build");
        }
#endif
#ifndef GCANVAS_HAS_VULKAN
        if (_backend == Backend::Vulkan)
        {
            throw std::invalid_argument("Vulkan was not enabled in this gCanvas build");
        }
#endif
        if (window_count == 0)
        {
#ifdef GCANVAS_HAS_VULKAN
            glfwInitVulkanLoader(vkGetInstanceProcAddr);
#endif
            if (!glfwInit())
            {
                throw std::runtime_error("Failed to initialize GLFW");
            }
        }

        glfwDefaultWindowHints();
        if (_backend == Backend::Vulkan || _backend == Backend::Metal)
        {
            glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
        }
#ifdef GCANVAS_HAS_OPENGL
        else
        {
            glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
            glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
            glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
            glfwWindowHint(GLFW_STENCIL_BITS, 8);
            glfwWindowHint(GLFW_SAMPLES, 4);
#ifdef __APPLE__
            glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif
        }
#endif
        glfwWindowHint(GLFW_DECORATED, config.decorated);
        glfwWindowHint(GLFW_TRANSPARENT_FRAMEBUFFER, config.transparent);
        glfwWindowHint(GLFW_RESIZABLE, config.resizeable);
        glfwWindowHint(GLFW_VISIBLE, config.visible);
        glfwWindowHint(GLFW_SCALE_TO_MONITOR, !config.native_pixel_size);

        create_window(config);
    }

    WindowImpl::~WindowImpl()
    {
#if defined(_WIN32) || defined(__APPLE__)
        _ime.reset();
#endif
        release_pointer_capture_on_window_loss(this);
        if (_context != nullptr)
        {
#ifdef GCANVAS_HAS_OPENGL
            if (_backend == Backend::OpenGL)
            {
                glfwMakeContextCurrent(_glfw_window);
            }
#endif
            _context.reset();
        }

        for (auto& cursor : _default_cursors)
        {
            glfwDestroyCursor(cursor.second);
        }

        if (_custom_cursor)
            glfwDestroyCursor(_custom_cursor);

        glfwDestroyWindow(_glfw_window);
        if (_minimized && minimized_window_count > 0)
            --minimized_window_count;
        --window_count;

        if (window_count == 0)
        {
            glfwTerminate();
        }
    }

    GLFWwindow* WindowImpl::getGLFWWindow()
    {
        return _glfw_window;
    }

    CanvasMetrics WindowImpl::canvas_metrics() const
    {
        return {_logical_width, _logical_height, _x_scale, _y_scale,
                _x_offset, _y_offset, _dpi_scale};
    }

    bool WindowImpl::refresh_window_metrics()
    {
        int framebuffer_width = 0;
        int framebuffer_height = 0;
        glfwGetFramebufferSize(_glfw_window, &framebuffer_width, &framebuffer_height);

        float content_scale_x = 1.0f;
        float content_scale_y = 1.0f;
        glfwGetWindowContentScale(_glfw_window, &content_scale_x, &content_scale_y);
        if (!std::isfinite(content_scale_x) || !std::isfinite(content_scale_y) ||
            content_scale_x <= 0.0f || content_scale_y <= 0.0f)
        {
            throw std::runtime_error("GLFW returned an invalid window content scale");
        }

        _framebuffer_width = framebuffer_width;
        _framebuffer_height = framebuffer_height;
        _content_scale_x = content_scale_x;
        _content_scale_y = content_scale_y;
        // CanvasMetrics has a source-compatible uniform DPI scale. GLFW platforms used by
        // gCanvas report equal axes in normal desktop configurations; retain the historical
        // y-axis projection while exposing both raw values through get_content_scale().
        _dpi_scale = _native_pixel_size ? 1.0f : content_scale_y;

        if (framebuffer_width == 0 || framebuffer_height == 0)
        {
            return false;
        }

        const int logical_width = _native_pixel_size
                                      ? framebuffer_width
                                      : static_cast<int>(std::lround(
                                            framebuffer_width / _dpi_scale));
        const int logical_height = _native_pixel_size
                                       ? framebuffer_height
                                       : static_cast<int>(std::lround(
                                             framebuffer_height / _dpi_scale));
        if (logical_width <= 0 || logical_height <= 0)
        {
            throw std::runtime_error("GLFW window metrics produced an empty logical viewport");
        }
        const bool changed = logical_width != _logical_width || logical_height != _logical_height;
        _logical_width = logical_width;
        _logical_height = logical_height;
        return changed;
    }

    gcanvas::vec2 WindowImpl::window_to_logical_scale() const
    {
        int window_width = 0;
        int window_height = 0;
        glfwGetWindowSize(_glfw_window, &window_width, &window_height);
        const detail::WindowCoordinateScale scale = detail::window_to_logical_scale(
            _logical_width, _logical_height, window_width, window_height);
        return gcanvas::vec2(static_cast<float>(scale.x), static_cast<float>(scale.y));
    }

    detail::LogicalPointerPosition WindowImpl::window_position_to_logical(double x,
                                                                           double y) const
    {
        int window_width = 0;
        int window_height = 0;
        glfwGetWindowSize(_glfw_window, &window_width, &window_height);
        return detail::map_window_position_to_logical(
            x, y, _logical_width, _logical_height, window_width, window_height);
    }

    void WindowImpl::sync_context_metrics()
    {
        if (_context != nullptr)
        {
            _context->set_metrics(canvas_metrics());
        }
    }

    void WindowImpl::sync_framebuffer_extent(int width, int height)
    {
        if (_context == nullptr)
        {
            return;
        }
        if (width == _synced_framebuffer_width && height == _synced_framebuffer_height)
        {
            return;
        }
        _context->resize_context(width, height);
        _synced_framebuffer_width = width;
        _synced_framebuffer_height = height;
    }

    void WindowImpl::create_window(const WindowConfig& config)
    {
        std::string full_title = config.title;
#ifndef NDEBUG
        full_title += _backend == Backend::Vulkan ? " - [Vulkan]"
                    : _backend == Backend::Metal ? " - [Metal]" : " - [OpenGL]";
#endif

        _glfw_window =
            glfwCreateWindow(config.width, config.height, full_title.c_str(), NULL, NULL);
        if (!_glfw_window)
        {
            const char* errorText = NULL;
            glfwGetError(&errorText);
            if (window_count == 0)
            {
                glfwTerminate();
            }
            throw std::runtime_error(errorText != nullptr ? errorText
                                                          : "Failed to create GLFW window");
        }
        ++window_count;
        glfwSetInputMode(_glfw_window, GLFW_LOCK_KEY_MODS, GLFW_TRUE);
        load_icon(config);

        if (config.position_x != -1 && config.position_y != -1)
        {
            set_position(config.position_x, config.position_y);
        }

#ifdef GCANVAS_HAS_OPENGL
        if (_backend == Backend::OpenGL)
        {
            glfwMakeContextCurrent(_glfw_window);
        }
#endif
        refresh_window_metrics();

        _vsync = config.vsync;
#ifdef GCANVAS_HAS_OPENGL
        if (_backend == Backend::OpenGL)
        {
            glfwSwapInterval(_vsync ? 1 : 0);
        }
#endif

        //_x_scale = config.x_scale;
        //_y_scale = config.y_scale;
    }

    void WindowImpl::load_icon(const WindowConfig& config)
    {
        if (config.icon_file == nullptr)
            return;

        GLFWimage icon[1];
        int numComponents;
        icon[0].pixels =
            stbi_load(config.icon_file, &icon[0].width, &icon[0].height, &numComponents, 4);

        if (icon[0].pixels == NULL)
        {
            std::cerr << "Error: Unable to load Icon: " << config.icon_file << "\n";
            return;
        }

        glfwSetWindowIcon(_glfw_window, 1, icon);
        stbi_image_free(icon[0].pixels);
    }

    /* ------------------------ EVENTS ------------------------ */

    void on_window_resize_impl(GLFWwindow* window, int width, int height)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);
        winImpl->refresh_window_metrics();
        if (winImpl->get_context() != nullptr)
        {
            winImpl->sync_context_metrics();
            if (winImpl->_minimized)
                winImpl->sync_framebuffer_extent(0, 0);
            else
                winImpl->sync_framebuffer_extent(winImpl->_framebuffer_width,
                                                  winImpl->_framebuffer_height);
        }

#ifdef DEBUG
        std::cout << "event: resize "
                  << "width: " << width << " height: " << height << std::endl;
#endif

        winImpl->_listeners->publish(
            resize_event{winImpl->_logical_width, winImpl->_logical_height});
    }

    void on_framebuffer_resize_impl(GLFWwindow* window, int, int)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);
        const bool logical_size_changed = winImpl->refresh_window_metrics();
        if (winImpl->get_context() != nullptr)
        {
            winImpl->sync_context_metrics();
            if (winImpl->_minimized)
                winImpl->sync_framebuffer_extent(0, 0);
            else
                winImpl->sync_framebuffer_extent(winImpl->_framebuffer_width,
                                                  winImpl->_framebuffer_height);
        }
        if (logical_size_changed)
        {
            winImpl->_listeners->publish(
                resize_event{winImpl->_logical_width, winImpl->_logical_height});
        }
    }

    void on_content_scale_impl(GLFWwindow* window, float, float)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);
        winImpl->refresh_window_metrics();
        if (winImpl->get_context() != nullptr)
        {
            winImpl->sync_context_metrics();
            if (winImpl->_minimized)
                winImpl->sync_framebuffer_extent(0, 0);
            else
                winImpl->sync_framebuffer_extent(winImpl->_framebuffer_width,
                                                  winImpl->_framebuffer_height);
        }
        winImpl->_listeners->publish(
            resize_event{winImpl->_logical_width, winImpl->_logical_height});
    }

    void on_window_iconify_impl(GLFWwindow* window, int iconified)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);
        const bool was_minimized = winImpl->_minimized;
        winImpl->_minimized = (iconified == GLFW_TRUE);
        if (winImpl->_minimized != was_minimized)
        {
            if (winImpl->_minimized)
                ++minimized_window_count;
            else if (minimized_window_count > 0)
                --minimized_window_count;
        }
        if (winImpl->_minimized)
        {
            release_pointer_capture_on_window_loss(winImpl);
            if (winImpl->get_context() != nullptr)
            {
                winImpl->sync_framebuffer_extent(0, 0);
            }
            trim_idle_process_memory();
            return;
        }
        winImpl->refresh_window_metrics();
        if (winImpl->get_context() != nullptr)
        {
            winImpl->sync_context_metrics();
            winImpl->sync_framebuffer_extent(winImpl->_framebuffer_width,
                                              winImpl->_framebuffer_height);
        }
    }

    void mouse_position_callback_impl(GLFWwindow* window, double x, double y)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);

        /*
        if (winImpl->buttonEvent == 1)
        {
            winImpl->offset_cpx = x - winImpl->cp_x;
            winImpl->offset_cpy = y - winImpl->cp_y;
        }
        */
#ifdef DEBUG
        std::cout << "event: mouse_position "
                  << "x: " << x << " y: " << y << std::endl;
#endif
        const detail::LogicalPointerPosition logical =
            winImpl->window_position_to_logical(x, y);
        winImpl->_listeners->publish(mouse_move_event{logical.x, logical.y});
    }

    void mouse_button_callback_impl(GLFWwindow* window, int button, int action, int mods)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);

        /*
        if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS)
        {
            winImpl->buttonEvent = 1;
            double x, y;
            glfwGetCursorPos(window, &x, &y);
            winImpl->cp_x = floor(x);
            winImpl->cp_y = floor(y);
        }
        if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE)
        {
            winImpl->buttonEvent = 0;
            winImpl->cp_x = 0;
            winImpl->cp_y = 0;
        }
        */
#ifdef DEBUG
        std::cout << "event: mouse_button "
                  << "button: " << button << " action: " << action << " mods: " << mods
                  << std::endl;
#endif
        double x, y;
        glfwGetCursorPos(window, &x, &y);
        const detail::LogicalPointerPosition logical =
            winImpl->window_position_to_logical(x, y);

        winImpl->_listeners->publish(mouse_button_event{(mouse_button)button, (input_action)action,
                                                        (mouse_mod)mods, logical.x, logical.y});
    }

    void key_callback_impl(GLFWwindow* window, int key, int scancode, int action, int mods)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);
        const char* native_name = glfwGetKeyName(key, scancode);
        // GLFW owns the returned bytes and another query can invalidate them.
        // Copy before publishing to any listener (which may itself query GLFW).
        std::string key_name = native_name ? native_name : "";
        std::string shifted;
        std::uint64_t key_input_id = 0;
#ifdef __APPLE__
        if (winImpl->_ime)
        {
            shifted = winImpl->_ime->shifted_key_name(scancode, action == GLFW_RELEASE);
            key_input_id = winImpl->_ime->begin_key_input(scancode, action == GLFW_RELEASE);
        }
#elif defined(_WIN32)
        shifted = detail::win32_shifted_key_name(GetKeyboardLayout(0), scancode);
#elif defined(GCANVAS_HAS_X11)
        if (glfwGetPlatform() == GLFW_PLATFORM_X11)
            shifted = x11_shifted_key_name(scancode);
#endif

#ifdef DEBUG
        std::cout << "event: key "
                  << "key: " << key << " scancode: " << scancode << " action: " << action
                  << " mods: " << mods << std::endl;
#endif

        winImpl->_listeners->publish(key_event{(keyboard_key)key, scancode, (input_action)action,
                                               (keyboard_mod)mods, std::move(key_name), std::move(shifted), key_input_id});
    }

    void char_callback_impl(GLFWwindow* window, unsigned int codepoint)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);

        std::string utf8 = Font::UnicodeToUTF8(codepoint);

#ifdef DEBUG
        std::cout << "event: char "
                  << "char: " << codepoint << std::endl;
#endif

#ifdef _WIN32
        const auto composition_id = winImpl->_ime->active_id();
#else
        const std::uint64_t composition_id = 0;
#endif
        winImpl->_listeners->publish(text_input_event{text_input_kind::Commit, composition_id, utf8});
    }

    void scroll_callback_impl(GLFWwindow* window, double xoffset, double yoffset)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);

#ifdef DEBUG
        std::cout << "event: scroll "
                  << "xoffset: " << xoffset << " yoffset: " << yoffset << std::endl;
#endif
        winImpl->_listeners->publish(scroll_event{xoffset, yoffset});
    }

    void focus_callback_impl(GLFWwindow* window, int focused)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);
        if (focused != GLFW_TRUE)
            release_pointer_capture_on_window_loss(winImpl);
        winImpl->_listeners->publish(focus_event{focused == GLFW_TRUE});
    }

    void close_callback_impl(GLFWwindow* window)
    {
        WindowImpl* winImpl = (WindowImpl*)glfwGetWindowUserPointer(window);
        release_pointer_capture_on_window_loss(winImpl);
        winImpl->_listeners->publish(close_event{});
    }

    void on_window_resize(GLFWwindow* window, int width, int height) noexcept
    {
        native_callback_boundary(
            window, [&] { on_window_resize_impl(window, width, height); });
    }

    void on_framebuffer_resize(GLFWwindow* window, int width, int height) noexcept
    {
        native_callback_boundary(
            window, [&] { on_framebuffer_resize_impl(window, width, height); });
    }

    void on_content_scale(GLFWwindow* window, float x_scale, float y_scale) noexcept
    {
        native_callback_boundary(
            window, [&] { on_content_scale_impl(window, x_scale, y_scale); });
    }

    void on_window_iconify(GLFWwindow* window, int iconified) noexcept
    {
        native_callback_boundary(
            window, [&] { on_window_iconify_impl(window, iconified); });
    }

    void mouse_position_callback(GLFWwindow* window, double x, double y) noexcept
    {
        native_callback_boundary(
            window, [&] { mouse_position_callback_impl(window, x, y); });
    }

    void mouse_button_callback(GLFWwindow* window, int button, int action, int mods) noexcept
    {
        native_callback_boundary(
            window, [&] { mouse_button_callback_impl(window, button, action, mods); });
    }

    void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods) noexcept
    {
        native_callback_boundary(
            window, [&] { key_callback_impl(window, key, scancode, action, mods); });
    }

    void char_callback(GLFWwindow* window, unsigned int codepoint) noexcept
    {
        native_callback_boundary(
            window, [&] { char_callback_impl(window, codepoint); });
    }

    void scroll_callback(GLFWwindow* window, double xoffset, double yoffset) noexcept
    {
        native_callback_boundary(
            window, [&] { scroll_callback_impl(window, xoffset, yoffset); });
    }

    void focus_callback(GLFWwindow* window, int focused) noexcept
    {
        native_callback_boundary(window, [&] { focus_callback_impl(window, focused); });
    }

    void close_callback(GLFWwindow* window) noexcept
    {
        native_callback_boundary(window, [&] { close_callback_impl(window); });
    }

} // namespace gcanvas
