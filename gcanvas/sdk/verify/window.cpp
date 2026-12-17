#include <gcanvas/window.hpp>

int main()
{
    auto volatile create_window = &gcanvas::Window::create;
    return create_window == nullptr || gcanvas::WindowConfig{}.backend != gcanvas::Backend::Vulkan;
}
