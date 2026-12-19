#include "tinytest.hpp"

#ifdef GCANVAS_TEST_OPENGL
#include "gcanvas/backends/opengl.hpp"
#endif

#include <stdexcept>
#ifdef GCANVAS_TEST_METAL
#include "gcanvas/backends/metal.hpp"
#endif

#ifdef GCANVAS_TEST_VULKAN
#include "gcanvas/backends/vulkan.hpp"
#endif

suite("gcanvas backend link")
{
#ifdef GCANVAS_TEST_METAL
    it("rejects a missing Metal layer")
    {
        check_throws_as(gcanvas::metal::create_context({}), std::invalid_argument);
    }
#endif
#ifdef GCANVAS_TEST_OPENGL
    it("exports the OpenGL factory and rejects an empty configuration")
    {
        auto volatile opengl_factory = &gcanvas::opengl::create_context;
        check_not_null(opengl_factory);
        check_throws_as(gcanvas::opengl::create_context({}), std::invalid_argument);
    }
#endif

#ifdef GCANVAS_TEST_VULKAN
    it("exports the Vulkan factory and rejects an empty configuration")
    {
        auto volatile vulkan_factory = &gcanvas::vulkan::create_context;
        check_not_null(vulkan_factory);
        check_throws_as(gcanvas::vulkan::create_context({}), std::invalid_argument);
    }
#endif
}
