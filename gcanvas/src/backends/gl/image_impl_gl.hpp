#ifndef GCANVAS_IMAGE_IMPL_GL_HPP
#define GCANVAS_IMAGE_IMPL_GL_HPP

#include "gcanvas/image.hpp"

#include <map>
#include <string>
#include "gl_api.hpp"


namespace gcanvas
{
namespace GCANVAS_GL_PROFILE_NAMESPACE
{
    class ImageImplGl : public Image
    {
    public:
        ImageImplGl(std::string file_path, ImageConfig imageConfig);
        ImageImplGl(int width, int height, int components, const unsigned char* data,
                        std::size_t size, ImageConfig imageConfig);
        ~ImageImplGl();

        GLuint _image;
        uint32_t _mipLevels = 1;

        GLenum _type;
        GLint _internal_format;

        bool _uploaded = false;
        ImageConfig config() const noexcept { return _imageConfig; }

        void upload();
        void upload_sparse(int populated_rows);
        void upload_update();
        void upload_rows(int y, int height);
        void bind(GLuint texture_unit);

    private:
        void init_format();
        void configure_texture_parameters();
    };

} // namespace GCANVAS_GL_PROFILE_NAMESPACE
} // namespace gcanvas

#endif // GCANVAS_IMAGE_IMPL_GL_HPP
