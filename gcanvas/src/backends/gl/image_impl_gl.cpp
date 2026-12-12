#include "image_impl_gl.hpp"

#include <algorithm>
#include <iostream>
#include <cstring>
#include <cmath>
#include <stdexcept>

#include <stb_image.h>

namespace gcanvas
{
namespace GCANVAS_GL_PROFILE_NAMESPACE
{
    namespace
    {
        class TextureBindingScope
        {
        public:
            explicit TextureBindingScope(GLuint texture)
            {
                glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_);
                glBindTexture(GL_TEXTURE_2D, texture);
            }

            ~TextureBindingScope()
            {
                glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(previous_));
            }

            TextureBindingScope(const TextureBindingScope&) = delete;
            TextureBindingScope& operator=(const TextureBindingScope&) = delete;

        private:
            GLint previous_ = 0;
        };
        // Memory-backed images carry tightly packed rows, including odd R8 widths.
        class PixelUnpackScope
        {
        public:
            PixelUnpackScope()
            {
                glGetIntegerv(GL_UNPACK_ALIGNMENT, &previous_);
                glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
            }
            ~PixelUnpackScope()
            {
                glPixelStorei(GL_UNPACK_ALIGNMENT, previous_);
            }
            PixelUnpackScope(const PixelUnpackScope&) = delete;
            PixelUnpackScope& operator=(const PixelUnpackScope&) = delete;

        private:
            GLint previous_ = 4;
        };
    }

    ImageImplGl::ImageImplGl(std::string file_path, ImageConfig imageConfig)
    {
        _imageConfig = imageConfig;
        stbi_uc* data =
            stbi_load(file_path.c_str(), &_width, &_height, &_components, STBI_rgb_alpha);
        if (data != nullptr)
        {
            _components = 4;
            _name = file_path;
            try
            {
                assign_pixels(data, required_pixel_bytes());
            }
            catch (...)
            {
                stbi_image_free(data);
                throw;
            }
            stbi_image_free(data);
            

            if (imageConfig.mipmaps)
            {
                _mipLevels =
                    static_cast<uint32_t>(std::floor(std::log2(std::max(_width, _height)))) + 1;
            }

        }
        else
        {
            throw std::runtime_error("Could not load image: " + file_path);
        }

        init_format();
    }

    ImageImplGl::ImageImplGl(int width, int height, int components,
                                     const unsigned char* data,
                                     std::size_t size, ImageConfig imageConfig)
    {
        _imageConfig = imageConfig;
        _width = width;
        _height = height;
        _components = components;
        _name = "noname_" + std::to_string(rand() % 10000);
        assign_pixels(data, size);

        if (imageConfig.mipmaps)
        {
            _mipLevels = static_cast<uint32_t>(std::floor(std::log2(std::max(width, height)))) + 1;
        }

        init_format();
    }

    ImageImplGl::~ImageImplGl()
    {        
        if (_uploaded)
        {               
            glDeleteTextures(1, &_image);
            _uploaded = false;
        }
    }

    void ImageImplGl::configure_texture_parameters()
    {
        if (_imageConfig.channel_mapping == ImageChannelMapping::CoverageR8)
        {
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_R, GL_ONE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_G, GL_ONE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_B, GL_ONE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_A, GL_RED);
        }

        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);

        if (_mipLevels > 1)
        {
            switch (_imageConfig.imagefiltering)
            {
            case ImageFiltering::NEAREST:
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_NEAREST);
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                break;
            case ImageFiltering::LINEAR:
            default:
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                break;
            }
            glGenerateMipmap(GL_TEXTURE_2D);
        }
        else
        {
            switch (_imageConfig.imagefiltering)
            {
            case ImageFiltering::NEAREST:
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                break;
            case ImageFiltering::LINEAR:
            default:
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                break;
            }
        }
    }

    void ImageImplGl::upload()
    {
        if (_data == nullptr)
            return;

        glGenTextures(1, &_image);
        const TextureBindingScope binding(_image);

        const PixelUnpackScope unpack;
        glTexImage2D(GL_TEXTURE_2D, 0, _internal_format, _width, _height, 0, _type,
                     GL_UNSIGNED_BYTE, _data);

        configure_texture_parameters();

        _uploaded = true;
    }

    void ImageImplGl::upload_sparse(int populated_rows)
    {
        if (_data == nullptr)
            return;
        if (_mipLevels > 1 || populated_rows >= _height)
        {
            upload();
            return;
        }

        glGenTextures(1, &_image);
        const TextureBindingScope binding(_image);

        const PixelUnpackScope unpack;
        glTexImage2D(GL_TEXTURE_2D, 0, _internal_format, _width, _height, 0, _type,
                     GL_UNSIGNED_BYTE, nullptr);
        if (populated_rows > 0)
        {
            const int clamped_rows = (std::min)(populated_rows, _height);
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, _width, clamped_rows, _type,
                            GL_UNSIGNED_BYTE, _data);
        }

        configure_texture_parameters();

        _uploaded = true;
    }

    void ImageImplGl::upload_update()
    {
        const TextureBindingScope binding(_image);
        const PixelUnpackScope unpack;
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, _width, _height, _type, GL_UNSIGNED_BYTE, _data);
    }

    void ImageImplGl::upload_rows(int y, int height)
    {
        if (!_uploaded || !_data || height <= 0 || y < 0 || y >= _height)
            return;
        const int clamped_h = (std::min)(height, _height - y);
        const std::size_t row_bytes =
            static_cast<std::size_t>(_width) * static_cast<std::size_t>(_components);
        const TextureBindingScope binding(_image);
        const PixelUnpackScope unpack;
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, y, _width, clamped_h, _type, GL_UNSIGNED_BYTE,
                        _data + static_cast<std::size_t>(y) * row_bytes);
    }

    void ImageImplGl::bind(GLuint texture_unit)
    {
        glActiveTexture(GL_TEXTURE0 + texture_unit);
        glBindTexture(GL_TEXTURE_2D, _image);
    }

    void ImageImplGl::init_format()
    {
        switch (_components)
        {
        case 1:
            _type = GL_RED;
            _internal_format = GL_R8;
            break;
        case 2:
            _type = GL_RG;
            _internal_format = GL_RG8;
            break;
        case 3:
            _type = GL_RGB;
            _internal_format = GL_RGB8;
            break;
        case 4:
        default:
            _type = GL_RGBA;
            _internal_format = GL_RGBA8;
            break;
        }
    }    

} // namespace GCANVAS_GL_PROFILE_NAMESPACE
} // namespace gcanvas
