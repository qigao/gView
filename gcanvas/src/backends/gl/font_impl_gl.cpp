#include "font_impl_gl.hpp"

#include <iostream>
#include <vector>
#include <map>

#include "image_impl_gl.hpp"

namespace gcanvas
{
namespace GCANVAS_GL_PROFILE_NAMESPACE
{
    FontImplGl::FontImplGl(std::string file_path)
    {
        load_from_file(file_path);

        _loaded = true;
    }

    FontImplGl::FontImplGl(const unsigned char* buffer, size_t size)
    {
        load_from_memory(buffer, size);

        _loaded = true;
    }

    void FontImplGl::upload()
    {
        if (!_loaded)
            return;

        int dirty_y = 0;
        int dirty_h = 0;
        const bool has_rows = dirty_atlas_rows(dirty_y, dirty_h);
        sync_atlas_image_pixels();
        auto* iiv = static_cast<ImageImplGl*>(_texture_atlas.get());
        if (has_rows)
            iiv->upload_sparse(dirty_y + dirty_h + 1);
        else if (get_characters().size() <= 1)
            iiv->upload_sparse(0);
        else
            iiv->upload();
        release_atlas_pixels();
        clear_dirty_atlas();

        _uploaded = true;
    }

    void FontImplGl::abandon_atlas() noexcept
    {
        if (_texture_atlas)
            static_cast<ImageImplGl*>(_texture_atlas.get())->_uploaded = false;
        _uploaded = false;
    }

    void FontImplGl::sync_atlas()
    {
        if (!_loaded)
            return;
        if (!_uploaded)
        {
            upload();
            return;
        }
        if (!has_dirty_atlas())
            return;

        int dirty_y = 0;
        int dirty_h = 0;
        const bool has_rows = dirty_atlas_rows(dirty_y, dirty_h);
        sync_atlas_image_pixels();
        auto* iiv = static_cast<ImageImplGl*>(_texture_atlas.get());
        if (has_rows)
            iiv->upload_rows(dirty_y, dirty_h + 1);
        else
            iiv->upload_update();
        clear_dirty_atlas();
    }

    std::unique_ptr<Image> FontImplGl::create_atlas(int width, int height, int components,
                                                       const unsigned char* data)
    {
        const auto size = static_cast<std::size_t>(width) * static_cast<std::size_t>(height) *
                          static_cast<std::size_t>(components);
        ImageConfig config{};
        if (components == 1)
            config.channel_mapping = ImageChannelMapping::CoverageR8;
        return std::make_unique<ImageImplGl>(width, height, components, data, size, config);
    }

} // namespace GCANVAS_GL_PROFILE_NAMESPACE
} // namespace gcanvas
