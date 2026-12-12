#include "font_atlas_packer.hpp"
#include "gcanvas/font.hpp"
#include "msdf_generator.hpp"
#include "text_glyph_layout.hpp"

#include <ft2build.h>
#include FT_FREETYPE_H
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <vector>

namespace gcanvas
{
    namespace
    {
        // Optimal Chlumsky MSDF generation parameters:
        // 36px EM size with 4px distance range and 3px padding yields crisp corners
        // across 8px..256px display sizes while packing ~3,000+ CJK glyphs into 2048^2.
        constexpr unsigned int kMsdfEmSize = 36U;
        constexpr float kMsdfPxRange = 4.0f;
        constexpr unsigned int kMsdfPadding = 3U;
    } // namespace

    struct Font::DynamicState
    {
        std::vector<unsigned char> font_bytes;
        FT_Library ft_library = nullptr;
        FT_Face ft_face = nullptr;
        bool use_msdf = false;
        unsigned int atlas_width = 0;
        unsigned int atlas_height = 0;
        unsigned int components = 4;
        std::unique_ptr<detail::FontAtlasPacker> packer;
        std::unordered_set<char32_t> missing_codepoints;
        bool atlas_dirty = false;
        unsigned int dirty_y_min = std::numeric_limits<unsigned int>::max();
        unsigned int dirty_y_max = 0;

        ~DynamicState()
        {
            if (ft_face != nullptr)
                FT_Done_Face(ft_face);
            if (ft_library != nullptr)
                FT_Done_FreeType(ft_library);
        }

        void mark_dirty_rows(unsigned int y, unsigned int h) noexcept
        {
            if (h == 0)
                return;
            atlas_dirty = true;
            dirty_y_min = (std::min)(dirty_y_min, y);
            dirty_y_max = (std::max)(dirty_y_max, (std::min)(atlas_height, y + h));
        }
    };

    Font::Font() = default;

    Font::Font(float line_height, std::map<char32_t, character> characters)
        : _line_height(line_height), _characters(std::move(characters))
    {
    }

    Font::~Font() = default;

    const std::map<char32_t, character>& Font::get_characters() const noexcept
    {
        return _characters;
    }

    float Font::get_line_height() const noexcept
    {
        return _line_height;
    }

    float Font::get_ascent() const noexcept
    {
        return _ascent;
    }

    float Font::get_descent() const noexcept
    {
        return _descent;
    }

    gcanvas::Image& Font::get_image()
    {
        return *_texture_atlas;
    }

    bool Font::is_color_font() const noexcept
    {
        return _is_color_font;
    }

    bool Font::is_msdf() const noexcept
    {
        return _is_msdf;
    }

    float Font::msdf_px_range() const noexcept
    {
        return _msdf_px_range;
    }

    bool Font::has_glyph(char32_t codepoint) const noexcept
    {
        if (_characters.find(codepoint) != _characters.end())
            return true;
        if (!_dynamic || !_dynamic->ft_face)
            return false;
        return FT_Get_Char_Index(_dynamic->ft_face, static_cast<FT_ULong>(codepoint)) != 0;
    }

    bool Font::has_dirty_atlas() const noexcept
    {
        return _dynamic != nullptr && _dynamic->atlas_dirty;
    }

    bool Font::dirty_atlas_rows(int& out_y, int& out_height) const noexcept
    {
        if (!_dynamic || !_dynamic->atlas_dirty || _dynamic->dirty_y_max <= _dynamic->dirty_y_min)
            return false;
        out_y = static_cast<int>(_dynamic->dirty_y_min);
        out_height = static_cast<int>(_dynamic->dirty_y_max - _dynamic->dirty_y_min);
        return true;
    }

    void Font::sync_atlas_image_pixels() const
    {
        if (_dynamic != nullptr && _texture_atlas != nullptr && !_texture_atlas->_pixels.empty())
        {
            _texture_atlas->_data = _texture_atlas->_pixels.data();
        }
    }

    void Font::clear_dirty_atlas() const noexcept
    {
        if (_dynamic != nullptr)
        {
            _dynamic->atlas_dirty = false;
            _dynamic->dirty_y_min = std::numeric_limits<unsigned int>::max();
            _dynamic->dirty_y_max = 0;
        }
    }

    bool Font::ensure_glyph(char32_t codepoint) const
    {
        if (!_dynamic || !_dynamic->ft_face)
            return false;
        if (_characters.find(codepoint) != _characters.end())
            return false;
        if (_dynamic->missing_codepoints.find(codepoint) != _dynamic->missing_codepoints.end())
            return false;

        const std::size_t expected_atlas_bytes =
            static_cast<std::size_t>(_dynamic->atlas_width) * _dynamic->atlas_height *
            _dynamic->components;
        unsigned char* atlas_data =
            (_texture_atlas != nullptr &&
             _texture_atlas->_pixels.size() == expected_atlas_bytes)
                ? _texture_atlas->_pixels.data()
                : nullptr;
        if (atlas_data == nullptr)
            return false;

        FT_Face face = _dynamic->ft_face;
        const FT_UInt gindex = (codepoint == 0)
                                   ? 0U
                                   : FT_Get_Char_Index(face, static_cast<FT_ULong>(codepoint));
        if (codepoint != 0 && gindex == 0)
        {
            _dynamic->missing_codepoints.insert(codepoint);
            return false;
        }

        if (_dynamic->use_msdf)
        {
            FT_Set_Pixel_Sizes(face, 0, kMsdfEmSize);
            if (FT_Load_Glyph(face, gindex, FT_LOAD_NO_BITMAP | FT_LOAD_NO_HINTING) != 0)
            {
                _dynamic->missing_codepoints.insert(codepoint);
                return false;
            }

            const float scale_to_metric =
                static_cast<float>(LOADED_HEIGHT) / static_cast<float>(kMsdfEmSize);
            const int advance = static_cast<int>(
                std::lround((static_cast<double>(face->glyph->advance.x) / 64.0) * scale_to_metric));

            detail::MsdfGlyphBitmap msdf{};
            if (face->glyph->format == FT_GLYPH_FORMAT_OUTLINE &&
                detail::generate_mtsdf_from_outline(&face->glyph->outline, kMsdfPxRange,
                                                    kMsdfPadding, msdf))
            {
                detail::FontAtlasPacker::Origin origin{};
                try
                {
                    origin = _dynamic->packer->place(msdf.width, msdf.height);
                }
                catch (const std::length_error&)
                {
                    // Atlas full: gracefully skip adding rather than crashing the UI frame.
                    _dynamic->missing_codepoints.insert(codepoint);
                    return false;
                }

                const unsigned int tex_w = _dynamic->atlas_width;
                for (unsigned int row = 0; row < msdf.height; ++row)
                {
                    const std::size_t dst_off =
                        (static_cast<std::size_t>(origin.y + row) * tex_w + origin.x) * 4U;
                    const std::size_t src_off =
                        static_cast<std::size_t>(row) * msdf.width * 4U;
                    std::memcpy(atlas_data + dst_off,
                                msdf.rgba.data() + src_off,
                                static_cast<std::size_t>(msdf.width) * 4U);
                }

                character ch{
                    vec2(static_cast<float>(msdf.width) * scale_to_metric,
                         static_cast<float>(msdf.height) * scale_to_metric),
                    vec2(msdf.bearing_x * scale_to_metric,
                         msdf.bearing_y * scale_to_metric),
                    vec2(static_cast<float>(origin.x), static_cast<float>(origin.y)),
                    advance,
                    false,
                    vec2(static_cast<float>(msdf.width), static_cast<float>(msdf.height)),
                };
                _characters.emplace(codepoint, ch);
                _dynamic->mark_dirty_rows(origin.y, msdf.height);
                return true;
            }

            // Whitespace / empty outline glyph (e.g. ' ', '\t', NBSP)
            character empty_ch{
                vec2(0.0f, 0.0f),
                vec2(0.0f, 0.0f),
                vec2(0.0f, 0.0f),
                advance,
                false,
                vec2(0.0f, 0.0f),
            };
            _characters.emplace(codepoint, empty_ch);
            return false;
        }

        // Non-MSDF path (color emoji / bitmap-only fonts)
        FT_Set_Pixel_Sizes(face, 0, LOADED_HEIGHT);
        const FT_Int32 flags = FT_LOAD_RENDER | (_is_color_font ? FT_LOAD_COLOR : 0);
        if (FT_Load_Glyph(face, gindex, flags) != 0)
        {
            _dynamic->missing_codepoints.insert(codepoint);
            return false;
        }

        const FT_Bitmap* bmp = &face->glyph->bitmap;
        detail::FontAtlasPacker::Origin origin{};
        try
        {
            origin = _dynamic->packer->place(bmp->width, bmp->rows);
        }
        catch (const std::length_error&)
        {
            _dynamic->missing_codepoints.insert(codepoint);
            return false;
        }

        const unsigned int tex_w = _dynamic->atlas_width;
        const unsigned int comps = _dynamic->components;
        if (bmp->width > 0 && bmp->rows > 0)
        {
            if (_is_color_font && bmp->pixel_mode == FT_PIXEL_MODE_BGRA)
            {
                for (unsigned int row = 0; row < bmp->rows; ++row)
                {
                    const std::size_t y = static_cast<std::size_t>(origin.y + row);
                    for (unsigned int col = 0; col < bmp->width; ++col)
                    {
                        const std::size_t x = static_cast<std::size_t>(origin.x + col);
                        const std::size_t dst = (y * tex_w + x) * 4U;
                        const std::size_t src =
                            static_cast<std::size_t>(row) * static_cast<std::size_t>(bmp->pitch) +
                            static_cast<std::size_t>(col) * 4U;
                        atlas_data[dst + 0] = bmp->buffer[src + 2];
                        atlas_data[dst + 1] = bmp->buffer[src + 1];
                        atlas_data[dst + 2] = bmp->buffer[src + 0];
                        atlas_data[dst + 3] = bmp->buffer[src + 3];
                    }
                }
            }
            else if (comps == 4U)
            {
                for (unsigned int row = 0; row < bmp->rows; ++row)
                {
                    const std::size_t y = static_cast<std::size_t>(origin.y + row);
                    for (unsigned int col = 0; col < bmp->width; ++col)
                    {
                        const std::size_t x = static_cast<std::size_t>(origin.x + col);
                        const unsigned char p = bmp->buffer[row * bmp->pitch + col];
                        const std::size_t dst = (y * tex_w + x) * 4U;
                        atlas_data[dst + 0] = p;
                        atlas_data[dst + 1] = p;
                        atlas_data[dst + 2] = p;
                        atlas_data[dst + 3] = p;
                    }
                }
            }
            else
            {
                for (unsigned int row = 0; row < bmp->rows; ++row)
                {
                    const std::size_t y = static_cast<std::size_t>(origin.y + row);
                    for (unsigned int col = 0; col < bmp->width; ++col)
                    {
                        const std::size_t x = static_cast<std::size_t>(origin.x + col);
                        atlas_data[y * tex_w + x] =
                            bmp->buffer[row * bmp->pitch + col];
                    }
                }
            }
            _dynamic->mark_dirty_rows(origin.y, bmp->rows);
        }

        character ch{
            vec2(static_cast<float>(bmp->width), static_cast<float>(bmp->rows)),
            vec2(static_cast<float>(face->glyph->bitmap_left),
                 static_cast<float>(face->glyph->bitmap_top)),
            vec2(static_cast<float>(origin.x), static_cast<float>(origin.y)),
            static_cast<int>(face->glyph->advance.x >> 6),
            (bmp->pixel_mode >= FT_PIXEL_MODE_LCD),
            vec2(static_cast<float>(bmp->width), static_cast<float>(bmp->rows)),
        };
        _characters.emplace(codepoint, ch);
        return bmp->width > 0 && bmp->rows > 0;
    }

    bool Font::ensure_glyphs(const std::u32string& text) const
    {
        if (!_dynamic)
            return false;
        bool updated = false;
        for (const char32_t cp : text)
        {
            if (cp == '\n' || cp == '\r')
                continue;
            if (ensure_glyph(cp))
                updated = true;
        }
        return updated;
    }

    std::u32string Font::fit_substring(std::u32string text, int width, int font_size) const
    {
        ensure_glyphs(text);
        std::u32string _ret = U"";
        int index = fit_one_substring(text, width, font_size);

        if (index < static_cast<int>(text.size()))
        {
            _ret = text.substr(0, index);

            int start = 0;
            int text_len = static_cast<int>(text.size() - 1);
            while (index <= text_len)
            {
                start = index;
                index += fit_one_substring(text.substr(index), width, font_size);
                std::u32string line = text.substr(start, index - start);
                if (!line.empty() && line[0] == ' ')
                {
                    line = line.substr(1, line.size() - 1);
                }
                if (!_ret.empty() && _ret[_ret.size() - 1] == '\n')
                {
                    _ret += line;
                }
                else
                {
                    _ret += U"\n" + line;
                }
            }
        }
        else
        {
            _ret = text;
        }

        return _ret;
    }

    vec2 Font::measure_dimensions(std::u32string text, int font_size) const
    {
        ensure_glyphs(text);
        float x = 0;
        float y = 0;
        float width = 0;
        float height = 0;

        float scale = (float)font_size / LOADED_HEIGHT;

        for (auto& token : text)
        {
            character ch = detail::lookup_glyph(_characters, token);

            if (token == '\n')
            {
                if (x > width)
                {
                    width = x;
                }

                y += _line_height * scale;
                x = 0;

                continue;
            }

            x += ch.advance * scale;
        }
        if (x > width)
        {
            width = x;
        }

        height = y + _line_height * scale;

        return gcanvas::vec2(width, height);
    }

    std::string Font::UnicodeToUTF8(unsigned int unicode)
    {
        std::string out;

        if (unicode <= 0x7f)
            out.append(1, static_cast<char>(unicode));
        else if (unicode <= 0x7ff)
        {
            out.append(1, static_cast<char>(0xc0 | ((unicode >> 6) & 0x1f)));
            out.append(1, static_cast<char>(0x80 | (unicode & 0x3f)));
        }
        else if (unicode <= 0xffff)
        {
            out.append(1, static_cast<char>(0xe0 | ((unicode >> 12) & 0x0f)));
            out.append(1, static_cast<char>(0x80 | ((unicode >> 6) & 0x3f)));
            out.append(1, static_cast<char>(0x80 | (unicode & 0x3f)));
        }
        else
        {
            out.append(1, static_cast<char>(0xf0 | ((unicode >> 18) & 0x07)));
            out.append(1, static_cast<char>(0x80 | ((unicode >> 12) & 0x3f)));
            out.append(1, static_cast<char>(0x80 | ((unicode >> 6) & 0x3f)));
            out.append(1, static_cast<char>(0x80 | (unicode & 0x3f)));
        }
        return out;
    }

    void Font::load_from_file(std::string file_path)
    {
        std::ifstream file(file_path, std::ios::binary | std::ios::ate);
        if (!file)
        {
            throw std::runtime_error("Font not found: " + file_path);
        }
        const auto file_size = static_cast<std::size_t>(file.tellg());
        if (file_size == 0)
        {
            throw std::runtime_error("Font file is empty: " + file_path);
        }
        std::vector<unsigned char> file_buffer(file_size);
        file.seekg(0);
        if (!file.read(reinterpret_cast<char*>(file_buffer.data()),
                       static_cast<std::streamsize>(file_size)))
        {
            throw std::runtime_error("Could not read font: " + file_path);
        }
        load_from_memory(file_buffer.data(), file_buffer.size());
    }

    void Font::load_from_memory(const unsigned char* data, size_t size)
    {
        if (_owner != nullptr)
            throw std::logic_error("Cannot reload a Context-owned font");

        if (data == nullptr || size == 0)
        {
            throw std::invalid_argument("Font memory must not be empty");
        }

        auto dyn = std::make_unique<DynamicState>();
        dyn->font_bytes.assign(data, data + size);

        FT_Error ft_error = FT_Init_FreeType(&dyn->ft_library);
        if (ft_error)
        {
            throw std::runtime_error("FreeType initialization failed");
        }

        ft_error = FT_New_Memory_Face(dyn->ft_library, dyn->font_bytes.data(),
                                      static_cast<FT_Long>(dyn->font_bytes.size()), 0,
                                      &dyn->ft_face);
        if (ft_error)
        {
            throw std::runtime_error(ft_error == FT_Err_Unknown_File_Format
                                         ? "Unsupported font format"
                                         : "Could not create a FreeType font face");
        }

        FT_Face face = dyn->ft_face;
        const char* postscript_name = FT_Get_Postscript_Name(face);
        std::string name = postscript_name ? postscript_name : "";

        FT_Set_Pixel_Sizes(face, 0, LOADED_HEIGHT);
        const float line_height = static_cast<float>(face->size->metrics.height >> 6);
        const float ascent = static_cast<float>(face->size->metrics.ascender >> 6);
        const float descent = static_cast<float>(face->size->metrics.descender >> 6);

        const bool is_color_font = FT_HAS_COLOR(face) != 0;
        const bool use_msdf = !is_color_font && (FT_IS_SCALABLE(face) != 0);

        dyn->use_msdf = use_msdf;
        dyn->components = (use_msdf || is_color_font) ? 4U : 1U;
        // Dynamic on-demand atlas: 2048x2048 for large Unicode/CJK/color fonts
        // (~3,000+ MSDF glyphs), 1024x1024 for compact Latin/icon fonts (~750 glyphs).
        const unsigned int atlas_side =
            (face->num_glyphs > 600 || is_color_font) ? 2048U : 1024U;
        dyn->atlas_width = atlas_side;
        dyn->atlas_height = atlas_side;
        dyn->packer = std::make_unique<detail::FontAtlasPacker>(atlas_side, atlas_side);
        const std::size_t atlas_bytes =
            static_cast<std::size_t>(atlas_side) * atlas_side * dyn->components;
        std::vector<unsigned char> empty_atlas(atlas_bytes, 0);
        auto atlas = create_atlas(static_cast<int>(atlas_side),
                                  static_cast<int>(atlas_side),
                                  static_cast<int>(dyn->components),
                                  empty_atlas.data());
        empty_atlas.clear();
        empty_atlas.shrink_to_fit();

        _name.swap(name);
        _characters.clear();
        _line_height = line_height;
        _ascent = ascent;
        _descent = descent;
        _is_color_font = is_color_font;
        _is_msdf = use_msdf;
        _msdf_px_range = use_msdf ? kMsdfPxRange : 0.0f;
        _texture_atlas = std::move(atlas);
        _dynamic = std::move(dyn);

        // Realize only .notdef during font load; printable ASCII and all other
        // Unicode glyphs are generated lazily on first measurement or draw call.
        // Leave dirty rows intact so backend upload() can transfer only populated rows.
        (void)ensure_glyph(0);
    }

    void Font::release_atlas_pixels() noexcept
    {
        if (_texture_atlas != nullptr && _dynamic == nullptr)
            _texture_atlas->release_cpu_pixels();
    }

    int Font::fit_one_substring(std::u32string text, int width, int font_size) const
    {
        ensure_glyphs(text);
        int character_index = 0;
        int last_word_index = 0;
        float x = 0;
        float y = 0;

        float scale = (float)font_size / LOADED_HEIGHT;

        for (auto& token : text)
        {
            character ch = detail::lookup_glyph(_characters, token);

            if (token == '\n')
            {
                y += _line_height * scale;
                x = 0;

                return character_index + 1;
            }

            x += ch.advance * scale;

            if (token == ' ')
            {
                if ((width - x) < 0)
                {
                    return last_word_index;
                }
                else
                {
                    last_word_index = character_index;
                }
            }
            ++character_index;
        }

        return character_index;
    }

} // namespace gcanvas
