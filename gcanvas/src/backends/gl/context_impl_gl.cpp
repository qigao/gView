#include "context_impl_gl.hpp"
#include "../../frontend/draw_list_builder.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string_view>

#include "font_impl_gl.hpp"
#include "../../path_tessellator.hpp"
#include "../../resources.hpp"
#include "../../layer_region_plan.hpp"
#include "../../utf8.hpp"
#include "../../text_glyph_layout.hpp"
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
#include "../../shader_builtins.hpp"
#include "../../gaussian_kernel.hpp"
#include "../../layer_filter_contract.hpp"
#endif


namespace gcanvas
{
namespace GCANVAS_GL_PROFILE_NAMESPACE
{
    namespace
    {
        constexpr GLuint clip_stencil_bit =
            rhi::resolveStencilConfig(rhi::StencilPreset::TestClipBit, true).reference;
        constexpr float analytic_ellipse_fill_effect = 5.0f;
        constexpr float analytic_ellipse_stroke_effect = 6.0f;
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        constexpr GLuint renderer_uniform_binding = shader::kRendererImageBlockBinding;
#else
        constexpr GLuint renderer_uniform_binding = 0U;
#endif

        GLuint compile_shader_stage(GLenum stage, std::string_view source,
                                    const char* stage_name)
        {
            if (source.empty() ||
                source.size() > static_cast<std::size_t>(std::numeric_limits<GLint>::max()))
                throw std::invalid_argument("OpenGL shader source length is invalid");
            const GLuint shader = glCreateShader(stage);
            if (shader == 0)
                throw std::runtime_error("OpenGL shader allocation failed");
            const char* data = source.data();
            const GLint length = static_cast<GLint>(source.size());
            glShaderSource(shader, 1, &data, &length);
            glCompileShader(shader);
            GLint success = GL_FALSE;
            glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
            if (success == GL_FALSE)
            {
                char log[512]{};
                glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
                glDeleteShader(shader);
                throw std::runtime_error(std::string("OpenGL ") + stage_name +
                                         " shader compilation failed: " + log);
            }
            return shader;
        }

        GLuint link_shader_program(std::string_view vertex_source,
                                   std::string_view fragment_source)
        {
            const GLuint vertex =
                compile_shader_stage(GL_VERTEX_SHADER, vertex_source, "vertex");
            GLuint fragment = 0;
            GLuint program = 0;
            try
            {
                fragment =
                    compile_shader_stage(GL_FRAGMENT_SHADER, fragment_source, "fragment");
                program = glCreateProgram();
                if (program == 0)
                    throw std::runtime_error("OpenGL program allocation failed");
                glAttachShader(program, vertex);
                glAttachShader(program, fragment);
                glLinkProgram(program);
                GLint success = GL_FALSE;
                glGetProgramiv(program, GL_LINK_STATUS, &success);
                if (success == GL_FALSE)
                {
                    char log[512]{};
                    glGetProgramInfoLog(program, sizeof(log), nullptr, log);
                    throw std::runtime_error(std::string("OpenGL shader link failed: ") + log);
                }
                glDetachShader(program, vertex);
                glDetachShader(program, fragment);
            }
            catch (...)
            {
                if (program != 0)
                    glDeleteProgram(program);
                if (fragment != 0)
                    glDeleteShader(fragment);
                glDeleteShader(vertex);
                throw;
            }
            glDeleteShader(fragment);
            glDeleteShader(vertex);
            return program;
        }

        GLuint bind_uniform_block(GLuint program, const char* name, GLuint binding)
        {
            const GLuint index = glGetUniformBlockIndex(program, name);
            if (index == GL_INVALID_INDEX)
                throw std::runtime_error(std::string("OpenGL uniform block is unavailable: ") +
                                         name);
            glUniformBlockBinding(program, index, binding);
            return index;
        }

        void validate_shader_program(GLuint program)
        {
            glValidateProgram(program);
            GLint success = GL_FALSE;
            glGetProgramiv(program, GL_VALIDATE_STATUS, &success);
            if (success == GL_FALSE)
            {
                char log[512]{};
                glGetProgramInfoLog(program, sizeof(log), nullptr, log);
                throw std::runtime_error(std::string("OpenGL shader validation failed: ") + log);
            }
        }

#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        bool same_image_program(const Shader& left, const Shader& right)
        {
            if (left.asset().identity() != right.asset().identity() ||
                left.payload() != right.payload() ||
                left.layout_fingerprint() != right.layout_fingerprint())
                return false;
            const auto& a = left.plan();
            const auto& b = right.plan();
            if (a.target != b.target || a.entry != b.entry || a.block.name != b.block.name ||
                a.block.size != b.block.size || a.block.binding != b.block.binding ||
                a.block.field_count != b.block.field_count ||
                a.texture.combined_name != b.texture.combined_name ||
                a.texture.texture_unit != b.texture.texture_unit)
                return false;
            for (std::size_t index = 0; index < a.block.field_count; ++index)
            {
                const auto& x = a.block.fields[index];
                const auto& y = b.block.fields[index];
                if (x.id != y.id || x.offset != y.offset || x.matrix_stride != y.matrix_stride ||
                    x.matrix_major != y.matrix_major ||
                    x.matrix_transposed != y.matrix_transposed)
                    return false;
            }
            const auto& schema_a = left.asset().model().schema;
            const auto& schema_b = right.asset().model().schema;
            if (schema_a.id != schema_b.id || schema_a.field_count != schema_b.field_count)
                return false;
            for (std::size_t index = 0; index < schema_a.field_count; ++index)
            {
                const auto& x = schema_a.fields[index];
                const auto& y = schema_b.fields[index];
                if (x.id != y.id || x.name != y.name || x.type != y.type)
                    return false;
            }
            return true;
        }
#endif

        template <typename Vector>
        void reserve_geometric(Vector& values, std::size_t required_capacity,
                               std::size_t maximum_capacity)
        {
            if (required_capacity <= values.capacity())
                return;
            const std::size_t growth = values.capacity() / 2U;
            const std::size_t geometric_capacity =
                values.capacity() > maximum_capacity - (std::max)(growth, std::size_t{1U})
                    ? maximum_capacity
                    : values.capacity() + (std::max)(growth, std::size_t{1U});
            values.reserve((std::min)(maximum_capacity,
                                      (std::max)(required_capacity, geometric_capacity)));
        }

        vec2 inset_uv_delta(const vec2& top_left, const vec2& top_right,
                            const vec2& bottom_left, int canvas_width, int canvas_height,
                            float device_offset_x, float device_offset_y,
                            const vec2& uv_minimum, const vec2& uv_maximum)
        {
            const vec2 edge_x = top_right - top_left;
            const vec2 edge_y = bottom_left - top_left;
            const float delta_x = device_offset_x * 2.0f / static_cast<float>(canvas_width);
            const float delta_y = device_offset_y * 2.0f / static_cast<float>(canvas_height);
            const float determinant = edge_x.get_x() * edge_y.get_y() -
                                      edge_x.get_y() * edge_y.get_x();
            if (!std::isfinite(determinant) || std::fabs(determinant) <= 1.0e-8f)
                throw std::invalid_argument("OpenGL inset alpha transform is singular");
            const float local_x =
                (delta_x * edge_y.get_y() - delta_y * edge_y.get_x()) / determinant;
            const float local_y =
                (edge_x.get_x() * delta_y - edge_x.get_y() * delta_x) / determinant;
            return vec2(local_x * (uv_maximum.get_x() - uv_minimum.get_x()),
                        local_y * (uv_maximum.get_y() - uv_minimum.get_y()));
        }

        ContextImplGl::uniform_rect path_uniform(
            const detail::MeshQuad& quad, int width, int height, color value,
            int sampler_index = -1, detail::MeshPoint uv_min = {0.0f, 0.0f},
            detail::MeshPoint uv_max = {1.0f, 1.0f})
        {
            if (width <= 0 || height <= 0)
                throw std::logic_error("OpenGL path draw requires a non-empty canvas");
            ContextImplGl::uniform_rect result{};
            result.color = value;
            for (std::size_t index = 0; index < quad.vertices.size(); ++index)
            {
                result.vertices[index] =
                    vec2(quad.vertices[index].x / static_cast<float>(width),
                         quad.vertices[index].y / static_cast<float>(height)) *
                        2.0f -
                    vec2(1.0f);
            }
            result.sampler_index = static_cast<float>(sampler_index);
            result.use_tint = sampler_index >= 0 ? 2.0f : 0.0f;
            result.resolution = vec2(static_cast<float>(width), static_cast<float>(height));
            result.uvs[0] = vec2(uv_min.x, uv_min.y);
            result.uvs[1] = vec2(uv_max.x, uv_max.y);
            return result;
        }

        void shift_uniform_vertices(ContextImplGl::uniform_rect& value, float x, float y)
        {
            for (vec2& vertex : value.vertices)
            {
                vertex.x() += x;
                vertex.y() += y;
            }
        }

        ContextImplGl::uniform_rect mask_triangle_uniform(
            const vec2& origin, const vec2& second, const vec2& third,
            const Transform& transform, int width, int height)
        {
            detail::MeshQuad quad{};
            const vec2 vertices[] = {origin, second, third, third};
            for (std::size_t index = 0; index < quad.vertices.size(); ++index)
            {
                transform.map(vertices[index].get_x(), vertices[index].get_y(),
                              quad.vertices[index].x, quad.vertices[index].y);
                if (!std::isfinite(quad.vertices[index].x) ||
                    !std::isfinite(quad.vertices[index].y))
                    throw std::invalid_argument("OpenGL convex mask transform overflow");
            }
            return path_uniform(quad, width, height, color(255, 255, 255, 255));
        }

        void upload_uniform_range(ContextImplGl& context, int first, int count)
        {
            glBindBuffer(GL_UNIFORM_BUFFER, context.storageBuffer);
            glBufferSubData(
                GL_UNIFORM_BUFFER, 0,
                static_cast<GLsizei>(count * sizeof(ContextImplGl::uniform_rect)),
                &context.storage[static_cast<std::size_t>(first)]);
        }

        void draw_uploaded_uniform_range(ContextImplGl& context, int first, int count)
        {
            glUniform1i(context.instance_offset_location, first);
            glBindVertexArray(context.vertex_array_object);
            glDrawElementsInstanced(GL_TRIANGLES,
                                    static_cast<GLsizei>(context.rect_indices.size()),
                                    GL_UNSIGNED_INT, nullptr, count);
        }

        void draw_uniform_range(ContextImplGl& context, int first, int count)
        {
            if (count <= 0)
                return;
            frontend::emit_instances(first, count, context.MAX_UNIFORM_RECT_PER_BLOCK_COUNT,
                [&](const rhi::DrawBatch& batch)
                {
                    upload_uniform_range(context, batch.first_instance, batch.instance_count);
                    draw_uploaded_uniform_range(context, 0, batch.instance_count);
                });
        }

        void submit_path(ContextImplGl& context, const frontend::PathDraw& path, bool clipped,
                         int uploaded_first = -1)
        {
            glEnable(GL_STENCIL_TEST);
            const auto action = [](rhi::StencilAction value) -> GLenum {
                switch (value)
                {
                case rhi::StencilAction::Replace: return GL_REPLACE;
                case rhi::StencilAction::Zero: return GL_ZERO;
                case rhi::StencilAction::Invert: return GL_INVERT;
                default: return GL_KEEP;
                }
            };
            const auto submit = [&](const rhi::DrawBatch& batch)
            {
                const auto key = rhi::PipelineKey::unpack(batch.pipeline);
                const auto state = rhi::resolveStencilConfig(key.stencil_preset, key.clip_active);
                const auto color = state.color_write_enable ? GL_TRUE : GL_FALSE;
                glColorMask(color, color, color, color);
                glStencilMask(state.write_mask);
                const auto compare = state.compare_op == rhi::CompareOp::Equal ? GL_EQUAL
                    : state.compare_op == rhi::CompareOp::NotEqual ? GL_NOTEQUAL : GL_ALWAYS;
                glStencilFunc(compare, state.reference, state.compare_mask);
                glStencilOp(action(state.fail_op), GL_KEEP, action(state.pass_op));
                if (uploaded_first >= 0)
                    draw_uploaded_uniform_range(context, static_cast<int>(batch.first_instance) - uploaded_first,
                                                batch.instance_count);
                else
                    draw_uniform_range(context, batch.first_instance, batch.instance_count);
            };
            frontend::emit_path(path, frontend::SampleStorage::Expanded, clipped,
                                [](std::uint32_t) { return frontend::SampleOffset{}; }, submit);
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
            if (clipped)
            {
                glStencilMask(0);
                glStencilFunc(GL_EQUAL, static_cast<GLint>(clip_stencil_bit), clip_stencil_bit);
                glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
            }
            else
            {
                glStencilMask(0xff);
                glDisable(GL_STENCIL_TEST);
            }
        }
    }

    /* ------------------------ DOWNCAST ------------------------ */

    static inline ContextImplGl* getImpl(Context* ptr)
    {
        return (ContextImplGl*)ptr;
    }
    static inline const ContextImplGl* getImpl(const Context* ptr)
    {
        return (const ContextImplGl*)ptr;
    }

    /* ------------------------ PUBLIC IMPLEMENTATION ------------------------ */

    void ContextImplGl::stroke_rect(float x, float y, float width, float height)
    {
        stroke_rounded_rect(x, y, width, height, 0.0f, 0.0f, 0.0f, 0.0f);
    }

    void ContextImplGl::stroke_rounded_rect(float x, float y, float width, float height,
                                      float border_radius)
    {
        stroke_rounded_rect(x, y, width, height, border_radius, border_radius, border_radius,
                            border_radius);
    }

    void ContextImplGl::stroke_rounded_rect(float x, float y, float width, float height, float radius_nw,
                                      float radius_ne, float radius_se, float radius_sw)
    {
        ContextImplGl* impl = getImpl(this);
        
        float lw = _line_width * impl->_metrics.scale_x * impl->_metrics.dpi_scale;

        const auto quad = make_rect_quad(x, y, width, height);

        float nwf = radius_nw  * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float nef = radius_ne  * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float sef = radius_se  * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float swf = radius_sw  * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);

        impl->storage.push_back({
            _stroke_color,                                                          // color
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {nef, sef, nwf, swf},                                                   // border_radius
            -1,                                                                     // sampler_index
            0,                                                                      // use_tint
            quad.resolution,                                                    // resolution
            {vec2(0), vec2(1)},                                                     // uvs
            {lw, lw, lw, lw},                                                       // line_width
            0,                                                                      // shadow_size
            {0, 0, 0},                                                              // is_msdf
        });
        impl->queue_color_call();
    }

    void ContextImplGl::stroke_circle(float x, float y, float radius)
    {
        ContextImplGl* impl = getImpl(this);

        float lw = _line_width * impl->_metrics.scale_x * impl->_metrics.dpi_scale;

        const auto quad = make_ellipse_quad(x, y, radius, radius);
        const float width = quad.resolution.get_x();
        const float radf = width * 0.5f;

        impl->storage.push_back({
            _stroke_color,                                                          // color
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {radf, radf, radf, radf},                                               // border_radius
            -1,                                                                     // sampler_index
            0,                                                                      // use_tint
            vec2(width, width),                                                     // resolution
            {vec2(0), vec2(1)},                                                     // uvs
            {lw, lw, lw, lw},                                                       // line_width
            0,                                                                      // shadow_size
            {0, 0, 0},                                                              // is_msdf
        });
        impl->queue_color_call();
    }


    void ContextImplGl::stroke_ellipse(float x, float y, float radius_x, float radius_y)
    {
        ContextImplGl* impl = getImpl(this);
        const float line_width = _line_width * (std::max)(
            _metrics.scale_x * _metrics.dpi_scale, _metrics.scale_y * _metrics.dpi_scale);
        const auto quad = make_ellipse_quad(x, y, radius_x, radius_y);
        impl->storage.push_back({
            _stroke_color,
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {0, 0, 0, 0}, -1, 0, quad.resolution, {vec2(0), vec2(1)},
            {line_width, line_width, line_width, line_width}, 0,
            {0, 0, analytic_ellipse_stroke_effect},
        });
        impl->queue_color_call();
    }

    void ContextImplGl::fill_rect(float x, float y, float width, float height)
    {
        fill_rounded_rect(x, y, width, height, 0.0f, 0.0f, 0.0f, 0.0f);
    }

    void ContextImplGl::fill_rounded_rect(float x, float y, float width, float height,
                                    float border_radius)
    {
        fill_rounded_rect(x, y, width, height, border_radius, border_radius, border_radius,
                          border_radius);
    }

    void ContextImplGl::fill_rounded_rect(float x, float y, float width, float height, float radius_nw,
                                    float radius_ne, float radius_se, float radius_sw)
    {
        ContextImplGl* impl = getImpl(this);

        const auto quad = make_rect_quad(x, y, width, height);

        float nwf = radius_nw * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float nef = radius_ne * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float sef = radius_se * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float swf = radius_sw * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);

        impl->storage.push_back({
            _fill_color,                                                            // color
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {nef, sef, nwf, swf},                                                   // border_radius
            -1,                                                                     // sampler_index
            0,                                                                      // use_tint
            quad.resolution,                                                    // resolution
            {vec2(0), vec2(1)},                                                     // uvs
            {0, 0, 0, 0},                                                           // line_width
            0,                                                                      // shadow_size
            {0, 0, 0},                                                              // is_msdf
        });
        impl->queue_color_call();
    }

    void ContextImplGl::fill_circle(float x, float y, float radius)
    {
        ContextImplGl* impl = getImpl(this);

        const auto quad = make_ellipse_quad(x, y, radius, radius);
        const float width = quad.resolution.get_x();
        const float radf = width * 0.5f;

        impl->storage.push_back({
            _fill_color,                                                            // color
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {radf, radf, radf, radf},                                               // border_radius
            -1,                                                                     // sampler_index
            0,                                                                      // use_tint
            vec2(width, width),                                                     // resolution
            {vec2(0), vec2(1)},                                                     // uvs
            {0, 0, 0, 0},                                                           // line_width
            0,                                                                      // shadow_size
            {0, 0, 0},                                                              // is_msdf
        });
        impl->queue_color_call();
    }

    
    void ContextImplGl::fill_ellipse(float x, float y, float radius_x, float radius_y)
    {
        ContextImplGl* impl = getImpl(this);
        const auto quad = make_ellipse_quad(x, y, radius_x, radius_y);
        impl->storage.push_back({
            _fill_color,
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {0, 0, 0, 0}, -1, 0, quad.resolution, {vec2(0), vec2(1)},
            {0, 0, 0, 0}, 0, {0, 0, analytic_ellipse_fill_effect},
        });
        impl->queue_color_call();
    }

    void ContextImplGl::draw_text(float x, float y, std::string text)
    {
        std::u32string unicode_codepoints = detail::decode_utf8(text);
        draw_text(x, y, unicode_codepoints, Transform{});
    }

    void ContextImplGl::draw_text(float x, float y, std::string text,
                                      const Transform& transform)
    {
        std::u32string unicode_codepoints = detail::decode_utf8(text);
        draw_text(x, y, unicode_codepoints, transform);
    }

    void ContextImplGl::draw_text(float x, float y, std::u32string text)
    {
        draw_text(x, y, text, Transform{});
    }

    void ContextImplGl::draw_text(float x, float y, std::u32string text,
                                      const Transform& transform)
    {
        draw_text_impl(x, y, text, transform, false, nullptr);
    }

    void ContextImplGl::draw_text_alpha_mask(float x, float y, std::u32string text,
                                                 float erosion_radius,
                                                 const Transform& transform)
    {
        draw_text_impl(x, y, text, transform, true, nullptr, erosion_radius);
    }

    void ContextImplGl::draw_text_inset_alpha_mask(float x, float y,
                                                        std::u32string text,
                                                        float sample_offset_x,
                                                        float sample_offset_y,
                                                        float dilation_radius,
                                                        const Transform& transform)
    {
        const vec2 offset(sample_offset_x, sample_offset_y);
        draw_text_impl(x, y, text, transform, true, &offset, dilation_radius);
    }

    void ContextImplGl::draw_text_impl(float x, float y, const std::u32string& text,
                                           const Transform& transform, bool alpha_mask,
                                           const vec2* inset_sample_offset,
                                           float morphology_radius)
    {
        ContextImplGl* impl = getImpl(this);
        if (!std::isfinite(x) || !std::isfinite(y))
            throw std::invalid_argument("gCanvas affine text position must be finite");
        validate_transform(transform);

        if (_font == nullptr) {
            std::cerr << "Error: No font loaded!" << std::endl;
            return;
        }

        _font->ensure_glyphs(text);
        static_cast<FontImplGl*>(_font)->sync_atlas();

        auto* img = static_cast<ImageImplGl*>(&_font->get_image());
        const int sampler_index = frame_sampler(*img);
        const float msdf_px_range = _font->msdf_px_range();
        detail::visit_glyph_placements(
            _font->get_characters(), _font->get_line_height(), _font_size, x, y, text,
            [&](const character& ch, float xpos, float ypos, float width, float height)
        {
            const ImageQuad quad = make_image_quad(xpos, ypos, width, height, transform);

            const float uv_w = ch.atlas_size.get_x() > 0.0f ? ch.atlas_size.get_x() : ch.size.get_x();
            const float uv_h = ch.atlas_size.get_y() > 0.0f ? ch.atlas_size.get_y() : ch.size.get_y();
            float originx = ch.origin.get_x() / img->get_width();
            float originy = ch.origin.get_y() / img->get_height();
            float cropx = originx + uv_w / img->get_width();
            float cropy = originy + uv_h / img->get_height();
            const vec2 uv_minimum(originx, originy);
            const vec2 uv_maximum(cropx, cropy);
            vec2 inset_delta{};
            if (inset_sample_offset != nullptr)
            {
                inset_delta = inset_uv_delta(
                    quad.top_left, quad.top_right, quad.bottom_left, _width, _height,
                    inset_sample_offset->get_x() * impl->_metrics.scale_x *
                        impl->_metrics.dpi_scale,
                    inset_sample_offset->get_y() * impl->_metrics.scale_y *
                        impl->_metrics.dpi_scale,
                    uv_minimum, uv_maximum);
            }
            vec2 morphology_x{};
            vec2 morphology_y{};
            if (morphology_radius > 0.0f)
            {
                const float metric_x = impl->_metrics.scale_x * impl->_metrics.dpi_scale;
                const float metric_y = impl->_metrics.scale_y * impl->_metrics.dpi_scale;
                morphology_x = inset_uv_delta(
                    quad.top_left, quad.top_right, quad.bottom_left, _width, _height,
                    morphology_radius * metric_x * 0.5f, 0.0f, uv_minimum, uv_maximum);
                morphology_y = inset_uv_delta(
                    quad.top_left, quad.top_right, quad.bottom_left, _width, _height,
                    0.0f, morphology_radius * metric_y * 0.5f, uv_minimum, uv_maximum);
            }
  
            impl->storage.push_back({
                _fill_color,                                                            // color
                {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},    // vertices
                {morphology_x.get_x(), morphology_x.get_y(),
                 morphology_y.get_x(), morphology_y.get_y()}, // morphology basis
                (float)sampler_index,                   // sampler_index
                alpha_mask ? 3.0f : (ch.has_color ? 2.0f : 1.0f), // source or alpha mask
                vec2(width, height),                          // resolution
                {uv_minimum, uv_maximum},                     // uvs
                {inset_delta.get_x(), inset_delta.get_y(), 0, 0}, // inset sample
                0,                                            // shadow_size
                {ch.has_color ? 0.0f : msdf_px_range, 0.0f,
                 inset_sample_offset != nullptr ? 3.0f
                                                : (morphology_radius > 0.0f ? 4.0f : 0.0f)},
            });
            impl->queue_color_call();
        });
    }


    void ContextImplGl::draw_image(float x, float y, float width, float height, Image& image,
                                       bool tint)
    {
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        queue_default_image(x, y, width, height, image, 0.0f, 0.0f,
                            static_cast<float>(image.get_width()),
                            static_cast<float>(image.get_height()), {}, tint);
#else
        draw_rounded_image(x, y, width, height, image, 0, 0, 0, 0, tint);
#endif
    }

    void ContextImplGl::draw_image(float x, float y, float width, float height, Image& image,
                                       const Transform& transform, bool tint)
    {
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        queue_default_image(x, y, width, height, image, 0.0f, 0.0f,
                            static_cast<float>(image.get_width()),
                            static_cast<float>(image.get_height()), transform, tint);
#else
        ContextImplGl* impl = getImpl(this);
        validate_resource(image);
        const ImageQuad quad = make_image_quad(x, y, width, height, transform);
        if (width == 0.0f || height == 0.0f)
            return;
        auto* img = static_cast<ImageImplGl*>(&image);
        const int sampler_index = frame_sampler(*img);

        impl->storage.push_back({
            _fill_color,
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {0, 0, 0, 0},
            static_cast<float>(sampler_index),
            static_cast<float>(tint),
            quad.resolution,
            {vec2(0), vec2(1)},
            {0, 0, 0, 0},
            0,
            {0, 0, 0},
        });
        impl->queue_color_call();
#endif
    }

#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
    void ContextImplGl::initialize_image_materials()
    {
        static_assert(sizeof(uniform_rect) == shader::kRendererImageBlockBytes,
                      "renderer image record must match the generated vertex shader");
        const std::size_t draw_limit = _resource_limits.max_material_draws;
        if (draw_limit == 0 ||
            draw_limit > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
            draw_limit > std::numeric_limits<std::size_t>::max() / kMaxMaterialParameterBytes)
            throw std::invalid_argument("OpenGL material draw limit is invalid");
        const shader::Target target = _backend == Backend::OpenGLES
            ? shader::Target::OpenGLES300 : shader::Target::OpenGL410;
        shader_resources = std::make_unique<shader::RuntimeResources>(
            *this, target, _resource_limits);
        image_programs.reserve(_resource_limits.max_shaders);
        shader_program_bindings.reserve(_resource_limits.max_shaders);

        glGenBuffers(1, &image_renderer_buffer);
        glGenBuffers(1, &image_material_buffer);
        if (image_renderer_buffer == 0 || image_material_buffer == 0)
            throw std::runtime_error("OpenGL material uniform buffer allocation failed");
        glBindBuffer(GL_UNIFORM_BUFFER, image_renderer_buffer);
        glBufferData(GL_UNIFORM_BUFFER, sizeof(uniform_rect), nullptr, GL_DYNAMIC_DRAW);
        glBindBuffer(GL_UNIFORM_BUFFER, image_material_buffer);
        glBufferData(GL_UNIFORM_BUFFER, kMaxMaterialParameterBytes, nullptr, GL_DYNAMIC_DRAW);
        glBindBuffer(GL_UNIFORM_BUFFER, 0);

        Shader& default_shader = create_shader(shader::default_image_asset());
        default_image_material = &create_material(default_shader);
    }

    Shader& ContextImplGl::create_shader(const ShaderAsset& asset)
    {
        shader_resources->require_owner_thread();
        if (_host.make_current != nullptr)
            _host.make_current(_host.user_data);
        return shader_resources->create_shader(asset, [this](const Shader& candidate) {
            realize_image_shader(candidate);
        });
    }

    Material& ContextImplGl::create_material(Shader& shader)
    {
        return shader_resources->create_material(shader);
    }

    ShaderRuntimeStats ContextImplGl::shader_runtime_stats() const
    {
        ShaderRuntimeStats result = shader_resources->stats();
        result.programs_created = material_programs_created;
        result.cache_hits = material_cache_hits;
        return result;
    }

    void ContextImplGl::realize_image_shader(const Shader& resource)
    {
        for (std::size_t index = 0; index < image_programs.size(); ++index)
        {
            if (same_image_program(*image_programs[index].shader, resource))
            {
                shader_program_bindings.push_back({&resource, index});
                ++material_cache_hits;
                return;
            }
        }

        const shader::BindingPlan& plan = resource.plan();
        if (plan.block.size > kMaxMaterialParameterBytes ||
            plan.block.size > static_cast<std::uint32_t>(_runtime->max_uniform_block_size()))
            throw std::length_error("OpenGL material uniform block exceeds device capacity");
        const GLuint program = link_shader_program(
            shader::renderer_image_vertex_glsl(plan.target), resource.payload());
        GLint previous_program = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &previous_program);
        try
        {
            const GLuint renderer_block = bind_uniform_block(
                program, shader::kRendererImageBlockName, shader::kRendererImageBlockBinding);
            const GLuint material_block =
                bind_uniform_block(program, plan.block.name.c_str(), plan.block.binding);
            GLint renderer_size = 0;
            GLint material_size = 0;
            GLint block_count = 0;
            glGetActiveUniformBlockiv(program, renderer_block, GL_UNIFORM_BLOCK_DATA_SIZE,
                                      &renderer_size);
            glGetActiveUniformBlockiv(program, material_block, GL_UNIFORM_BLOCK_DATA_SIZE,
                                      &material_size);
            glGetProgramiv(program, GL_ACTIVE_UNIFORM_BLOCKS, &block_count);
            if (renderer_block == material_block || block_count != 2 ||
                renderer_size != static_cast<GLint>(shader::kRendererImageBlockBytes) ||
                material_size != static_cast<GLint>(plan.block.size))
                throw std::runtime_error("OpenGL linked material uniform layout is incompatible");
            const GLint sampler =
                glGetUniformLocation(program, plan.texture.combined_name.c_str());
            if (sampler < 0)
                throw std::runtime_error("OpenGL material source sampler is unavailable");
            glUseProgram(program);
            glUniform1i(sampler, static_cast<GLint>(plan.texture.texture_unit));
            validate_shader_program(program);
            glUseProgram(static_cast<GLuint>(previous_program));
        }
        catch (...)
        {
            glUseProgram(static_cast<GLuint>(previous_program));
            glDeleteProgram(program);
            throw;
        }
        const std::size_t index = image_programs.size();
        image_programs.push_back({&resource, program});
        shader_program_bindings.push_back({&resource, index});
        ++material_programs_created;
    }

    void ContextImplGl::queue_default_image(
        float x, float y, float width, float height, Image& image,
        float src_x, float src_y, float src_width, float src_height,
        const Transform& transform, bool tint)
    {
        shader::set_default_image_tint(*default_image_material,
                                      tint ? _fill_color : color(255, 255, 255, 255));
        draw_image(x, y, width, height, image, *default_image_material,
                   src_x, src_y, src_width, src_height, transform);
    }

    void ContextImplGl::draw_image(float x, float y, float width, float height,
                                   Image& image, Material& material,
                                   const Transform& transform)
    {
        draw_image(x, y, width, height, image, material, 0.0f, 0.0f,
                   static_cast<float>(image.get_width()),
                   static_cast<float>(image.get_height()), transform);
    }

    void ContextImplGl::draw_image(float x, float y, float width, float height,
                                   Image& image, Material& material,
                                   float src_x, float src_y, float src_width, float src_height,
                                   const Transform& transform)
    {
        const MaterialSnapshot snapshot = shader_resources->snapshot(material);
        // The built-in color matrix samples image UVs independently of
        // the local framebuffer origin. Match the verified asset identity.
        if (local_layer_region_ && layer_depth_ != 0U && &material != default_image_material &&
            snapshot.shader->asset().identity() != shader::color_matrix_asset().identity())
            throw std::invalid_argument("Local effect capture does not admit custom image Material");
        validate_resource(image);
        const ImageQuad quad = make_image_quad(x, y, width, height, transform);
        if (!std::isfinite(src_x) || !std::isfinite(src_y) ||
            !std::isfinite(src_width) || !std::isfinite(src_height) ||
            !std::isfinite(src_x + src_width) || !std::isfinite(src_y + src_height))
            throw std::invalid_argument("OpenGL material source rectangle must be finite");
        if (width == 0.0f || height == 0.0f)
            return;
        if (image_material_draws.size() >= _resource_limits.max_material_draws)
            throw std::length_error("OpenGL material draw limit reached");
        const auto binding = std::find_if(shader_program_bindings.begin(),
            shader_program_bindings.end(), [&](const shader_program_binding& value) {
                return value.shader == snapshot.shader;
            });
        if (binding == shader_program_bindings.end())
            throw std::logic_error("OpenGL material shader has no realized program");

        const std::size_t index_capacity =
            static_cast<std::size_t>(std::numeric_limits<int>::max());
        if (storage.size() >= index_capacity || draw_call_indices.size() >= index_capacity)
            throw std::length_error("OpenGL material command index limit reached");
        reserve_geometric(storage, storage.size() + 1U, index_capacity);
        reserve_geometric(draw_call_indices, draw_call_indices.size() + 1U, index_capacity);
        reserve_geometric(image_material_draws, image_material_draws.size() + 1U,
                          _resource_limits.max_material_draws);
        reserve_geometric(image_parameter_bytes,
                          image_parameter_bytes.size() + snapshot.parameter_size,
                          _resource_limits.max_material_draws * kMaxMaterialParameterBytes);

        uniform_rect record{};
        record.vertices[0] = quad.top_left;
        record.vertices[1] = quad.top_right;
        record.vertices[2] = quad.bottom_left;
        record.vertices[3] = quad.bottom_right;
        record.resolution = quad.resolution;
        record.uvs[0] = vec2(src_x / image.get_width(), src_y / image.get_height());
        record.uvs[1] = vec2((src_x + src_width) / image.get_width(),
                             (src_y + src_height) / image.get_height());
        const int instance = static_cast<int>(storage.size());
        const int draw = static_cast<int>(image_material_draws.size());
        const std::size_t offset = image_parameter_bytes.size();
        image_parameter_bytes.insert(image_parameter_bytes.end(), snapshot.parameters.begin(),
                                      snapshot.parameters.begin() + snapshot.parameter_size);
        storage.push_back(record);
        image_material_draws.push_back({static_cast<ImageImplGl*>(&image),
            binding->program_index, offset, snapshot.parameter_size});
        draw_call_indices.push_back({instance, -1, MATERIAL_IMAGE, draw});
        current_type = MATERIAL_IMAGE;
        current_color_call_cnt = 0;
        ++material_cache_hits;
    }

    void ContextImplGl::draw_image_material(const draw_call_chain& command)
    {
        const image_material_draw& draw =
            image_material_draws[static_cast<std::size_t>(command.path_index)];
        const image_program& program = image_programs[draw.program_index];
        const shader::BindingPlan& plan = program.shader->plan();
        glUseProgram(program.program);
        glBindBuffer(GL_UNIFORM_BUFFER, image_renderer_buffer);
        glBufferSubData(GL_UNIFORM_BUFFER, 0, sizeof(uniform_rect),
                        &storage[static_cast<std::size_t>(command.instance_index)]);
        glBindBufferBase(GL_UNIFORM_BUFFER, shader::kRendererImageBlockBinding,
                         image_renderer_buffer);
        glBindBuffer(GL_UNIFORM_BUFFER, image_material_buffer);
        glBufferSubData(GL_UNIFORM_BUFFER, 0, static_cast<GLsizeiptr>(draw.parameter_size),
                        image_parameter_bytes.data() + draw.parameter_offset);
        glBindBufferBase(GL_UNIFORM_BUFFER, plan.block.binding, image_material_buffer);
        draw.image->bind(plan.texture.texture_unit);
        glBindVertexArray(vertex_array_object);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(rect_indices.size()),
                        GL_UNSIGNED_INT, nullptr);
    }
#endif

    void ContextImplGl::draw_image_alpha_mask(float x, float y, float width, float height,
                                                   Image& image, float erosion_radius,
                                                   const Transform& transform)
    {
        ContextImplGl* impl = getImpl(this);
        validate_resource(image);
        const ImageQuad quad = make_image_quad(x, y, width, height, transform);
        if (width == 0.0f || height == 0.0f)
            return;
        auto* img = static_cast<ImageImplGl*>(&image);
        const vec2 uv_minimum(0.0f);
        const vec2 uv_maximum(1.0f);
        const int sampler_index = frame_sampler(*img);
        vec2 morphology_x{};
        vec2 morphology_y{};
        if (erosion_radius > 0.0f)
        {
            const float metric_x = impl->_metrics.scale_x * impl->_metrics.dpi_scale;
            const float metric_y = impl->_metrics.scale_y * impl->_metrics.dpi_scale;
            morphology_x = inset_uv_delta(
                quad.top_left, quad.top_right, quad.bottom_left, _width, _height,
                erosion_radius * metric_x * 0.5f, 0.0f, uv_minimum, uv_maximum);
            morphology_y = inset_uv_delta(
                quad.top_left, quad.top_right, quad.bottom_left, _width, _height,
                0.0f, erosion_radius * metric_y * 0.5f, uv_minimum, uv_maximum);
        }
        impl->storage.push_back({
            _fill_color,
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {morphology_x.get_x(), morphology_x.get_y(),
             morphology_y.get_x(), morphology_y.get_y()},
            static_cast<float>(sampler_index),
            3.0f,
            quad.resolution,
            {uv_minimum, uv_maximum},
            {0, 0, 0, 0},
            0,
            {0, 0, erosion_radius > 0.0f ? 4.0f : 0.0f},
        });
        impl->queue_color_call();
    }

    void ContextImplGl::draw_image_inset_alpha_mask(
        float x, float y, float width, float height, Image& image, float sample_offset_x,
        float sample_offset_y, float dilation_radius, const Transform& transform)
    {
        ContextImplGl* impl = getImpl(this);
        validate_resource(image);
        const ImageQuad quad = make_image_quad(x, y, width, height, transform);
        if (width == 0.0f || height == 0.0f)
            return;
        auto* img = static_cast<ImageImplGl*>(&image);
        const vec2 uv_minimum(0.0f);
        const vec2 uv_maximum(1.0f);
        const int sampler_index = frame_sampler(*img);
        const vec2 inset_delta = inset_uv_delta(
            quad.top_left, quad.top_right, quad.bottom_left, _width, _height,
            sample_offset_x * impl->_metrics.scale_x * impl->_metrics.dpi_scale,
            sample_offset_y * impl->_metrics.scale_y * impl->_metrics.dpi_scale,
            uv_minimum, uv_maximum);
        vec2 morphology_x{};
        vec2 morphology_y{};
        if (dilation_radius > 0.0f)
        {
            const float metric_x = impl->_metrics.scale_x * impl->_metrics.dpi_scale;
            const float metric_y = impl->_metrics.scale_y * impl->_metrics.dpi_scale;
            morphology_x = inset_uv_delta(
                quad.top_left, quad.top_right, quad.bottom_left, _width, _height,
                dilation_radius * metric_x * 0.5f, 0.0f, uv_minimum, uv_maximum);
            morphology_y = inset_uv_delta(
                quad.top_left, quad.top_right, quad.bottom_left, _width, _height,
                0.0f, dilation_radius * metric_y * 0.5f, uv_minimum, uv_maximum);
        }
        impl->storage.push_back({
            _fill_color,
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {morphology_x.get_x(), morphology_x.get_y(),
             morphology_y.get_x(), morphology_y.get_y()},
            static_cast<float>(sampler_index),
            3.0f,
            quad.resolution,
            {uv_minimum, uv_maximum},
            {inset_delta.get_x(), inset_delta.get_y(), 0, 0},
            0,
            {0, 0, 3.0f},
        });
        impl->queue_color_call();
    }

    void ContextImplGl::draw_image(float x, float y, float width, float height, Image& image, float src_x,
                             float src_y, float src_width, float src_height, bool tint)
    {
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        queue_default_image(x, y, width, height, image, src_x, src_y, src_width, src_height,
                            {}, tint);
#else
        draw_rounded_image(x, y, width, height, image, 0, 0, 0, 0, src_x, src_y, src_width,
                           src_height, tint);
#endif
    }

    void ContextImplGl::draw_rounded_image(float x, float y, float width, float height, Image& image,
                                     float border_radius, bool tint)
    {
        draw_rounded_image(x, y, width, height, image, border_radius, border_radius, border_radius,
                           border_radius, tint);
    }

    void ContextImplGl::draw_rounded_image(float x, float y, float width, float height, Image& image, float radius_nw, float radius_ne, float radius_se,
                                     float radius_sw, bool tint)
    {
        draw_rounded_image(x, y, width, height, image, radius_nw, radius_ne, radius_se, radius_sw,
                           0, 0, (float)image.get_width(), (float)image.get_height(), tint);
    }

    void ContextImplGl::draw_rounded_image(float x, float y, float width, float height, Image& image,
                                     float radius_nw, float radius_ne, float radius_se,
                                     float radius_sw, float src_x, float src_y, float src_width,
                                     float src_height, bool tint)
    {
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        if (radius_nw == 0.0f && radius_ne == 0.0f && radius_se == 0.0f && radius_sw == 0.0f)
        {
            queue_default_image(x, y, width, height, image, src_x, src_y, src_width,
                                src_height, {}, tint);
            return;
        }
#endif
        ContextImplGl* impl = getImpl(this);
        validate_resource(image);
        auto* img = static_cast<ImageImplGl*>(&image);
        const int sampler_index = frame_sampler(*img);

        x += impl->_metrics.offset_x;
        y += impl->_metrics.offset_y;
        x *= impl->_metrics.scale_x * impl->_metrics.dpi_scale;
        y *= impl->_metrics.scale_y * impl->_metrics.dpi_scale;
        width *= impl->_metrics.scale_x * impl->_metrics.dpi_scale;
        height *= impl->_metrics.scale_y * impl->_metrics.dpi_scale;

        float xf = (x / _width);
        float yf = (y / _height);
        float widthf = (width / _width);
        float heightf = (height / _height);
        
        float nwf = radius_nw * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float nef = radius_ne * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float sef = radius_se * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float swf = radius_sw * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);

        float originx = src_x / img->get_width();
        float originy = src_y / img->get_height();
        float cropx = originx + src_width / img->get_width();
        float cropy = originy + src_height / img->get_height();

        impl->storage.push_back({
            _fill_color,                                                            // color
            {vec2(xf, yf) * 2.0f - vec2(1), vec2(xf + widthf, yf) * 2.0f - vec2(1), //
             vec2(xf, yf + heightf) * 2.0f - vec2(1),                               //
             vec2(xf + widthf, yf + heightf) * 2.0f - vec2(1)},                     // vertices
            {nef, sef, nwf, swf},                                                   // border_radius
            (float)sampler_index,                                             // sampler_index
            (float)tint,                                                            // use_tint
            vec2(width, height),                                                    // resolution
            {vec2(originx, originy), vec2(cropx, cropy)},                           // uvs
            {0, 0, 0, 0},                                                           // line_width
            0,                                                                      // shadow_size
            {0, 0, 0},                                                              // is_msdf
        });
        impl->queue_color_call();
    }

    void ContextImplGl::draw_rect_shadow(float x, float y, float width, float height,
                                              float blur_radius)
    {
        ContextImplGl* impl = getImpl(this);
        const ShadowQuad shadow = make_shadow_quad(x, y, width, height, blur_radius);
        if (width == 0.0f || height == 0.0f)
            return;
        const ImageQuad& quad = shadow.geometry;

        impl->storage.push_back({
            _fill_color,
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {0, 0, 0, 0},
            -1,
            0,
            quad.resolution,
            {vec2(0), vec2(1)},
            {0, 0, 0, 0},
            shadow.blur_radius.get_x(),
            {0, shadow.blur_radius.get_y(), 0},
        });
        impl->queue_color_call();
    }

    void ContextImplGl::draw_rounded_rect_shadow(float x, float y, float width, float height,
                                                       float border_radius, float blur_radius)
    {
        draw_rounded_rect_shadow(x, y, width, height, border_radius, border_radius, border_radius,
                                 border_radius, blur_radius);
    }

    void ContextImplGl::draw_rounded_rect_shadow(float x, float y, float width, float height,
                                                       float radius_nw, float radius_ne,
                                                       float radius_se, float radius_sw,
                                                       float blur_radius)
    {
        ContextImplGl* impl = getImpl(this);
        validate_shadow_radii(radius_nw, radius_ne, radius_se, radius_sw);
        const ShadowQuad shadow = make_shadow_quad(x, y, width, height, blur_radius);
        if (width == 0.0f || height == 0.0f)
            return;
        const ImageQuad& quad = shadow.geometry;

        float nwf = radius_nw * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float nef = radius_ne * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float sef = radius_se * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);
        float swf = radius_sw * (impl->_metrics.scale_x * impl->_metrics.dpi_scale);

        impl->storage.push_back({
            _fill_color,
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {nef, sef, nwf, swf},
            -1,
            0,
            quad.resolution,
            {vec2(0), vec2(1)},
            {0, 0, 0, 0},
            shadow.blur_radius.get_x(),
            {0, shadow.blur_radius.get_y(), 0},
        });
        impl->queue_color_call();
    }

    void ContextImplGl::draw_circle_shadow(float x, float y, float radius,
                                                float blur_radius)
    {
        ContextImplGl* impl = getImpl(this);
        const ShadowQuad shadow =
            make_shadow_quad(x - radius, y - radius, radius * 2.0f, radius * 2.0f,
                             blur_radius);
        if (radius == 0.0f)
            return;
        const ImageQuad& quad = shadow.geometry;
        const float width = shadow.geometry.resolution.get_x();
        float radf = width / 2.0f;

        impl->storage.push_back({
            _fill_color,
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {radf, radf, radf, radf},
            -1,
            0,
            vec2(width, width),
            {vec2(0), vec2(1)},
            {0, 0, 0, 0},
            shadow.blur_radius.get_x(),
            {0, shadow.blur_radius.get_x(), 0},
        });
        impl->queue_color_call();
    }

   
    void ContextImplGl::draw_inset_shadow(const InsetShadow& shadow)
    {
        ContextImplGl* impl = getImpl(this);
        const ImageQuad quad = make_image_quad(shadow.x, shadow.y, shadow.width, shadow.height,
                                               Transform{});
        const float metric_x = impl->_metrics.scale_x * impl->_metrics.dpi_scale;
        const float metric_y = impl->_metrics.scale_y * impl->_metrics.dpi_scale;
        const float metric_max = (std::max)(std::fabs(metric_x), std::fabs(metric_y));
        impl->storage.push_back({
            _fill_color,
            {quad.top_left, quad.top_right, quad.bottom_left, quad.bottom_right},
            {shadow.radius * metric_x, shadow.radius * metric_x,
             shadow.radius * metric_x, shadow.radius * metric_x},
            -1,
            0,
            quad.resolution,
            {vec2(0), vec2(1)},
            {shadow.offset_x * metric_x, shadow.offset_y * metric_y,
             shadow.spread_radius * metric_max, 0.0f},
            shadow.blur_radius * metric_max,
            {0, 0, shadow.ellipse ? 2.0f : 1.0f},
        });
        impl->queue_color_call();
    }

    void ContextImplGl::set_clear_color(color color)
    {
        _clear_color = color;
    }

    void ContextImplGl::set_rect_mask(float x, float y, float width, float height)
    {
        const auto mask = project_rect_mask(x, y, width, height);
        ContextImplGl* impl = getImpl(this);
        impl->current_type = ContextImplGl::SCISSOR;
        impl->scissor_primitives.push_back(
            {mask.x0, _height - mask.y1, mask.x1 - mask.x0, mask.y1 - mask.y0});
        impl->draw_call_indices.push_back({(int)impl->storage.size(),
                                           (int)impl->scissor_primitives.size() - 1,
                                             ContextImplGl::SCISSOR});

    }

    void ContextImplGl::set_convex_mask(const std::vector<vec2>& vertices)
    {
        validate_convex_mask(vertices);
        ContextImplGl* impl = getImpl(this);
        const std::size_t triangle_count = vertices.size() >= 3U ? vertices.size() - 2U : 0U;
        if (triangle_count > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
            impl->storage.size() >
                static_cast<std::size_t>(std::numeric_limits<int>::max()) - triangle_count)
            throw std::length_error("OpenGL convex mask command index limit reached");

        const int first = static_cast<int>(impl->storage.size());
        const Transform device_transform =
            Transform::scaling(impl->_metrics.scale_x * impl->_metrics.dpi_scale,
                               impl->_metrics.scale_y * impl->_metrics.dpi_scale) *
            Transform::translation(impl->_metrics.offset_x, impl->_metrics.offset_y);
        for (std::size_t index = 1U; index + 1U < vertices.size(); ++index)
            impl->storage.push_back(mask_triangle_uniform(
                vertices.front(), vertices[index], vertices[index + 1U], device_transform,
                _width, _height));

        const int mask_index = static_cast<int>(impl->convex_mask_draws.size());
        impl->convex_mask_draws.push_back({first, static_cast<int>(triangle_count)});
        impl->draw_call_indices.push_back(
            {first, -1, ContextImplGl::CONVEX_MASK, mask_index});
        impl->current_type = ContextImplGl::CONVEX_MASK;
        impl->current_color_call_cnt = 0;
    }

    void ContextImplGl::remove_rect_mask()
    {
        ContextImplGl* impl = getImpl(this);

        impl->current_type = ContextImplGl::SCISSOR_CLEAR;
        impl->draw_call_indices.push_back({(int)impl->storage.size(),
                                           (int)impl->scissor_primitives.size() - 1,
                                           ContextImplGl::SCISSOR_CLEAR});
    }

    void ContextImplGl::begin_layer(float opacity)
    {
        begin_layer_impl(opacity, false, 1U);
    }

#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
    void ContextImplGl::begin_gaussian_layer(float opacity, const ShaderAsset& asset)
    {
        const LayerEffectStage stage{LayerFilterAbi::Gaussian5, &asset};
        begin_effect_layer(opacity, &stage, 1U);
    }

    void ContextImplGl::begin_gaussian_layer(float opacity, const ShaderAsset& asset,
                                              int radius, double sigma)
    {
        const LayerEffectStage stage{LayerFilterAbi::Gaussian17, &asset, radius, sigma};
        begin_effect_layer(opacity, &stage, 1U);
    }

    void ContextImplGl::begin_effect_layer(float opacity, const LayerEffectStage* stages,
                                           std::size_t count)
    {
        record_effect_layer(opacity, stages, count, nullptr, nullptr);
    }

    bool ContextImplGl::select_local_effect_layer(float opacity, const LayerEffectStage* stages,
                                                   std::size_t count, LayerPixelRect source,
                                                   LayerPixelRect requested_output) const
    {
        shader_resources->require_owner_thread();
        if (!layer_limits().local_effect_layers)
            return false;
        if (local_layer_region_ || layer_count_ != 0U)
            throw std::logic_error("Local effect selection requires the only layer in its frame");
        const auto target = _backend == Backend::OpenGLES
            ? shader::Target::OpenGLES300 : shader::Target::OpenGL410;
        std::array<const ShaderAsset*, 2> pinned{};
        for (std::size_t i = 0; i < pinned.size(); ++i)
            if (layer_filter_programs_[i].asset)
                pinned[i] = &*layer_filter_programs_[i].asset;
        const auto admitted = detail::admit_layer_effect(stages, count, target, pinned, true);
        detail::LayerRegionPlan local{};
        if (!detail::plan_layer_regions(admitted.plan, _width, _height, source, requested_output, local))
            throw std::invalid_argument("Invalid or overflowing local layer region");
        if (!detail::local_region_reduces_work(local, admitted.cost.work_units))
            return false;
        validate_layer_begin(opacity, true, admitted.cost.work_units + admitted.plan.pass_count, &local);
        return true;
    }

    void ContextImplGl::begin_local_effect_layer(float opacity, const LayerEffectStage* stages,
                                                 std::size_t count, LayerPixelRect source,
                                                 LayerPixelRect requested_output)
    {
        record_effect_layer(opacity, stages, count, &source, &requested_output);
    }

    void ContextImplGl::record_effect_layer(float opacity, const LayerEffectStage* stages,
                                            std::size_t count, const LayerPixelRect* source,
                                            const LayerPixelRect* requested)
    {
        shader_resources->require_owner_thread();
        if (local_layer_region_ || (source && layer_count_ != 0U))
            throw std::logic_error("Local effect requires the only layer in its frame");
        if (_width <= 0 || _height <= 0)
            throw std::logic_error("Layer requires an idle nonempty target");
        const auto target = _backend == Backend::OpenGLES
            ? shader::Target::OpenGLES300 : shader::Target::OpenGL410;
        std::array<const ShaderAsset*, 2> pinned{};
        for (std::size_t i = 0; i < pinned.size(); ++i)
            if (layer_filter_programs_[i].asset)
                pinned[i] = &*layer_filter_programs_[i].asset;
        const auto admitted = detail::admit_layer_effect(stages, count, target, pinned, source != nullptr);
        detail::LayerRegionPlan local{};
        int width = _width, height = _height;
        if (source)
        {
            if (!detail::plan_layer_regions(admitted.plan, _width, _height, *source, *requested, local))
                throw std::invalid_argument("Invalid or overflowing local layer region");
            if (local.output.empty() || local.capture.empty())
                throw std::invalid_argument("Local layer requires a nonempty contribution");
            width = local.allocation.x1 - local.allocation.x0;
            height = local.allocation.y1 - local.allocation.y0;
        }
        layer_filter_parameters candidate{};
        candidate.effect = admitted.plan;
        for (std::size_t i = 0; i < candidate.effect.pass_count; ++i)
        {
            const auto& pass = candidate.effect.passes[i];
            const auto& asset = *admitted.assets[detail::layer_program_slot(pass.abi)];
            candidate.blocks[pass.parameter_slot] = detail::pack_layer_effect_pass(
                pass, admitted.weights[i / 2U], asset, target, width, height);
        }
        const auto index = layer_filter_parameters_.size();
        layer_filter_parameters_.push_back(candidate);
        try
        {
            // Local reuse additionally clears every replacement target before
            // its restricted pass. Charge those full tile writes explicitly.
            const auto work = admitted.cost.work_units + (source ? admitted.plan.pass_count : 0U);
            begin_layer_impl(opacity, true, work, index, source ? &local : nullptr);
        }
        catch (...)
        {
            layer_filter_parameters_.pop_back();
            throw;
        }
        for (std::size_t i = 0; i < pinned.size(); ++i)
            if (!pinned[i] && admitted.assets[i])
                layer_filter_programs_[i].asset.emplace(*admitted.assets[i]);
    }
#endif

    void ContextImplGl::validate_layer_begin(float opacity, bool filter,
                                               std::size_t added_work,
                                               const detail::LayerRegionPlan* local) const
    {
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        shader_resources->require_owner_thread();
#endif
        if (!std::isfinite(opacity) || opacity < 0.0f || opacity > 1.0f)
            throw std::invalid_argument("Layer opacity must be finite and in [0,1]");
        if (rendering || headless || _width <= 0 || _height <= 0)
            throw std::logic_error("Layer requires an idle nonempty target");
        if (local_layer_region_ || (local && layer_count_ != 0U))
            throw std::logic_error("Local effect requires the only layer in its frame");
        if (layer_count_ != 0 &&
            (queued_layer_width_ != _width || queued_layer_height_ != _height))
            throw std::logic_error("Recorded layer frame extent changed");
        if (layer_depth_ >= layer_depth_limit ||
            layer_depth_ >= _resource_limits.max_layer_depth)
            throw std::length_error("Layer nesting depth exceeded");

        const int width = local ? local->allocation.x1 - local->allocation.x0 : _width;
        const int height = local ? local->allocation.y1 - local->allocation.y0 : _height;
        const bool same_extent = layer_width_ == width && layer_height_ == height;
        const auto retained_depth = same_extent ? layer_target_count_ : 0U;
        const auto peak = (std::max)((std::max)(retained_depth, layer_peak_depth_),
                                     layer_depth_ + 1U);
        const bool needs_scratch = filter || layer_needs_filter_ ||
            (same_extent && layer_filter_scratch_.framebuffer != 0);
        const auto budget = detail::check_full_layer_budget(width, height, peak, needs_scratch, 1U,
            layer_work_units_, added_work, _resource_limits.max_layer_pixels,
            _resource_limits.max_layer_work_pixels);
        if (budget == detail::LayerFrameBudget::Target)
            throw std::length_error("Layer target pixel budget exceeded");
        if (budget == detail::LayerFrameBudget::Retained)
            throw std::length_error("Aggregate layer/filter target pixel budget exceeded");
        if (layer_count_ >= _resource_limits.max_layers_per_frame ||
            budget == detail::LayerFrameBudget::Work ||
            storage.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
            throw std::length_error("Layer frame work budget exceeded");

    }

    void ContextImplGl::begin_layer_impl(float opacity, bool filter, std::size_t added_work,
                                        std::size_t filter_index, const detail::LayerRegionPlan* local)
    {
        validate_layer_begin(opacity, filter, added_work, local);
        draw_call_indices.push_back({static_cast<int>(storage.size()), -1,
                                     LAYER_BEGIN, -1, opacity, filter, filter_index});
        if (local) local_layer_region_ = *local;
        layer_work_units_ += added_work;
        layer_needs_filter_ = layer_needs_filter_ || filter;
        queued_layer_width_ = _width;
        queued_layer_height_ = _height;
        ++layer_count_;
        ++layer_depth_;
        layer_peak_depth_ = (std::max)(layer_peak_depth_, layer_depth_);
        current_type = LAYER_BEGIN;
        current_color_call_cnt = 0;
    }

    void ContextImplGl::end_layer()
    {
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        shader_resources->require_owner_thread();
#endif
        if (layer_depth_ == 0 || rendering)
            throw std::logic_error("No open layer to end");
        if (storage.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
            throw std::length_error("Layer command storage index limit reached");
        draw_call_indices.push_back({static_cast<int>(storage.size()), -1, LAYER_END});
        --layer_depth_;
        current_type = LAYER_END;
        current_color_call_cnt = 0;
    }

    void ContextImplGl::create_primitive_programs()
    {
#if defined(GCANVAS_GL_GLES)
        // The Android emulator's SwiftShader translator drops instanced SDF fills.
        const auto* renderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
        use_uniform_rects_ = renderer && std::string_view(renderer).find("SwiftShader") != std::string_view::npos;
#endif
        for (int kind = 0; kind < 2; ++kind)
        {
            const auto& asset = shader_asset(kind ? glyph_ : analytic_);
            auto& program = primitive_programs_[kind];
#if defined(GCANVAS_GL_GLES)
            program = link_shader_program(asset.essl300_vert, asset.essl300_frag);
#else
            program = link_shader_program(asset.glsl410_vert, asset.glsl410_frag);
#endif
            bind_uniform_block(program, "PassGlobals_std140", 0);
            if (!kind)
                bind_uniform_block(program, "AnalyticBatchParams_std140", 1);
        }
        // SPIRV-Cross may emit a second combined sampler for textureSize.
        atlas_locations_[0] = glGetUniformLocation(primitive_programs_[1],
            "SPIRV_Cross_Combinedu_msdf_atlasu_msdf_samp");
        atlas_locations_[1] = glGetUniformLocation(primitive_programs_[1],
            "SPIRV_Cross_Combinedu_msdf_atlasSPIRV_Cross_DummySampler");
        glGenBuffers(3, primitive_buffers_);
        glGenVertexArrays(1, &primitive_vao_);
        glBindBuffer(GL_UNIFORM_BUFFER, primitive_buffers_[1]);
        const frontend::AnalyticParams params{};
        glBufferData(GL_UNIFORM_BUFFER, sizeof(params), &params, GL_STATIC_DRAW);
    }

    void ContextImplGl::draw_primitive(const rhi::DrawBatch& batch,
                                       const rhi::UnpackedPipelineKey& key)
    {
        const bool text = key.vertex_layout == rhi::VertexLayout::MsdfGlyphVertex;
        glUseProgram(primitive_programs_[text]);
        glBindBufferBase(GL_UNIFORM_BUFFER, 0, primitive_buffers_[0]);
        glBindBufferBase(GL_UNIFORM_BUFFER, 1, primitive_buffers_[1]);
        glBindBuffer(GL_ARRAY_BUFFER, primitive_buffers_[2]);
        glBindVertexArray(primitive_vao_);
        const auto stride = text ? sizeof(frontend::GlyphVertex) : sizeof(frontend::AnalyticInstance);
        for (GLuint attr = 0; attr < (text ? 5U : 6U); ++attr)
        {
            const auto offset = static_cast<std::uintptr_t>(batch.vertex_byte_offset) + attr * 16;
            glEnableVertexAttribArray(attr);
            glVertexAttribPointer(attr, 4, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(stride),
                                  reinterpret_cast<const void*>(offset));
            glVertexAttribDivisor(attr, text ? 0 : 1);
        }
        if (text)
        {
            glDisableVertexAttribArray(5);
            for (auto location : atlas_locations_)
                if (location >= 0) glUniform1i(location, batch.texture_binding - 1);
            glDrawArrays(GL_TRIANGLES, 0, 6 * batch.instance_count);
        }
        else
            glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, batch.instance_count);
        glUseProgram(shaderProgram);
        glBindBufferBase(GL_UNIFORM_BUFFER, renderer_uniform_binding, storageBuffer);
    }

    void ContextImplGl::draw_frame()
    {
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        shader_resources->require_owner_thread();
#endif
        ContextImplGl* impl = getImpl(this);
        if (layer_depth_ != 0)
            throw std::logic_error("Cannot draw an unbalanced layer scope");
        if (impl->rendering)
            return;
        if (impl->headless)
        {
            impl->clear_draw_queue();
            reset_transient_path_resources();
            return;
        }
        const bool capture = _target_alpha == TargetAlphaMode::PremultipliedSourceOver;
        const bool has_layers = layer_count_ != 0;
        if (impl->storage.empty() && !capture && !has_layers)
            return;
        if (impl->storage.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
            throw std::length_error("OpenGL draw storage index limit reached");
        primitives_.reset(_width, _height);
        frame_graph_.reset();
        std::size_t depth = 0;
        std::array<bool, layer_depth_limit + 1> clips{};
        for (std::size_t i = 0; i < draw_call_indices.size(); ++i)
        {
            const auto& call = draw_call_indices[i];
            if (call.type == LAYER_BEGIN)
            {
                frame_graph_.begin_pass(static_cast<std::uint32_t>(depth + 1),
                                        rhi::LoadAction::Clear, clips[depth]);
                clips[++depth] = false;
            }
            else if (call.type == LAYER_END)
            {
                --depth;
                frame_graph_.begin_pass(static_cast<std::uint32_t>(depth),
                                        rhi::LoadAction::Load, clips[depth]);
            }
            else if (call.type == CONVEX_MASK)
                clips[depth] = true;
            else if (call.type == SCISSOR_CLEAR || call.type == SCISSOR)
                clips[depth] = false;
            rhi::DrawBatch batch;
            batch.command_index = static_cast<std::uint32_t>(i);
            batch.first_instance = call.instance_index;
            rhi::UnpackedPipelineKey key;
            key.clip_active = clips[depth];
            key.blend_mode = depth || capture ? rhi::BlendMode::StraightOverPremul
                                              : rhi::BlendMode::StraightOverCanvasAdditive;
            batch.pipeline = rhi::PipelineKey::pack(key);
            if (call.type != COLOR)
            {
                frame_graph_.append(batch);
                continue;
            }
            const auto limit = i + 1 < draw_call_indices.size()
                ? draw_call_indices[i + 1].instance_index : static_cast<int>(storage.size());
            batch.instance_count = limit - call.instance_index;
            primitives_.pack_native(storage.data(), batch, analytic_, glyph_,
                [&](const rhi::DrawBatch& part) { frame_graph_.append(part); });
        }
        auto packet = frame_graph_.finish({reinterpret_cast<const std::uint8_t*>(storage.data()),
                                           storage.size() * sizeof(uniform_rect)});
        packet.primitive_bytes = primitives_.bytes();
        submit(*this, packet);
    }

    void ContextImplGl::encode_packet(const rhi::FramePacket& packet, rhi::SurfaceTarget& surface)
    {
        auto* impl = this;
        const bool capture = _target_alpha == TargetAlphaMode::PremultipliedSourceOver;
        const bool has_layers = packet.passes.size() > 1;
        if (_host.make_current != nullptr)
            _host.make_current(_host.user_data);
        if (capture)
            validate_capture_target();
        if (!packet.primitive_bytes.empty())
        {
            const frontend::PassGlobals globals(surface.width(), surface.height(), true);
            glBindBuffer(GL_UNIFORM_BUFFER, primitive_buffers_[0]);
            glBufferData(GL_UNIFORM_BUFFER, sizeof(globals), &globals, GL_STREAM_DRAW);
            glBindBuffer(GL_ARRAY_BUFFER, primitive_buffers_[2]);
            glBufferData(GL_ARRAY_BUFFER, packet.primitive_bytes.size(),
                         packet.primitive_bytes.data(), GL_STREAM_DRAW);
        }

        GLint parent_draw_framebuffer = 0, parent_read_framebuffer = 0;
        if (has_layers)
        {
            int width = 0, height = 0;
            _host.framebuffer_size(_host.user_data, &width, &height);
            if (width != _width || height != _height ||
                queued_layer_width_ != _width || queued_layer_height_ != _height)
                throw std::logic_error("Layer frame extent changed before submission");
            glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &parent_draw_framebuffer);
            glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &parent_read_framebuffer);
            // Prepare before clearing/mutating any parent pixels. Failed
            // preparation retains the recorded commands and does not publish.
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
            for (const auto& filter : layer_filter_parameters_)
                for (std::size_t i = 0; i < filter.effect.pass_count; ++i)
                    prepare_layer_filter(detail::layer_program_slot(filter.effect.passes[i].abi));
#endif
            prepare_layer_target();
        }
        impl->rendering = true;

        bool rerecord = false;
        if (impl->last_uniform_cnt != impl->storage.size())
        {
            impl->last_uniform_cnt = (int)impl->storage.size();
            rerecord = true;
        }

        // Retained canvas state is applied only after its native context is current.
        // Fragment shaders produce straight RGBA. On a transparent capture
        // target RGB becomes associated through blending; alpha uses source-over.
        // Reapply the mode even on an ordinary canvas after a borrowed capture.
        glEnable(GL_BLEND);
#if defined(GCANVAS_GL_DESKTOP) && defined(GL_MULTISAMPLE)
        glEnable(GL_MULTISAMPLE);
#endif
        glBlendEquationSeparate(GL_FUNC_ADD, GL_FUNC_ADD);
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE,
                            capture ? GL_ONE_MINUS_SRC_ALPHA : GL_ONE);
        if (capture || has_layers)
        {
            glViewport(0, 0, _width, _height);
            glDisable(GL_SCISSOR_TEST);
            glDisable(GL_STENCIL_TEST);
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        }
        const float clear_factor = capture ? _clear_color.af() : 1.0f;
        glClearColor(_clear_color.rf() * clear_factor, _clear_color.gf() * clear_factor,
                     _clear_color.bf() * clear_factor, _clear_color.af());
        glStencilMask(0xff);
        glClear(GL_COLOR_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);

        glUseProgram(impl->shaderProgram);
        glBindBufferBase(GL_UNIFORM_BUFFER, renderer_uniform_binding, impl->storageBuffer);
        // impl->update_storage_buffer();
        //
        if (rerecord || impl->dirty)
        {

            impl->dirty = false;
        }

        // std::cout << "------------- DRAW CALL START ------------- \n";
        bool convex_mask_active = false;
        struct layer_scope
        {
            bool parent_convex = false;
            GLboolean parent_scissor = GL_FALSE;
            GLint parent_scissor_box[4]{};
            float opacity = 1.0f;
            bool filter = false;
            std::size_t filter_index = 0;
        };
        std::array<layer_scope, layer_depth_limit> layer_scopes{};
        std::size_t draw_layer_depth = 0;
        int uploaded_path_first = -1;
        int uploaded_path_last_call = -1;
        std::size_t next_texture_batch = 0;
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        bool material_state_active = false;
#endif
        for (const auto& pass : packet.passes)
        for (const auto& command : pass.batches)
        {
            const int i = static_cast<int>(command.command_index);
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
            if (impl->draw_call_indices[i].type == ContextImplGl::MATERIAL_IMAGE)
            {
                impl->draw_image_material(impl->draw_call_indices[i]);
                material_state_active = true;
                continue;
            }
            if (material_state_active)
            {
                glUseProgram(impl->shaderProgram);
                glBindBufferBase(GL_UNIFORM_BUFFER, renderer_uniform_binding,
                                 impl->storageBuffer);
                if (next_texture_batch != 0)
                    impl->texture_batches[next_texture_batch - 1].images.front()->bind(0);
                material_state_active = false;
            }
#endif
            if (impl->draw_call_indices[i].type == TEXTURE_BATCH)
            {
                const auto& batch = impl->texture_batches[next_texture_batch++];
                for (int slot = 0; slot < batch.count; ++slot)
                    batch.images[slot]->bind(static_cast<GLuint>(slot));
                continue;
            }
            if (impl->draw_call_indices[i].type == LAYER_BEGIN)
            {
                auto& scope = layer_scopes[draw_layer_depth];
                scope.parent_convex = convex_mask_active;
                scope.parent_scissor = glIsEnabled(GL_SCISSOR_TEST);
                glGetIntegerv(GL_SCISSOR_BOX, scope.parent_scissor_box);
                scope.opacity = impl->draw_call_indices[i].layer_opacity;
                scope.filter = impl->draw_call_indices[i].layer_filter;
                scope.filter_index = impl->draw_call_indices[i].layer_filter_index;
                glBindFramebuffer(GL_FRAMEBUFFER, layer_targets_[draw_layer_depth].msaa_framebuffer);
                ++draw_layer_depth;
                if (local_layer_region_)
                {
                    const auto tile = local_layer_region_->allocation;
                    // Ordinary draw vertices already use root NDC. Translating
                    // the full-size viewport preserves the physical pixel grid.
                    glViewport(-tile.x0, tile.y1 - _height, _width, _height);
                }
                else
                    glViewport(0, 0, _width, _height);
                glDisable(GL_SCISSOR_TEST);
                glDisable(GL_STENCIL_TEST);
                glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
                glStencilMask(0xff);
                glClearStencil(0);
                glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
                glClear(GL_COLOR_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
                if (local_layer_region_)
                    set_local_layer_scissor(local_layer_region_->capture);
                glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA,
                                    GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
                convex_mask_active = false;
                continue;
            }
            if (impl->draw_call_indices[i].type == LAYER_END)
            {
                // The child has a distinct attachment at every live depth.
                // Restore the immediate parent, not always the root framebuffer.
                --draw_layer_depth;
                const auto& scope = layer_scopes[draw_layer_depth];
                // Resolve the 4x MSAA layer renderbuffer into its single-sample texture.
                glDisable(GL_SCISSOR_TEST);
                glBindFramebuffer(GL_READ_FRAMEBUFFER,
                                  layer_targets_[draw_layer_depth].msaa_framebuffer);
                glBindFramebuffer(GL_DRAW_FRAMEBUFFER,
                                  layer_targets_[draw_layer_depth].framebuffer);
                glBlitFramebuffer(0, 0, layer_width_, layer_height_,
                                  0, 0, layer_width_, layer_height_,
                                  GL_COLOR_BUFFER_BIT, GL_NEAREST);
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
                if (scope.filter)
                    execute_layer_filter(layer_targets_[draw_layer_depth],
                                         layer_filter_parameters_[scope.filter_index]);
#endif
                const bool parent_is_layer = draw_layer_depth != 0;
                if (parent_is_layer)
                    glBindFramebuffer(GL_FRAMEBUFFER,
                                      layer_targets_[draw_layer_depth - 1U].msaa_framebuffer);
                else
                {
                    glBindFramebuffer(GL_DRAW_FRAMEBUFFER,
                                      static_cast<GLuint>(parent_draw_framebuffer));
                    glBindFramebuffer(GL_READ_FRAMEBUFFER,
                                      static_cast<GLuint>(parent_read_framebuffer));
                }
                glViewport(0, 0, _width, _height);
                if (scope.parent_scissor)
                {
                    glEnable(GL_SCISSOR_TEST);
                    glScissor(scope.parent_scissor_box[0], scope.parent_scissor_box[1],
                              scope.parent_scissor_box[2], scope.parent_scissor_box[3]);
                }
                else
                    glDisable(GL_SCISSOR_TEST);
                convex_mask_active = scope.parent_convex;
                if (scope.parent_convex)
                {
                    glEnable(GL_STENCIL_TEST);
                    glStencilMask(0x00);
                    glStencilFunc(GL_EQUAL, static_cast<GLint>(clip_stencil_bit),
                                  clip_stencil_bit);
                    glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
                }
                else
                {
                    glDisable(GL_STENCIL_TEST);
                    glStencilMask(0xff);
                }
                glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

                // The texture is already associated RGBA. Apply the group
                // opacity once to all channels, then use a ONE RGB source factor.
                // Keep the destination's existing alpha contract.
                const GLenum destination_alpha = capture || parent_is_layer
                    ? GL_ONE_MINUS_SRC_ALPHA : GL_ONE;
                glBlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ONE,
                                    destination_alpha);
                GLint previous_active = 0, previous_texture = 0;
                glGetIntegerv(GL_ACTIVE_TEXTURE, &previous_active);
                glActiveTexture(GL_TEXTURE0);
                glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_texture);
                glBindTexture(GL_TEXTURE_2D, layer_targets_[draw_layer_depth].texture);
                glUseProgram(layer_program_);
                glUniform1i(layer_source_location_, 0);
                glUniform1f(layer_opacity_location_, scope.opacity);
                if (local_layer_region_)
                {
                    const auto tile = local_layer_region_->allocation;
                    const auto out = local_layer_region_->output;
                    glUniform2i(layer_origin_location_, tile.x0, _height - tile.y1);
                    glViewport(out.x0, _height - out.y1, out.x1 - out.x0, out.y1 - out.y0);
                }
                else
                    glUniform2i(layer_origin_location_, 0, 0);
                glBindVertexArray(vertex_array_object);
                glDrawArrays(GL_TRIANGLES, 0, 3);
                glViewport(0, 0, _width, _height);
                glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(previous_texture));
                glActiveTexture(static_cast<GLenum>(previous_active));
                glUseProgram(shaderProgram);
                glBindBufferBase(GL_UNIFORM_BUFFER, renderer_uniform_binding, storageBuffer);
                glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE,
                                    destination_alpha);
                continue;
            }
            if (impl->draw_call_indices[i].type == ContextImplGl::draw_call_type::COLOR)
            {
                const auto key = rhi::PipelineKey::unpack(command.pipeline);
                if (key.shader.generation &&
                    !(use_uniform_rects_ && key.vertex_layout == rhi::VertexLayout::AnalyticInstance))
                    draw_primitive(command, key);
                else
                    draw_uniform_range(*impl, command.first_instance, command.instance_count);
            }
            else if (impl->draw_call_indices[i].type == ContextImplGl::draw_call_type::PATH)
            {
                const ContextImplGl::path_draw& path =
                    impl->path_draws[impl->draw_call_indices[i].path_index];
                const int path_uniform_count = path.mask_count + 1;
                const bool path_fits_upload =
                    path_uniform_count <= impl->MAX_UNIFORM_RECT_PER_BLOCK_COUNT;
                if (path_fits_upload && i > uploaded_path_last_call)
                {
                    int upload_count = path_uniform_count;
                    uploaded_path_first = path.instance_index;
                    uploaded_path_last_call = i;
                    for (int next_call = i + 1;
                         next_call < static_cast<int>(impl->draw_call_indices.size());
                         ++next_call)
                    {
                        const ContextImplGl::draw_call_chain& next_chain =
                            impl->draw_call_indices[static_cast<std::size_t>(next_call)];
                        if (next_chain.type != ContextImplGl::draw_call_type::PATH)
                            break;
                        const ContextImplGl::path_draw& next_path =
                            impl->path_draws[static_cast<std::size_t>(next_chain.path_index)];
                        const int next_count = next_path.mask_count + 1;
                        if (next_path.instance_index != uploaded_path_first + upload_count ||
                            next_count > impl->MAX_UNIFORM_RECT_PER_BLOCK_COUNT - upload_count)
                            break;
                        upload_count += next_count;
                        uploaded_path_last_call = next_call;
                    }
                    upload_uniform_range(*impl, uploaded_path_first, upload_count);
                }
                submit_path(*impl, {static_cast<std::uint32_t>(path.instance_index),
                                    static_cast<std::uint32_t>(path.mask_count), path.even_odd},
                            convex_mask_active, path_fits_upload ? uploaded_path_first : -1);
            }
            else if (impl->draw_call_indices[i].type == ContextImplGl::draw_call_type::PATH_ERODE)
            {
                const auto& path = impl->path_erode_draws[impl->draw_call_indices[i].path_index];
                frontend::PathDraw draw{static_cast<std::uint32_t>(path.instance_index),
                                        static_cast<std::uint32_t>(path.base_mask_count), path.even_odd};
                draw.erosion_mask_count = path.erosion_mask_count;
                draw.erosion_sample_count = path.sample_count;
                submit_path(*impl, draw, convex_mask_active);
            }
            else if (impl->draw_call_indices[i].type == ContextImplGl::draw_call_type::PATH_INSET)
            {
                const auto& path = impl->path_inset_draws[impl->draw_call_indices[i].path_index];
                frontend::PathDraw draw{static_cast<std::uint32_t>(path.instance_index),
                                        static_cast<std::uint32_t>(path.original_mask_count), path.original_even_odd};
                draw.inset_sample_count = path.sample_count;
                draw.shifted_base_count = path.shifted_base_count;
                draw.shifted_extra_count = path.shifted_extra_count;
                draw.shifted_even_odd = path.shifted_even_odd;
                submit_path(*impl, draw, convex_mask_active);
            }
            else if (impl->draw_call_indices[i].type == ContextImplGl::draw_call_type::SCISSOR)
            {
                // std::cout << i + 1 << " CALL TYPE: SCISSOR\n";
                ContextImplGl::scissor_primitive sp =
                    impl->scissor_primitives[impl->draw_call_indices[i].scissor_index];
                glDisable(GL_STENCIL_TEST);
                glEnable(GL_SCISSOR_TEST);
                if (local_layer_region_ && draw_layer_depth != 0U)
                {
                    const LayerPixelRect rect{sp.x, _height - sp.y - sp.height,
                                              sp.x + sp.width, _height - sp.y};
                    set_local_layer_scissor(detail::intersect_layer_rect(rect, local_layer_region_->capture));
                }
                else
                    glScissor(sp.x, sp.y, sp.width, sp.height);
                convex_mask_active = false;
            }
            else if (impl->draw_call_indices[i].type ==
                     ContextImplGl::draw_call_type::CONVEX_MASK)
            {
                const ContextImplGl::convex_mask_draw& mask =
                    impl->convex_mask_draws[impl->draw_call_indices[i].path_index];
                if (local_layer_region_ && draw_layer_depth != 0U)
                    set_local_layer_scissor(local_layer_region_->capture);
                else
                    glDisable(GL_SCISSOR_TEST);
                glEnable(GL_STENCIL_TEST);
                glStencilMask(clip_stencil_bit);
                glClear(GL_STENCIL_BUFFER_BIT);
                glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
                glStencilFunc(GL_ALWAYS, static_cast<GLint>(clip_stencil_bit),
                              clip_stencil_bit);
                glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
                draw_uniform_range(*impl, mask.instance_index, mask.triangle_count);
                glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
                glStencilMask(0x00);
                glStencilFunc(GL_EQUAL, static_cast<GLint>(clip_stencil_bit),
                              clip_stencil_bit);
                glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
                convex_mask_active = true;
            }
            else if (impl->draw_call_indices[i].type ==
                     ContextImplGl::draw_call_type::SCISSOR_CLEAR)
            {
                // std::cout << i + 1 << " CALL TYPE: SCISSOR_CLEAR\n";
                if (local_layer_region_ && draw_layer_depth != 0U)
                    set_local_layer_scissor(local_layer_region_->capture);
                else
                    glDisable(GL_SCISSOR_TEST);
                glDisable(GL_STENCIL_TEST);
                convex_mask_active = false;
            }
        }

        if (has_layers)
        {
            // Layer frames begin and end at a full-frame boundary; recorded
            // parent clipping has already been applied in paint order.
            glDisable(GL_SCISSOR_TEST);
            glDisable(GL_STENCIL_TEST);
            glStencilMask(0xff);
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        }
        impl->clear_draw_queue();

        glFlush();
    }

    void ContextImplGl::present_frame()
    {
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        shader_resources->require_owner_thread();
#endif
        ContextImplGl* impl = getImpl(this);
        if (!impl->rendering || impl->headless)
            return;

        //std::cout << " TOTAL COLOR UNITS: " << impl->storage.size() << "\n";

        if (impl->_presentation == detail::GlPresentationMode::HostManaged)
            impl->_host.swap_buffers(impl->_host.user_data);

        reset_transient_path_resources();
        impl->rendering = false;
    }

    std::vector<std::uint8_t> ContextImplGl::read_pixels()
    {
        int width = 0;
        int height = 0;
        _host.framebuffer_size(_host.user_data, &width, &height);
        if (width <= 0 || height <= 0)
        {
            throw std::runtime_error("cannot read pixels from an empty OpenGL framebuffer");
        }
        const auto pixel_count = static_cast<std::size_t>(width) *
                                 static_cast<std::size_t>(height);
        if (pixel_count > std::numeric_limits<std::size_t>::max() / 4U)
        {
            throw std::overflow_error("OpenGL readback size overflow");
        }
        std::vector<std::uint8_t> pixels(pixel_count * 4U);
        if (_host.make_current != nullptr)
            _host.make_current(_host.user_data);
        if (_target_alpha == TargetAlphaMode::PremultipliedSourceOver)
            validate_capture_target();
        glFinish();
        glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        return pixels;
    }

    void ContextImplGl::resize_context(int width, int height)
    {
        ContextImplGl* impl = getImpl(this);
        if (width < 0 || height < 0)
            throw std::invalid_argument("OpenGL framebuffer dimensions must be non-negative");
        if (_target_alpha == TargetAlphaMode::PremultipliedSourceOver)
        {
            if (width != _width || height != _height)
                throw std::logic_error("Borrowed capture target extent is fixed");
            return;
        }
        if ((layer_count_ != 0 || (rendering && layer_target_count_ != 0)) &&
            (width != _width || height != _height))
            throw std::logic_error("Cannot resize with a recorded or open layer frame");
        impl->dirty = true;
        if (width == 0 || height == 0)
        {
            impl->headless = true;
            impl->clear_draw_queue();
            reset_transient_path_resources();
            if (_host.make_current != nullptr)
                _host.make_current(_host.user_data);
            release_layer_targets();
            glFinish();
            storage.shrink_to_fit();
            draw_call_indices.shrink_to_fit();
            path_draws.shrink_to_fit();
            path_erode_draws.shrink_to_fit();
            path_inset_draws.shrink_to_fit();
            convex_mask_draws.shrink_to_fit();
            scissor_primitives.shrink_to_fit();
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
            image_material_draws.shrink_to_fit();
            image_parameter_bytes.shrink_to_fit();
#endif
        }
        else
        {
            int framebuffer_width = 0;
            int framebuffer_height = 0;
            _host.framebuffer_size(_host.user_data, &framebuffer_width, &framebuffer_height);
            if ((layer_count_ != 0 || (rendering && layer_target_count_ != 0)) &&
                (framebuffer_width != _width || framebuffer_height != _height))
                throw std::logic_error("Layer frame host extent changed before frame close");
            impl->headless = framebuffer_width == 0 || framebuffer_height == 0;
            if (!impl->headless)
            {
                impl->_width = framebuffer_width;
                impl->_height = framebuffer_height;
                glViewport(0, 0, framebuffer_width, framebuffer_height);
            }
        }
    }

    void ContextImplGl::set_vsync(bool enabled)
    {
        if (_presentation == detail::GlPresentationMode::External)
            throw std::logic_error("external OpenGL presentation owns swap interval state");
        _host.make_current(_host.user_data);
        _host.set_swap_interval(_host.user_data, enabled ? 1 : 0);
    }

    Image& ContextImplGl::create_image(const std::string& file_path, ImageConfig config)
    {
        if (_owned_images.size() >= _resource_limits.max_images)
        {
            throw std::length_error("gCanvas image limit reached");
        }
        auto owned = std::make_unique<ImageImplGl>(file_path, config);
        Image& image = *owned;
        register_image(&image);
        return own_image(std::move(owned));
    }

    Image& ContextImplGl::create_image(int width, int height, int components,
                                           const unsigned char* data, std::size_t size,
                                           ImageConfig config)
    {
        if (_owned_images.size() >= _resource_limits.max_images)
        {
            throw std::length_error("gCanvas image limit reached");
        }
        auto owned =
            std::make_unique<ImageImplGl>(width, height, components, data, size, config);
        Image& image = *owned;
        register_image(&image);
        return own_image(std::move(owned));
    }

    Font& ContextImplGl::create_font(const std::string& file_path)
    {
        if (_owned_fonts.size() >= _resource_limits.max_fonts)
        {
            throw std::length_error("gCanvas font limit reached");
        }
        auto owned = std::make_unique<FontImplGl>(file_path);
        Font& font = *owned;
        register_font(&font);
        return own_font(std::move(owned));
    }

    Font& ContextImplGl::create_font(const unsigned char* buffer, std::size_t size)
    {
        if (_owned_fonts.size() >= _resource_limits.max_fonts)
        {
            throw std::length_error("gCanvas font limit reached");
        }
        auto owned = std::make_unique<FontImplGl>(buffer, size);
        Font& font = *owned;
        register_font(&font);
        return own_font(std::move(owned));
    }

    int ContextImplGl::frame_sampler(ImageImplGl& image)
    {
        if (!texture_batches.empty())
        {
            auto& batch = texture_batches.back();
            const auto end = batch.images.begin() + batch.count;
            const auto found = std::find(batch.images.begin(), end, &image);
            if (found != end)
                return static_cast<int>(found - batch.images.begin());
            if (batch.count < shader_texture_array_size)
            {
                batch.images[batch.count] = &image;
                return batch.count++;
            }
        }

        // Split the draw queue at this instance so earlier draws keep their bindings.
        texture_batches.push_back({{&image}, 1});
        draw_call_indices.push_back({static_cast<int>(storage.size()), -1, TEXTURE_BATCH});
        current_type = UNSET;
        current_color_call_cnt = 0;
        return 0;
    }

    void ContextImplGl::register_image(Image* image)
    {
        auto& impl = static_cast<ImageImplGl&>(*image);
        if (_host.make_current != nullptr)
            _host.make_current(_host.user_data);
        if (!impl._uploaded)
            impl.upload();
    }

    void ContextImplGl::register_font(Font* font)
    {
        auto& impl = static_cast<FontImplGl&>(*font);
        if (impl._uploaded)
            return;
        if (_host.make_current != nullptr)
            _host.make_current(_host.user_data);
        impl.upload();
    }

    void ContextImplGl::update_image(Image* image)
    {
        if (_host.make_current != nullptr)
            _host.make_current(_host.user_data);
        auto* img = static_cast<ImageImplGl*>(image);
        bool sampled = std::any_of(texture_batches.begin(), texture_batches.end(),
                                   [img](const texture_batch& batch) {
                                       const auto end = batch.images.begin() + batch.count;
                                       return std::find(batch.images.begin(), end, img) != end;
                                   });
#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
        sampled |= std::any_of(image_material_draws.begin(), image_material_draws.end(),
                               [img](const auto& draw) { return draw.image == img; });
#endif
        if (!sampled)
        {
            img->upload_update();
            return;
        }

        // Keep all preceding draws on the original texture. Publish the new
        // name only after both the upload and ownership transfer succeeded.
        auto replacement = std::make_unique<ImageImplGl>(
            img->get_width(), img->get_height(), img->get_channels(), img->pixels().data(),
            img->pixels().size(), img->config());
        replacement->upload();
        image_versions_.push_back(std::move(replacement));
        auto* previous = image_versions_.back().get();
        std::swap(previous->_image, img->_image);
        for (auto& batch : texture_batches)
            std::replace(batch.images.begin(), batch.images.begin() + batch.count, img, previous);
#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
        for (auto& draw : image_material_draws)
            if (draw.image == img)
                draw.image = previous;
#endif
    }

    void ContextImplGl::prepare()
    {
        
        _default_font = &create_font(default_font.data(), default_font.size());
        if (_font == nullptr)
        {
            set_font(*_default_font);
        }
        
        ContextImplGl* impl = getImpl(this);
        
        impl->configure_surface();
        impl->create_vertex_array();
        //impl->create_storage_buffer();
        impl->create_uniform_buffer();


        glUseProgram(impl->shaderProgram);
        for (int i = 0; i < shader_texture_array_size; ++i)
        {
            const std::string name = "textures[" + std::to_string(i) + "]";
            glUniform1i(glGetUniformLocation(impl->shaderProgram, name.c_str()), i);
        }
    }

    void ContextImplGl::submit_path_geometry(const detail::PathGeometry& geometry)
    {
        if (headless)
            return;
        ContextImplGl* impl = getImpl(this);
        const std::size_t required = geometry.mask_quads.size() + 1U;
        if (required > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
            impl->storage.size() >
                static_cast<std::size_t>(std::numeric_limits<int>::max()) - required)
            throw std::length_error("OpenGL path command index limit reached");

        int sampler_index = -1;
        if (geometry.paint_image != nullptr)
            sampler_index = frame_sampler(
                static_cast<ImageImplGl&>(*geometry.paint_image));
        else if (geometry.raster_paint.type() != Paint::Type::None)
        {
            Image& texture = acquire_cached_path_paint_texture(
                geometry.raster_paint,
                vec2(geometry.raster_minimum.x, geometry.raster_minimum.y),
                vec2(geometry.raster_maximum.x, geometry.raster_maximum.y));
            sampler_index = frame_sampler(static_cast<ImageImplGl&>(texture));
        }
        else if (!geometry.paint_pixels.empty())
        {
            Image& texture = acquire_path_paint_texture(geometry.paint_pixels);
            sampler_index = frame_sampler(static_cast<ImageImplGl&>(texture));
        }
        const int first = static_cast<int>(impl->storage.size());
        for (const detail::MeshQuad& quad : geometry.mask_quads)
            impl->storage.push_back(path_uniform(quad, _width, _height,
                                                 color(255, 255, 255, 255)));
        impl->storage.push_back(path_uniform(geometry.paint_quad, _width, _height,
                                             geometry.solid_color, sampler_index,
                                             geometry.paint_uv_min, geometry.paint_uv_max));
        const int path_index = static_cast<int>(impl->path_draws.size());
        impl->path_draws.push_back(
            {first, static_cast<int>(geometry.mask_quads.size()),
             geometry.mask_mode == detail::PathMaskMode::EvenOdd});
        impl->draw_call_indices.push_back({first, -1, ContextImplGl::PATH, path_index});
        impl->current_type = ContextImplGl::PATH;
        impl->current_color_call_cnt = 0;
    }

    void ContextImplGl::draw_tessellated_path_blur(
        const Path& path, const Paint& paint, float line_width,
        const ShadowKernel& kernel, float source_alpha, const Transform& transform)
    {
        ContextImplGl* impl = getImpl(this);
        const Transform device_transform =
            Transform::scaling(impl->_metrics.scale_x * impl->_metrics.dpi_scale,
                               impl->_metrics.scale_y * impl->_metrics.dpi_scale) *
            Transform::translation(impl->_metrics.offset_x, impl->_metrics.offset_y) * transform;
        detail::PathGeometry geometry = detail::tessellate_path(
            path, paint, device_transform, line_width,
            _resource_limits.max_path_mesh_quads,
            _resource_limits.path_paint_texture_size);
        if (geometry.mask_quads.empty() || kernel.count == 0)
            return;

        const std::size_t per_sample = geometry.mask_quads.size() + 1U;
        if (kernel.count > (std::numeric_limits<std::size_t>::max)() / per_sample)
            throw std::overflow_error("OpenGL blur path command size overflow");
        const std::size_t required = kernel.count * per_sample;
        if (required > _resource_limits.max_blur_commands)
            throw std::length_error("OpenGL blur path command limit reached");
        if (required > static_cast<std::size_t>((std::numeric_limits<int>::max)()) ||
            impl->storage.size() >
                static_cast<std::size_t>((std::numeric_limits<int>::max)()) - required)
            throw std::length_error("OpenGL blur path command index limit reached");
        const std::size_t index_capacity =
            static_cast<std::size_t>((std::numeric_limits<int>::max)());
        reserve_geometric(impl->storage, impl->storage.size() + required, index_capacity);
        reserve_geometric(impl->path_draws, impl->path_draws.size() + kernel.count,
                          index_capacity);
        reserve_geometric(impl->draw_call_indices,
                          impl->draw_call_indices.size() + kernel.count,
                          index_capacity);

        int sampler_index = -1;
        if (geometry.paint_image != nullptr)
            sampler_index = frame_sampler(
                static_cast<ImageImplGl&>(*geometry.paint_image));
        else if (geometry.raster_paint.type() != Paint::Type::None)
        {
            Image& texture = acquire_cached_path_paint_texture(
                geometry.raster_paint,
                vec2(geometry.raster_minimum.x, geometry.raster_minimum.y),
                vec2(geometry.raster_maximum.x, geometry.raster_maximum.y));
            sampler_index = frame_sampler(static_cast<ImageImplGl&>(texture));
        }
        else if (!geometry.paint_pixels.empty())
        {
            Image& texture = acquire_path_paint_texture(geometry.paint_pixels);
            sampler_index = frame_sampler(static_cast<ImageImplGl&>(texture));
        }

        const bool solid = sampler_index < 0;
        const float metric_x = impl->_metrics.scale_x * impl->_metrics.dpi_scale;
        const float metric_y = impl->_metrics.scale_y * impl->_metrics.dpi_scale;
        const float ndc_scale_x = 2.0f / static_cast<float>(_width);
        const float ndc_scale_y = 2.0f / static_cast<float>(_height);
        // The first sample is the frame-owned template. Later samples remain O(quads) but
        // reuse its normalized uniforms instead of repeating mesh-to-NDC conversion.
        const int template_first = static_cast<int>(impl->storage.size());
        float template_offset_x = 0.0f;
        float template_offset_y = 0.0f;
        for (std::size_t sample_index = 0; sample_index < kernel.count; ++sample_index)
        {
            const ShadowSample& sample = kernel.samples[sample_index];
            const float ndc_offset_x = sample.x * metric_x * ndc_scale_x;
            const float ndc_offset_y = sample.y * metric_y * ndc_scale_y;
            const int first = static_cast<int>(impl->storage.size());
            if (sample_index == 0U)
            {
                template_offset_x = ndc_offset_x;
                template_offset_y = ndc_offset_y;
                for (const detail::MeshQuad& quad : geometry.mask_quads)
                {
                    uniform_rect uniform =
                        path_uniform(quad, _width, _height, color(255, 255, 255, 255));
                    shift_uniform_vertices(uniform, ndc_offset_x, ndc_offset_y);
                    impl->storage.push_back(uniform);
                }
            }
            else
            {
                const float shift_x = ndc_offset_x - template_offset_x;
                const float shift_y = ndc_offset_y - template_offset_y;
                for (std::size_t mask_index = 0; mask_index < geometry.mask_quads.size();
                     ++mask_index)
                {
                    uniform_rect uniform =
                        impl->storage[static_cast<std::size_t>(template_first) + mask_index];
                    shift_uniform_vertices(uniform, shift_x, shift_y);
                    impl->storage.push_back(uniform);
                }
            }

            const float multiplier = source_alpha > 0.0f
                ? (std::min)(1.0f, sample.alpha / source_alpha)
                : 0.0f;
            const color paint_color = solid
                ? color(geometry.solid_color.rf(), geometry.solid_color.gf(),
                        geometry.solid_color.bf(), sample.alpha)
                : color(1.0f, 1.0f, 1.0f, multiplier);
            uniform_rect paint_uniform = sample_index == 0U
                ? path_uniform(geometry.paint_quad, _width, _height, paint_color,
                               sampler_index, geometry.paint_uv_min, geometry.paint_uv_max)
                : impl->storage[static_cast<std::size_t>(template_first) +
                                geometry.mask_quads.size()];
            shift_uniform_vertices(paint_uniform,
                                   sample_index == 0U
                                       ? ndc_offset_x
                                       : ndc_offset_x - template_offset_x,
                                   sample_index == 0U
                                       ? ndc_offset_y
                                       : ndc_offset_y - template_offset_y);
            paint_uniform.color = paint_color;
            impl->storage.push_back(paint_uniform);
            const int path_index = static_cast<int>(impl->path_draws.size());
            impl->path_draws.push_back(
                {first, static_cast<int>(geometry.mask_quads.size()),
                 geometry.mask_mode == detail::PathMaskMode::EvenOdd});
            impl->draw_call_indices.push_back(
                {first, -1, ContextImplGl::PATH, path_index});
        }
        impl->current_type = ContextImplGl::PATH;
        impl->current_color_call_cnt = 0;
    }

    void ContextImplGl::draw_tessellated_path_inset_shadow(
        const Path& path, float line_width, float offset_x, float offset_y,
        const ShadowKernel& kernel, float dilation_radius, const Transform& transform)
    {
        ContextImplGl* impl = getImpl(this);
        const Transform device_transform =
            Transform::scaling(impl->_metrics.scale_x * impl->_metrics.dpi_scale,
                               impl->_metrics.scale_y * impl->_metrics.dpi_scale) *
            Transform::translation(impl->_metrics.offset_x, impl->_metrics.offset_y) * transform;
        detail::PathGeometry geometry = detail::tessellate_path(
            path, Paint::solid(_fill_color), device_transform, line_width,
            _resource_limits.max_path_mesh_quads, _resource_limits.path_paint_texture_size);
        if (geometry.mask_quads.empty() || kernel.count == 0)
            return;

        detail::PathGeometry dilation_geometry;
        if (dilation_radius > 0.0f)
        {
            dilation_geometry = detail::tessellate_path(
                path, Paint::solid(_fill_color), device_transform,
                line_width > 0.0f ? line_width + dilation_radius * 2.0f
                                  : dilation_radius * 2.0f,
                _resource_limits.max_path_mesh_quads,
                _resource_limits.path_paint_texture_size);
        }

        const std::size_t mask_count = geometry.mask_quads.size();
        const bool replace_shifted_base = line_width > 0.0f && dilation_radius > 0.0f;
        const std::size_t shifted_base_count = replace_shifted_base
            ? dilation_geometry.mask_quads.size()
            : mask_count;
        const std::size_t shifted_extra_count =
            line_width == 0.0f ? dilation_geometry.mask_quads.size() : 0U;
        const std::size_t shifted_mask_count = shifted_base_count + shifted_extra_count;
        const std::size_t per_sample = shifted_mask_count + 1U;
        if (kernel.count > (std::numeric_limits<std::size_t>::max() - mask_count) /
                               per_sample)
            throw std::overflow_error("OpenGL inset path command size overflow");
        const std::size_t required = mask_count + kernel.count * per_sample;
        if (required > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
            impl->storage.size() >
                static_cast<std::size_t>(std::numeric_limits<int>::max()) - required)
            throw std::length_error("OpenGL inset path command index limit reached");

        const std::size_t index_capacity =
            static_cast<std::size_t>((std::numeric_limits<int>::max)());
        reserve_geometric(impl->storage, impl->storage.size() + required, index_capacity);

        const int first = static_cast<int>(impl->storage.size());
        for (const detail::MeshQuad& quad : geometry.mask_quads)
            impl->storage.push_back(path_uniform(quad, _width, _height,
                                                 color(255, 255, 255, 255)));

        const color base = _fill_color;
        const float metric_x = impl->_metrics.scale_x * impl->_metrics.dpi_scale;
        const float metric_y = impl->_metrics.scale_y * impl->_metrics.dpi_scale;
        for (std::size_t sample_index = 0; sample_index < kernel.count; ++sample_index)
        {
            const ShadowSample& sample = kernel.samples[sample_index];
            const float shift_x = (offset_x + sample.x) * metric_x;
            const float shift_y = (offset_y + sample.y) * metric_y;
            const std::vector<detail::MeshQuad>& shifted_base = replace_shifted_base
                ? dilation_geometry.mask_quads
                : geometry.mask_quads;
            for (const detail::MeshQuad& source : shifted_base)
            {
                detail::MeshQuad shifted = source;
                for (detail::MeshPoint& point : shifted.vertices)
                {
                    point.x += shift_x;
                    point.y += shift_y;
                }
                impl->storage.push_back(path_uniform(shifted, _width, _height,
                                                     color(255, 255, 255, 255)));
            }
            if (shifted_extra_count > 0U)
            {
                for (const detail::MeshQuad& source : dilation_geometry.mask_quads)
                {
                    detail::MeshQuad shifted = source;
                    for (detail::MeshPoint& point : shifted.vertices)
                    {
                        point.x += shift_x;
                        point.y += shift_y;
                    }
                    impl->storage.push_back(path_uniform(
                        shifted, _width, _height, color(255, 255, 255, 255)));
                }
            }
            impl->storage.push_back(path_uniform(
                geometry.paint_quad, _width, _height,
                color(base.rf(), base.gf(), base.bf(), sample.alpha)));
        }

        const int inset_index = static_cast<int>(impl->path_inset_draws.size());
        impl->path_inset_draws.push_back(
            {first, static_cast<int>(mask_count), static_cast<int>(shifted_base_count),
             static_cast<int>(shifted_extra_count), static_cast<int>(kernel.count),
             geometry.mask_mode == detail::PathMaskMode::EvenOdd,
             !replace_shifted_base && geometry.mask_mode == detail::PathMaskMode::EvenOdd});
        impl->draw_call_indices.push_back(
            {first, -1, ContextImplGl::PATH_INSET, inset_index});
        impl->current_type = ContextImplGl::PATH_INSET;
        impl->current_color_call_cnt = 0;
    }

    void ContextImplGl::draw_tessellated_path_eroded_shadow(
        const Path& path, float erosion_radius, const ShadowKernel& kernel,
        const Transform& transform)
    {
        ContextImplGl* impl = getImpl(this);
        const Transform device_transform =
            Transform::scaling(impl->_metrics.scale_x * impl->_metrics.dpi_scale,
                               impl->_metrics.scale_y * impl->_metrics.dpi_scale) *
            Transform::translation(impl->_metrics.offset_x, impl->_metrics.offset_y) * transform;
        detail::PathGeometry base = detail::tessellate_path(
            path, Paint::solid(_fill_color), device_transform, 0.0f,
            _resource_limits.max_path_mesh_quads, _resource_limits.path_paint_texture_size);
        detail::PathGeometry boundary = detail::tessellate_path(
            path, Paint::solid(_fill_color), device_transform, erosion_radius * 2.0f,
            _resource_limits.max_path_mesh_quads, _resource_limits.path_paint_texture_size);
        if (base.mask_quads.empty() || boundary.mask_quads.empty() || kernel.count == 0)
            return;

        const std::size_t per_sample =
            base.mask_quads.size() + boundary.mask_quads.size() + 1U;
        if (kernel.count > std::numeric_limits<std::size_t>::max() / per_sample)
            throw std::overflow_error("OpenGL eroded path command size overflow");
        const std::size_t required = kernel.count * per_sample;
        if (required > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
            impl->storage.size() >
                static_cast<std::size_t>(std::numeric_limits<int>::max()) - required)
            throw std::length_error("OpenGL eroded path command index limit reached");

        const std::size_t index_capacity =
            static_cast<std::size_t>((std::numeric_limits<int>::max)());
        reserve_geometric(impl->storage, impl->storage.size() + required, index_capacity);

        const int first = static_cast<int>(impl->storage.size());
        const color base_color = _fill_color;
        const float metric_x = impl->_metrics.scale_x * impl->_metrics.dpi_scale;
        const float metric_y = impl->_metrics.scale_y * impl->_metrics.dpi_scale;
        const float ndc_scale_x = 2.0f / static_cast<float>(_width);
        const float ndc_scale_y = 2.0f / static_cast<float>(_height);
        float template_offset_x = 0.0f;
        float template_offset_y = 0.0f;
        for (std::size_t sample_index = 0; sample_index < kernel.count; ++sample_index)
        {
            const ShadowSample& sample = kernel.samples[sample_index];
            const float ndc_offset_x = sample.x * metric_x * ndc_scale_x;
            const float ndc_offset_y = sample.y * metric_y * ndc_scale_y;
            if (sample_index == 0U)
            {
                template_offset_x = ndc_offset_x;
                template_offset_y = ndc_offset_y;
                const auto append_uniform = [&](const detail::MeshQuad& source) {
                    uniform_rect uniform = path_uniform(
                        source, _width, _height, color(255, 255, 255, 255));
                    shift_uniform_vertices(uniform, ndc_offset_x, ndc_offset_y);
                    impl->storage.push_back(uniform);
                };
                for (const detail::MeshQuad& quad : base.mask_quads)
                    append_uniform(quad);
                for (const detail::MeshQuad& quad : boundary.mask_quads)
                    append_uniform(quad);
            }
            else
            {
                const float shift_x = ndc_offset_x - template_offset_x;
                const float shift_y = ndc_offset_y - template_offset_y;
                const std::size_t mask_count =
                    base.mask_quads.size() + boundary.mask_quads.size();
                for (std::size_t mask_index = 0; mask_index < mask_count; ++mask_index)
                {
                    uniform_rect uniform =
                        impl->storage[static_cast<std::size_t>(first) + mask_index];
                    shift_uniform_vertices(uniform, shift_x, shift_y);
                    impl->storage.push_back(uniform);
                }
            }
            const std::size_t paint_template_index =
                static_cast<std::size_t>(first) + base.mask_quads.size() +
                boundary.mask_quads.size();
            uniform_rect paint_uniform = sample_index == 0U
                ? path_uniform(base.paint_quad, _width, _height,
                               color(base_color.rf(), base_color.gf(), base_color.bf(),
                                     sample.alpha))
                : impl->storage[paint_template_index];
            shift_uniform_vertices(
                paint_uniform,
                sample_index == 0U ? ndc_offset_x : ndc_offset_x - template_offset_x,
                sample_index == 0U ? ndc_offset_y : ndc_offset_y - template_offset_y);
            paint_uniform.color = color(base_color.rf(), base_color.gf(), base_color.bf(),
                                        sample.alpha);
            impl->storage.push_back(paint_uniform);
        }
        const int path_index = static_cast<int>(impl->path_erode_draws.size());
        impl->path_erode_draws.push_back(
            {first, static_cast<int>(base.mask_quads.size()),
             static_cast<int>(boundary.mask_quads.size()), static_cast<int>(kernel.count),
             base.mask_mode == detail::PathMaskMode::EvenOdd});
        impl->draw_call_indices.push_back(
            {first, -1, ContextImplGl::PATH_ERODE, path_index});
        impl->current_type = ContextImplGl::PATH_ERODE;
        impl->current_color_call_cnt = 0;
    }

    void ContextImplGl::queue_color_call()
    {
        // Start new color sequence
        if (current_type != COLOR || current_color_call_cnt >= MAX_UNIFORM_RECT_PER_BLOCK_COUNT)
        {
            draw_call_indices.push_back({(int)storage.size() - 1, -1, ContextImplGl::COLOR});
            current_color_call_cnt = 1;
            current_type = COLOR;
        }
        else
        {
            current_color_call_cnt++;
        } 
    }

    void ContextImplGl::clear_draw_queue() noexcept
    {
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        image_material_draws.clear();
        image_parameter_bytes.clear();
        layer_filter_parameters_.clear();
#endif
        storage.clear();
        texture_batches.clear();
        image_versions_.clear();
        draw_call_indices.clear();
        path_draws.clear();
        path_erode_draws.clear();
        path_inset_draws.clear();
        convex_mask_draws.clear();
        scissor_primitives.clear();
        current_color_call_cnt = 0;
        current_type = ContextImplGl::UNSET;
        layer_count_ = layer_work_units_ = 0;
        layer_needs_filter_ = false;
        layer_depth_ = layer_peak_depth_ = 0;
        queued_layer_width_ = queued_layer_height_ = 0;
        local_layer_region_.reset();
    }

    /* ------------------------ PRIVATE IMPLEMENTATION ------------------------ */

    

    void ContextImplGl::set_local_layer_scissor(LayerPixelRect area) const
    {
        const auto tile = local_layer_region_->allocation;
        glEnable(GL_SCISSOR_TEST);
        if (area.empty())
            glScissor(0, 0, 0, 0);
        else
            glScissor(area.x0 - tile.x0, tile.y1 - area.y1,
                      area.x1 - area.x0, area.y1 - area.y0);
    }

    void ContextImplGl::destroy_layer_target(layer_target& target) noexcept
    {
        glDeleteFramebuffers(1, &target.msaa_framebuffer);
        glDeleteRenderbuffers(1, &target.msaa_color);
        glDeleteRenderbuffers(1, &target.msaa_stencil);
        glDeleteFramebuffers(1, &target.framebuffer);
        glDeleteTextures(1, &target.texture);
        target = {};
    }

    void ContextImplGl::release_layer_targets() noexcept
    {
        for (std::size_t i = 0; i < layer_target_count_; ++i)
            destroy_layer_target(layer_targets_[i]);
        destroy_layer_target(layer_filter_scratch_);
        layer_target_count_ = 0;
        layer_width_ = layer_height_ = 0;
        local_layer_pool_ = false;
    }

    void ContextImplGl::release_layer_target() noexcept
    {
        // GL deletion on the owning current context retains in-flight object
        // references internally. No texture name is exported to the caller.
        release_layer_targets();
        if (layer_program_ != 0)
            glDeleteProgram(layer_program_);
        layer_program_ = 0;
        layer_source_location_ = layer_opacity_location_ = layer_origin_location_ = -1;
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        for (auto& filter : layer_filter_programs_)
        {
            if (filter.program != 0)
                glDeleteProgram(filter.program);
            filter = {};
        }
#endif
    }

#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
    void ContextImplGl::prepare_layer_filter(std::size_t program_index)
    {
        auto& filter = layer_filter_programs_[program_index];
        if (filter.program != 0)
            return;
        const auto target = _backend == Backend::OpenGLES
            ? shader::Target::OpenGLES300 : shader::Target::OpenGL410;
        const auto& asset = *filter.asset;
        const auto& plan = asset.plan(target);
        const std::string prefix = _backend == Backend::OpenGLES
            ? "#version 300 es\nprecision highp float;\nprecision highp int;\n"
            : "#version 410 core\n";
        // Native full-target coverage, existing offline fragment ABI UV.
        // GL410 matches explicitly located stage IO by location. ESSL300
        // uses the compiler-emitted named varying instead.
        const auto vertex = prefix + (_backend == Backend::OpenGLES
            ? std::string{} : std::string{"layout(location = 0) "}) + R"(out vec2 gcanvasUV;
void main() {
    vec2 corner = vec2(gl_VertexID == 1 ? 2.0 : 0.0,
                       gl_VertexID == 2 ? 2.0 : 0.0);
    gl_Position = vec4(corner * 2.0 - 1.0, 0.0, 1.0);
    gcanvasUV = corner;
}
)";
        const auto program = link_shader_program(vertex, asset.payload(target));
        GLint sampler = -1;
        try
        {
            const GLuint block = bind_uniform_block(program, plan.block.name.c_str(), plan.block.binding);
            GLint size = 0, count = 0;
            glGetActiveUniformBlockiv(program, block, GL_UNIFORM_BLOCK_DATA_SIZE, &size);
            glGetProgramiv(program, GL_ACTIVE_UNIFORM_BLOCKS, &count);
            sampler = glGetUniformLocation(program, plan.texture.combined_name.c_str());
            if (size != static_cast<GLint>(plan.block.size) || count != 1 || sampler < 0)
                throw std::runtime_error("Gaussian filter native binding layout mismatch: block bytes=" +
                    std::to_string(size) + ", blocks=" + std::to_string(count) +
                    ", sampler location=" + std::to_string(sampler));
        }
        catch (...)
        {
            glDeleteProgram(program);
            throw;
        }
        filter.program = program;
        filter.source_location = sampler;
    }

    void ContextImplGl::execute_layer_filter(layer_target& source,
                                             const layer_filter_parameters& parameters)
    {
        // A child group is complete. The two replacement passes have
        // disjoint input/output attachments; no parent clip or blend applies.
        GLint active = 0, texture = 0, sampler = 0, uniform = 0, block = 0;
        glGetIntegerv(GL_ACTIVE_TEXTURE, &active);
        glActiveTexture(GL_TEXTURE0);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &texture);
        glGetIntegerv(GL_SAMPLER_BINDING, &sampler);
        glGetIntegerv(GL_UNIFORM_BUFFER_BINDING, &uniform);
        glGetIntegeri_v(GL_UNIFORM_BUFFER_BINDING, 0, &block);
        glBindSampler(0, 0); // private textures own nearest / clamp sampling
        glDisable(GL_SCISSOR_TEST);
        glDisable(GL_STENCIL_TEST);
        glDisable(GL_BLEND);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        glViewport(0, 0, layer_width_, layer_height_);
        glBindVertexArray(vertex_array_object);
        glBindBufferBase(GL_UNIFORM_BUFFER, 0, image_material_buffer);
        const auto pass = [&](const layer_target& input, const layer_target& output,
                              const std::array<std::uint8_t, 48>& bytes, std::size_t size,
                              std::size_t pass_index) {
            glBindFramebuffer(GL_FRAMEBUFFER, output.framebuffer);
            if (local_layer_region_)
            {
                // The output may have contained an earlier pass or a previous
                // frame. Clear ALL texels, then restrict replacement writes.
                glDisable(GL_SCISSOR_TEST);
                glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
                glClear(GL_COLOR_BUFFER_BIT);
                set_local_layer_scissor(local_layer_region_->passes[pass_index].output);
            }
            glBindTexture(GL_TEXTURE_2D, input.texture);
            glBindBuffer(GL_UNIFORM_BUFFER, image_material_buffer);
            glBufferSubData(GL_UNIFORM_BUFFER, 0, static_cast<GLsizeiptr>(size), bytes.data());
            glDrawArrays(GL_TRIANGLES, 0, 3);
        };
        const auto attachment = [&](detail::LayerAttachment which) -> layer_target& {
            return which == detail::LayerAttachment::Layer ? source : layer_filter_scratch_;
        };
        // Execute the admitted ordered pass IR; the layer's immutable blocks
        // and ABI slots were prepared before touching the parent target.
        for (std::size_t i = 0; i < parameters.effect.pass_count; ++i)
        {
            const auto& operation = parameters.effect.passes[i];
            const auto& filter = layer_filter_programs_[detail::layer_program_slot(operation.abi)];
            glUseProgram(filter.program);
            glUniform1i(filter.source_location, 0);
            pass(attachment(operation.input), attachment(operation.output),
                 parameters.blocks[operation.parameter_slot], detail::layer_filter_block_bytes(operation.abi), i);
        }
        // Same-context ordered rendering and texture reads; no CPU wait.
        glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(texture));
        glBindSampler(0, static_cast<GLuint>(sampler));
        glActiveTexture(static_cast<GLenum>(active));
        glBindBufferBase(GL_UNIFORM_BUFFER, 0, static_cast<GLuint>(block));
        glBindBuffer(GL_UNIFORM_BUFFER, static_cast<GLuint>(uniform));
        glEnable(GL_BLEND);
#if defined(GCANVAS_GL_DESKTOP) && defined(GL_MULTISAMPLE)
        glEnable(GL_MULTISAMPLE);
#endif
        // LAYER_END restores parent target, scissor/stencil, program and blend.
    }
#endif

    void ContextImplGl::prepare_layer_target()
    {
        const int width = local_layer_region_
            ? local_layer_region_->allocation.x1 - local_layer_region_->allocation.x0 : _width;
        const int height = local_layer_region_
            ? local_layer_region_->allocation.y1 - local_layer_region_->allocation.y0 : _height;
        const bool extent_changed = layer_target_count_ != 0 &&
            (layer_width_ != width || layer_height_ != height);
        if (local_layer_region_)
        {
            GLint viewport_dims[2]{};
            glGetIntegerv(GL_MAX_VIEWPORT_DIMS, viewport_dims);
            if (_width > viewport_dims[0] || _height > viewport_dims[1])
                throw std::length_error("Local layer root viewport exceeds device dimensions");
        }
        if (!extent_changed && layer_target_count_ >= layer_peak_depth_ &&
            (!layer_needs_filter_ || layer_filter_scratch_.framebuffer != 0))
        {
            local_layer_pool_ = local_layer_region_.has_value();
            return;
        }
        GLint max_texture = 0, max_renderbuffer = 0;
        glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_texture);
        glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &max_renderbuffer);
        if (width > max_texture || height > max_texture ||
            width > max_renderbuffer || height > max_renderbuffer)
            throw std::length_error("Layer exceeds device target dimensions");

        if (extent_changed)
        {
            // At an explicit frame-boundary extent transition only. Retire
            // old GPU use before allocating replacements, so the admitted
            // target payload never contains both extent generations. No
            // per-pass or steady-state frame fence/wait is introduced.
            GLsync completion = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
            if (completion == nullptr)
                throw std::runtime_error("Layer resize completion fence allocation failed");
            const GLenum result = glClientWaitSync(completion, GL_SYNC_FLUSH_COMMANDS_BIT,
                                                   1000000000ULL);
            glDeleteSync(completion);
            if (result != GL_ALREADY_SIGNALED && result != GL_CONDITION_SATISFIED)
                throw std::runtime_error("Layer resize retirement did not complete");
            release_layer_targets();
        }

        GLint draw = 0, read = 0, texture = 0, renderbuffer = 0, unpack = 0;
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &draw);
        glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &read);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &texture);
        glGetIntegerv(GL_RENDERBUFFER_BINDING, &renderbuffer);
        glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &unpack);
        const auto restore_bindings = [&] {
            glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(draw));
            glBindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(read));
            glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(texture));
            glBindRenderbuffer(GL_RENDERBUFFER, static_cast<GLuint>(renderbuffer));
            glBindBuffer(GL_PIXEL_UNPACK_BUFFER, static_cast<GLuint>(unpack));
        };
        std::array<layer_target, layer_depth_limit> candidates{};
        layer_target candidate_scratch{};
        GLuint candidate_program = 0;
        GLint candidate_source = -1, candidate_opacity = -1, candidate_origin = -1;
        try
        {
            const auto allocate = [&](layer_target& target, bool with_msaa) {
                glGenFramebuffers(1, &target.framebuffer);
                glGenTextures(1, &target.texture);
                if (!target.framebuffer || !target.texture)
                    throw std::runtime_error("Layer target allocation failed");
                glBindFramebuffer(GL_FRAMEBUFFER, target.framebuffer);
                glBindTexture(GL_TEXTURE_2D, target.texture);
                glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0,
                             GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                                       GL_TEXTURE_2D, target.texture, 0);
                if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
                    throw std::runtime_error("Layer resolve framebuffer incomplete");
                if (with_msaa)
                {
                    glGenFramebuffers(1, &target.msaa_framebuffer);
                    glGenRenderbuffers(1, &target.msaa_color);
                    glGenRenderbuffers(1, &target.msaa_stencil);
                    if (!target.msaa_framebuffer || !target.msaa_color || !target.msaa_stencil)
                        throw std::runtime_error("Layer MSAA target allocation failed");
                    glBindFramebuffer(GL_FRAMEBUFFER, target.msaa_framebuffer);
                    glBindRenderbuffer(GL_RENDERBUFFER, target.msaa_color);
                    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 4, GL_RGBA8, width, height);
                    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                                              GL_RENDERBUFFER, target.msaa_color);
                    glBindRenderbuffer(GL_RENDERBUFFER, target.msaa_stencil);
                    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 4, GL_DEPTH24_STENCIL8,
                                                     width, height);
                    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT,
                                              GL_RENDERBUFFER, target.msaa_stencil);
                    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
                        throw std::runtime_error("Layer MSAA framebuffer incomplete");
                }
            };
            for (std::size_t i = layer_target_count_; i < layer_peak_depth_; ++i)
                allocate(candidates[i], true);
            if (layer_needs_filter_ && layer_filter_scratch_.framebuffer == 0)
                allocate(candidate_scratch, false);

            if (layer_program_ == 0)
            {
                // Native composite program is independent of depth and extent.
                const std::string prefix = _backend == Backend::OpenGLES
                    ? "#version 300 es\nprecision highp float;\nprecision highp int;\n"
                    : "#version 410 core\n";
                const std::string vertex = prefix + R"(
void main() {
    gl_Position = vec4(gl_VertexID == 1 ? 3.0 : -1.0,
                       gl_VertexID == 2 ? 3.0 : -1.0, 0.0, 1.0);
}
)";
                const std::string fragment = prefix + R"(
uniform sampler2D layerSource;
uniform float groupOpacity;
uniform ivec2 layerOrigin;
out vec4 fragmentColor;
void main() {
    fragmentColor = texelFetch(layerSource, ivec2(gl_FragCoord.xy) - layerOrigin, 0) * groupOpacity;
}
)";
                candidate_program = link_shader_program(vertex, fragment);
                candidate_source = glGetUniformLocation(candidate_program, "layerSource");
                candidate_opacity = glGetUniformLocation(candidate_program, "groupOpacity");
                candidate_origin = glGetUniformLocation(candidate_program, "layerOrigin");
                if (candidate_source < 0 || candidate_opacity < 0 || candidate_origin < 0)
                    throw std::runtime_error("Layer composite uniforms unavailable");
            }
        }
        catch (...)
        {
            restore_bindings();
            for (auto& target : candidates)
                destroy_layer_target(target);
            destroy_layer_target(candidate_scratch);
            if (candidate_program != 0)
                glDeleteProgram(candidate_program);
            throw;
        }
        restore_bindings();
        for (std::size_t i = layer_target_count_; i < layer_peak_depth_; ++i)
            layer_targets_[i] = candidates[i];
        layer_target_count_ = (std::max)(layer_target_count_, layer_peak_depth_);
        if (candidate_scratch.framebuffer != 0)
            layer_filter_scratch_ = candidate_scratch;
        layer_width_ = width;
        layer_height_ = height;
        local_layer_pool_ = local_layer_region_.has_value();
        if (candidate_program != 0)
        {
            layer_program_ = candidate_program;
            layer_source_location_ = candidate_source;
            layer_opacity_location_ = candidate_opacity;
            layer_origin_location_ = candidate_origin;
        }
    }

    void ContextImplGl::validate_capture_target() const
    {
        GLint draw = 0, read = 0;
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &draw);
        glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &read);
        int width = 0, height = 0;
        _host.framebuffer_size(_host.user_data, &width, &height);
        if (capture_framebuffer_ == 0 || draw != capture_framebuffer_ ||
            read != capture_framebuffer_ || width <= 0 || height <= 0 ||
            width != _width || height != _height)
            throw std::logic_error("Borrowed capture framebuffer or extent changed");
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
            throw std::runtime_error("Borrowed capture framebuffer is incomplete");
        GLint samples = 0, draw_buffer = 0, read_buffer = 0;
        glGetIntegerv(GL_SAMPLES, &samples);
        glGetIntegerv(GL_DRAW_BUFFER0, &draw_buffer);
        glGetIntegerv(GL_READ_BUFFER, &read_buffer);
        if (samples != 0 || draw_buffer != GL_COLOR_ATTACHMENT0 ||
            read_buffer != GL_COLOR_ATTACHMENT0)
            throw std::invalid_argument("Borrowed capture requires a single-sample color attachment zero");
        const auto attribute = [](GLenum name) {
            GLint value = 0;
            glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                                                  name, &value);
            return value;
        };
        if (attribute(GL_FRAMEBUFFER_ATTACHMENT_COLOR_ENCODING) != GL_LINEAR ||
            attribute(GL_FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE) != GL_UNSIGNED_NORMALIZED ||
            attribute(GL_FRAMEBUFFER_ATTACHMENT_RED_SIZE) != 8 ||
            attribute(GL_FRAMEBUFFER_ATTACHMENT_GREEN_SIZE) != 8 ||
            attribute(GL_FRAMEBUFFER_ATTACHMENT_BLUE_SIZE) != 8 ||
            attribute(GL_FRAMEBUFFER_ATTACHMENT_ALPHA_SIZE) != 8)
            throw std::invalid_argument("Borrowed capture requires linear normalized RGBA8");
        GLint stencil_bits = 0;
        glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_STENCIL_ATTACHMENT,
                                              GL_FRAMEBUFFER_ATTACHMENT_STENCIL_SIZE, &stencil_bits);
        if (stencil_bits < 3)
            throw std::invalid_argument("Borrowed capture requires a stencil attachment");
    }

    void ContextImplGl::configure_surface()
    {
        int width, height;
        _host.framebuffer_size(_host.user_data, &width, &height);
        glViewport(0, 0, width, height);

        //glViewport(0, 0, _width, _height);
        glEnable(GL_BLEND);
#if defined(GCANVAS_GL_DESKTOP) && defined(GL_MULTISAMPLE)
        glEnable(GL_MULTISAMPLE);
#endif
        glDisable(GL_DEPTH_TEST);
        GLint framebuffer = 0;
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &framebuffer);
        if (_target_alpha == TargetAlphaMode::PremultipliedSourceOver)
        {
            capture_framebuffer_ = framebuffer;
            validate_capture_target();
        }
        GLint stencil_bits = 0;
        glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER,
                                              framebuffer == 0 ? GL_STENCIL : GL_STENCIL_ATTACHMENT,
                                              GL_FRAMEBUFFER_ATTACHMENT_STENCIL_SIZE,
                                              &stencil_bits);
        if (stencil_bits < 3)
            throw std::runtime_error(
                "OpenGL gCanvas path effects require at least three stencil bits");
        glClearStencil(0);
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE,
                            _target_alpha == TargetAlphaMode::PremultipliedSourceOver
                                ? GL_ONE_MINUS_SRC_ALPHA : GL_ONE);
    }

    void ContextImplGl::create_uniform_buffer()
    {
        glGenBuffers(1, &storageBuffer);
        glBindBuffer(GL_UNIFORM_BUFFER, storageBuffer);
        glBufferData(GL_UNIFORM_BUFFER,
                     MAX_UNIFORM_RECT_PER_BLOCK_COUNT * sizeof(uniform_rect), storage.data(),
                     GL_STREAM_DRAW);
        glBindBufferBase(GL_UNIFORM_BUFFER, renderer_uniform_binding, storageBuffer);
        glBindBuffer(GL_UNIFORM_BUFFER, 0);
    }

    /*
    void ContextImplGl::create_storage_buffer()
    {
        glGenBuffers(1, &storageBuffer);
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, storageBuffer);
        glBufferData(GL_SHADER_STORAGE_BUFFER, UNIFORM_RECT_BUFFER_ARRAY_MAX_SIZE, storage.data(),
                     GL_DYNAMIC_COPY);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, storageBuffer);
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    }
    */

    void ContextImplGl::initialize_resources()
    {
        const std::uint8_t buffer[4] = {0, 0, 0, 0};
        GLint size = 0, alignment = 0;
        glGetIntegerv(GL_MAX_TEXTURE_SIZE, &size);
        glGetIntegerv(GL_UNIFORM_BUFFER_OFFSET_ALIGNMENT, &alignment);
        device_limits_.max_texture_size = size;
        device_limits_.uniform_offset_alignment = alignment;
        device_limits_.frame_slots = 1;
        fallback_ = createTexture({}, buffer);
        create_primitive_programs();
    }

    void ContextImplGl::update_viewport(uint32_t width, uint32_t height)
    {
        if (resizing)
            return;
        resizing = true;

        this->_width = width;
        this->_height = height;

        glViewport(0, 0, width, height);

        resizing = false;
    }


    ContextImplGl::ContextImplGl(const detail::GlCreateInfo& create_info)
        : Context(create_info.metrics, create_info.resource_limits), _host(create_info.host),
          _presentation(create_info.presentation), _backend(create_info.backend),
          _target_alpha(create_info.target_alpha),
          _runtime(create_info.runtime), _vertex_shader_source(create_info.vertex_shader_source),
          _fragment_shader_source(create_info.fragment_shader_source)
    {
        if (_target_alpha != TargetAlphaMode::CanvasAdditive &&
            (_target_alpha != TargetAlphaMode::PremultipliedSourceOver ||
             _presentation != detail::GlPresentationMode::External))
            throw std::invalid_argument("Premultiplied capture requires external presentation");
        if (_runtime == nullptr || _runtime->retain == nullptr || _runtime->release == nullptr ||
            _runtime->max_uniform_block_size == nullptr)
            throw std::invalid_argument("GL runtime profile is incomplete");
        if (_vertex_shader_source == nullptr || _fragment_shader_source == nullptr)
            throw std::invalid_argument("GL shader profile is incomplete");
        const bool common_callbacks_missing =
            _host.framebuffer_size == nullptr ||
            (_runtime->requires_proc_loader && _host.get_proc_address == nullptr);
        const bool managed_callbacks_missing =
            _presentation == detail::GlPresentationMode::HostManaged &&
            (_host.make_current == nullptr || _host.swap_buffers == nullptr ||
             _host.set_swap_interval == nullptr);
        if (common_callbacks_missing || managed_callbacks_missing)
        {
            throw std::invalid_argument(
                "OpenGL host callbacks do not satisfy the selected presentation mode");
        }
        if (_host.make_current != nullptr)
            _host.make_current(_host.user_data);
        _runtime->retain(_host.get_proc_address, _host.user_data);
        shared_retained_ = true;
        try
        {
            const int uniform_block_size = _runtime->max_uniform_block_size();
            const int required_uniform_block_size =
                shader_batch_capacity * static_cast<int>(sizeof(uniform_rect));
            if (uniform_block_size < required_uniform_block_size)
                throw std::runtime_error(
                    "GL uniform block capacity is below the selected shader batch contract");

            GLint texture_units = 0;
            glGetIntegerv(GL_MAX_TEXTURE_IMAGE_UNITS, &texture_units);
            if (texture_units < shader_texture_array_size)
                throw std::runtime_error(
                    "GL fragment texture-unit capacity is below the 10-sampler contract");

            MAX_UNIFORM_RECT_PER_BLOCK_COUNT =
                std::min(shader_batch_capacity,
                         uniform_block_size / static_cast<int>(sizeof(uniform_rect)));
            create_shader_programm();
            initialize_resources();
            prepare();
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
            initialize_image_materials();
#endif
        }
        catch (...)
        {
            cleanup();
            throw;
        }
    }

    ContextImplGl::~ContextImplGl()
    {
        cleanup();
    }

    void ContextImplGl::notifyContextLost() noexcept
    {
        if (!shared_retained_)
            return;
        // GL names are scoped to the lost context. Never delete them on a
        // different current context, including from image and atlas destructors.
        for (auto& image : _owned_images)
            static_cast<ImageImplGl*>(image.get())->_uploaded = false;
        for (auto& font : _owned_fonts)
            static_cast<FontImplGl*>(font.get())->abandon_atlas();
        for (auto& image : image_versions_)
            image->_uploaded = false;
        rhi::PacketDevice<ImageImplGl>::notifyContextLost();
        clear_draw_queue();
        release_owned_resources();
        shared_retained_ = false;
        _runtime->release();
    }

    void ContextImplGl::cleanup() noexcept
    {
        if (!shared_retained_)
        {
            return;
        }
        try
        {
            if (_host.make_current != nullptr)
                _host.make_current(_host.user_data);
        }
        catch (...)
        {
            notifyContextLost();
            return;
        }
        clear_draw_queue();
        release_layer_target();
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        for (const image_program& entry : image_programs)
            glDeleteProgram(entry.program);
        image_programs.clear();
        shader_program_bindings.clear();
        if (image_renderer_buffer != 0)
            glDeleteBuffers(1, &image_renderer_buffer);
        if (image_material_buffer != 0)
            glDeleteBuffers(1, &image_material_buffer);
        default_image_material = nullptr;
        shader_resources.reset();
#endif
        release_owned_resources();
        release_packet_textures();
        glDeleteBuffers(3, primitive_buffers_);
        glDeleteVertexArrays(1, &primitive_vao_);
        for (auto program : primitive_programs_)
            if (program) glDeleteProgram(program);
        if (vertex_array_object != 0)
            glDeleteVertexArrays(1, &vertex_array_object);
        if (vertex_buffer != 0)
            glDeleteBuffers(1, &vertex_buffer);
        if (index_buffer != 0)
            glDeleteBuffers(1, &index_buffer);
        if (storageBuffer != 0)
            glDeleteBuffers(1, &storageBuffer);
        if (shaderProgram != 0)
            glDeleteProgram(shaderProgram);
        shared_retained_ = false;
        _runtime->release();
    }


    void ContextImplGl::create_vertex_array()
    {
        glGenVertexArrays(1, &vertex_array_object);
        glGenBuffers(1, &vertex_buffer);
        glGenBuffers(1, &index_buffer);
 
        glBindVertexArray(vertex_array_object);

        glBindBuffer(GL_ARRAY_BUFFER, vertex_buffer);
        glBufferData(GL_ARRAY_BUFFER, sizeof(rect_vertices[0]) * rect_vertices.size(),
                     rect_vertices.data(),
                     GL_STATIC_DRAW);

        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, index_buffer);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(rect_indices[0]) * rect_indices.size(),
                     rect_indices.data(), GL_STATIC_DRAW);

        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(vec2), (void*)0);
        glEnableVertexAttribArray(0);


        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindVertexArray(0); 
    }

    void ContextImplGl::create_shader_programm()
    {
        const GLuint program = link_shader_program(_vertex_shader_source,
                                                   _fragment_shader_source);
        try
        {
            bind_uniform_block(program, "UBO", renderer_uniform_binding);
            validate_shader_program(program);
            instance_offset_location = glGetUniformLocation(program, "instance_offset");
            if (instance_offset_location < 0)
                throw std::runtime_error("OpenGL instance offset uniform is unavailable");
        }
        catch (...)
        {
            glDeleteProgram(program);
            throw;
        }
        shaderProgram = program;
    }

    void ContextImplGl::update_uniform_buffer()
    {
        glBindBuffer(GL_UNIFORM_BUFFER, storageBuffer);
        GLsizei size = (GLsizei)std::min(storage.size() * sizeof(uniform_rect),
                                         static_cast<size_t>(MAX_UNIFORM_RECT_PER_BLOCK_COUNT) *
                                             sizeof(uniform_rect));
                                         
        //GLsizei size = (GLsizei)(storage.size() * sizeof(uniform_rect));

        glBufferSubData(GL_UNIFORM_BUFFER, 0, size, storage.data());
    }

    /*
    void ContextImplGl::update_storage_buffer()
    {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, storageBuffer);
        GLsizei size = (GLsizei)std::min(storage.size() * sizeof(uniform_rect),
                                         UNIFORM_RECT_BUFFER_ARRAY_MAX_SIZE);
        glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, size, storage.data());
    }
    */

} // namespace GCANVAS_GL_PROFILE_NAMESPACE
} // namespace gcanvas 
