#pragma once

#include "../layer_region_plan.hpp"
#include "../path_tessellator.hpp"
#include "../text_glyph_layout.hpp"
#include "../utf8.hpp"
#include "frame_graph_2d.hpp"
#include "gcanvas/context.hpp"
#include "gcanvas/font.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace gcanvas::frontend::quad
{
constexpr std::size_t max_layer_depth = 16;
constexpr std::uint32_t path_bit = 1;
constexpr std::uint32_t clip_bit =
    rhi::resolveStencilConfig(rhi::StencilPreset::TestClipBit, true).reference;
constexpr std::array<float, 4> full_uv{0, 0, 1, 1};
constexpr std::uint8_t white_pixel[] = {255, 255, 255, 255};

enum class Pipeline
{
    Paint,
    PaintClip,
    PaintPath,
    PaintPathClip,
    InvertPath,
    SetPath,
    ClearPath,
    WriteClip,
    Composite,
    CompositeClip,
    Analytic,
    AnalyticClip,
    Glyph,
    GlyphClip,
    Count
};

struct Quad
{
    std::array<float, 4> top;
    std::array<float, 4> bottom;
    std::array<float, 4> uv;
    std::array<float, 4> color;
    std::array<float, 4> radii{};
    std::array<float, 4> shape{};  // logical width, height, stroke width and shape
    std::array<float, 4> effect{}; // tint mode or inset spread, blur, inset offset
};

struct LayerScope
{
    LayerPixelRect parent_scissor;
    bool parent_convex;
    float opacity;
};

inline std::array<float, 4> repeated_radius(float radius)
{
    return {radius, radius, radius, radius};
}

inline color with_alpha(color base, float alpha)
{
    return color(base.rf(), base.gf(), base.bf(), alpha);
}

inline std::array<float, 4> source_uv(const Image &image, float x, float y, float width,
                                      float height)
{
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(x + width) ||
        !std::isfinite(y + height))
        throw std::invalid_argument("gCanvas quad renderer image source rectangle must be finite");
    return {x / image.get_width(), y / image.get_height(), (x + width) / image.get_width(),
            (y + height) / image.get_height()};
}

// Shared recording in logical coordinates. Backends snapshot image bindings and
// choose their own instance storage, GPU pipelines and surface lifetime.
class QuadContext : public Context
{
  public:
    void stroke_rect(float x, float y, float w, float h) override;
    void stroke_rounded_rect(float x, float y, float w, float h, float radius) override;
    void stroke_rounded_rect(float x, float y, float w, float h, float nw, float ne, float se,
                             float sw) override;
    void stroke_circle(float x, float y, float radius) override;
    void stroke_ellipse(float x, float y, float rx, float ry) override;
    void fill_rect(float x, float y, float w, float h) override;
    void fill_rounded_rect(float x, float y, float w, float h, float radius) override;
    void fill_rounded_rect(float x, float y, float w, float h, float nw, float ne, float se,
                           float sw) override;
    void fill_circle(float x, float y, float radius) override;
    void fill_ellipse(float x, float y, float rx, float ry) override;

    void draw_text(float x, float y, std::string text) override;
    void draw_text(float x, float y, std::u32string text) override;
    void draw_text(float x, float y, std::string text, const Transform &transform) override;
    void draw_text(float x, float y, std::u32string text, const Transform &transform) override;
    void draw_image(float x, float y, float w, float h, Image &image, bool tint) override;
    void draw_image(float x, float y, float w, float h, Image &image, const Transform &transform,
                    bool tint) override;
    void draw_image(float x, float y, float w, float h, Image &image, float sx, float sy, float sw,
                    float sh, bool tint) override;
    void draw_rounded_image(float x, float y, float w, float h, Image &image, float radius,
                            bool tint) override;
    void draw_rounded_image(float x, float y, float w, float h, Image &image, float nw, float ne,
                            float se, float sw, bool tint) override;
    void draw_rounded_image(float x, float y, float w, float h, Image &image, float nw, float ne,
                            float se, float sw, float sx, float sy, float source_w, float source_h,
                            bool tint) override;

    void draw_circle_shadow(float x, float y, float radius, float blur) override;
    void draw_rect_shadow(float x, float y, float w, float h, float blur) override;
    void draw_rounded_rect_shadow(float x, float y, float w, float h, float radius,
                                  float blur) override;
    void draw_rounded_rect_shadow(float x, float y, float w, float h, float nw, float ne, float se,
                                  float sw, float blur) override;

    void set_clear_color(color value) override
    {
        _clear_color = value;
    }
    void set_rect_mask(float x, float y, float w, float h) override;
    void set_convex_mask(const std::vector<vec2> &vertices) override;
    void remove_rect_mask() override;
    LayerLimits layer_limits() const noexcept override;
    void begin_layer(float opacity) override;
    void end_layer() override;

  protected:
    using Context::Context;
    virtual std::size_t retained_layers() const noexcept = 0;
    virtual bool frame_pending() const noexcept = 0;
    virtual void ensure_quad_capacity(std::size_t count) const = 0;
    virtual void record(Quad, Pipeline, std::uint32_t, const Image *image = nullptr) = 0;
    void submit_path_geometry(const detail::PathGeometry &geometry) override;
    void draw_tessellated_path_blur(const Path &path, const Paint &paint, float line_width,
                                    const ShadowKernel &kernel, float source_alpha,
                                    const Transform &transform) override;
    void draw_text_alpha_mask(float x, float y, std::u32string text, float erosion,
                              const Transform &transform) override;
    void draw_image_alpha_mask(float x, float y, float w, float h, Image &image, float erosion,
                               const Transform &transform) override;
    void draw_tessellated_path_eroded_shadow(const Path &, float, const ShadowKernel &,
                                             const Transform &) override;
    void draw_tessellated_path_inset_shadow(const Path &, float, float, float, const ShadowKernel &,
                                            float, const Transform &) override;
    void draw_text_inset_alpha_mask(float, float, std::u32string, float, float, float,
                                    const Transform &) override;
    void draw_image_inset_alpha_mask(float, float, float, float, Image &, float, float, float,
                                     const Transform &) override;
    void draw_inset_shadow(const InsetShadow &shadow) override;

    void shape(float x, float y, float w, float h, std::array<float, 4> radii, color value,
               bool ellipse, float stroke, float blur = 0);
    void image_quad(float x, float y, float w, float h, Image &image, const Transform &transform,
                    std::array<float, 4> uv, float tint_mode, std::array<float, 4> radii = {});
    void text_quads(float x, float y, const std::u32string &text, const Transform &transform,
                    bool mask);
    void path_geometry(const detail::PathGeometry &geometry, float opacity);
    ImageQuad device_quad(const detail::MeshQuad &mesh) const;
    Quad make_quad(const ImageQuad &geometry, color value = color(255, 255, 255),
                   std::array<float, 4> uv = full_uv) const;
    void paint(Quad quad, const Image *image = nullptr);
    LayerPixelRect full_rect() const
    {
        return {0, 0, _width, _height};
    }

    frontend::FrameGraph2D graph_;
    std::array<LayerScope, max_layer_depth> layers_{};
    std::size_t layer_depth_ = 0;
    std::size_t layer_count_ = 0;
    std::size_t layer_peak_ = 0;
    LayerPixelRect scissor_{};
    bool convex_clip_ = false;
};

inline Quad QuadContext::make_quad(const ImageQuad &geometry, color value,
                                   std::array<float, 4> uv) const
{
    return {{geometry.top_left.get_x(), geometry.top_left.get_y(), geometry.top_right.get_x(),
             geometry.top_right.get_y()},
            {geometry.bottom_left.get_x(), geometry.bottom_left.get_y(),
             geometry.bottom_right.get_x(), geometry.bottom_right.get_y()},
            uv,
            {value.rf(), value.gf(), value.bf(), value.af()}};
}

inline void QuadContext::paint(Quad quad, const Image *image)
{
    record(quad, convex_clip_ ? Pipeline::PaintClip : Pipeline::Paint, convex_clip_ ? clip_bit : 0,
           image);
}

inline void QuadContext::set_rect_mask(float x, float y, float w, float h)
{
    scissor_ = project_rect_mask(x, y, w, h);
    convex_clip_ = false;
}

inline void QuadContext::remove_rect_mask()
{
    scissor_ = full_rect();
    convex_clip_ = false;
}

inline void QuadContext::set_convex_mask(const std::vector<vec2> &vertices)
{
    validate_convex_mask(vertices);
    if (vertices.empty())
    {
        scissor_ = {};
        convex_clip_ = false;
        return;
    }
    std::vector<vec2> projected;
    projected.reserve(vertices.size());
    for (const auto point : vertices)
        projected.push_back(make_image_quad(point.get_x(), point.get_y(), 0, 0, {}).top_left);
    ensure_quad_capacity(vertices.size() - 1);
    scissor_ = full_rect();
    record(make_quad(make_device_quad(0, 0, _width, _height)), Pipeline::WriteClip, 0);
    for (std::size_t index = 1; index + 1 < projected.size(); ++index)
        record(make_quad({projected.front(),
                          projected[index],
                          projected[index + 1],
                          projected[index + 1],
                          {}}),
               Pipeline::WriteClip, clip_bit);
    convex_clip_ = true;
}

inline LayerLimits QuadContext::layer_limits() const noexcept
{
    return {std::min(max_layer_depth, _resource_limits.max_layer_depth),
            _resource_limits.max_layers_per_frame,
            _resource_limits.max_layer_pixels,
            _resource_limits.max_layer_work_pixels,
            1,
            retained_layers()};
}

inline void QuadContext::begin_layer(float opacity)
{
    if (!std::isfinite(opacity) || opacity < 0 || opacity > 1)
        throw std::invalid_argument("Layer opacity must be finite and in [0,1]");
    if (frame_pending())
        throw std::logic_error("Layer requires an idle target");
    const auto limits = layer_limits();
    if (layer_depth_ >= limits.max_depth)
        throw std::length_error("Layer nesting depth exceeded");
    const auto peak = std::max({retained_layers(), layer_peak_, layer_depth_ + 1});
    const auto budget =
        detail::check_full_layer_budget(_width, _height, peak, false, 1, layer_count_, 1,
                                        limits.max_pixels, limits.max_work_pixels);
    if (budget == detail::LayerFrameBudget::Target || budget == detail::LayerFrameBudget::Retained)
        throw std::length_error("Layer target pixel budget exceeded");
    if (layer_count_ >= limits.max_count || budget == detail::LayerFrameBudget::Work)
        throw std::length_error("Layer frame work budget exceeded");

    graph_.begin_pass(static_cast<std::uint32_t>(layer_depth_ + 1), rhi::LoadAction::Clear,
                      convex_clip_);
    layers_[layer_depth_++] = {scissor_, convex_clip_, opacity};
    ++layer_count_;
    layer_peak_ = std::max(layer_peak_, layer_depth_);
    remove_rect_mask();
}

inline void QuadContext::end_layer()
{
    if (layer_depth_ == 0 || frame_pending())
        throw std::logic_error("No open layer to end");
    const auto &scope = layers_[layer_depth_ - 1];
    graph_.begin_pass(static_cast<std::uint32_t>(layer_depth_ - 1), rhi::LoadAction::Load,
                      scope.parent_convex);
    const auto child_scissor = scissor_;
    const auto child_convex = convex_clip_;
    scissor_ = scope.parent_scissor;
    convex_clip_ = scope.parent_convex;
    try
    {
        if (scope.opacity > 0)
        {
            auto quad = make_quad(make_device_quad(0, 0, _width, _height));
            quad.color[3] = scope.opacity;
            record(quad, convex_clip_ ? Pipeline::CompositeClip : Pipeline::Composite,
                   convex_clip_ ? clip_bit : 0);
        }
    }
    catch (...)
    {
        scissor_ = child_scissor;
        convex_clip_ = child_convex;
        graph_.cancel_empty_pass();
        throw;
    }
    --layer_depth_;
}

inline void QuadContext::shape(float x, float y, float w, float h, std::array<float, 4> radii,
                               color value, bool ellipse, float stroke, float blur)
{
    validate_shadow_radii(radii[0], radii[1], radii[2], radii[3]);
    if (!std::isfinite(blur) || blur < 0)
        throw std::invalid_argument("gCanvas quad renderer blur radius must be non-negative");
    const auto geometry = make_image_quad(x - blur, y - blur, w + 2 * blur, h + 2 * blur, {});
    if (w < 0 || h < 0)
        throw std::invalid_argument("gCanvas quad renderer shape size must be non-negative");
    if (w == 0 || h == 0)
        return;
    auto quad = make_quad(geometry, value);
    for (float &radius : radii)
        radius = std::min(radius, std::min(w, h) * 0.5f);
    quad.radii = radii;
    quad.shape = {w, h, stroke, ellipse ? 2.0f : 1.0f};
    quad.effect[1] = blur;
    paint(quad);
}

inline void QuadContext::stroke_rect(float x, float y, float w, float h)
{
    stroke_rounded_rect(x, y, w, h, 0);
}

inline void QuadContext::stroke_rounded_rect(float x, float y, float w, float h, float radius)
{
    stroke_rounded_rect(x, y, w, h, radius, radius, radius, radius);
}

inline void QuadContext::stroke_rounded_rect(float x, float y, float w, float h, float nw, float ne,
                                             float se, float sw)
{
    if (_line_width > 0)
        shape(x, y, w, h, {nw, ne, se, sw}, _stroke_color, false, _line_width);
}

inline void QuadContext::stroke_circle(float x, float y, float radius)
{
    stroke_ellipse(x, y, radius, radius);
}

inline void QuadContext::stroke_ellipse(float x, float y, float rx, float ry)
{
    if (_line_width > 0)
        shape(x - rx, y - ry, 2 * rx, 2 * ry, {}, _stroke_color, true, _line_width);
}

inline void QuadContext::fill_rect(float x, float y, float w, float h)
{
    fill_rounded_rect(x, y, w, h, 0);
}

inline void QuadContext::fill_rounded_rect(float x, float y, float w, float h, float radius)
{
    fill_rounded_rect(x, y, w, h, radius, radius, radius, radius);
}

inline void QuadContext::fill_rounded_rect(float x, float y, float w, float h, float nw, float ne,
                                           float se, float sw)
{
    shape(x, y, w, h, {nw, ne, se, sw}, _fill_color, false, 0);
}

inline void QuadContext::fill_circle(float x, float y, float radius)
{
    fill_ellipse(x, y, radius, radius);
}

inline void QuadContext::fill_ellipse(float x, float y, float rx, float ry)
{
    shape(x - rx, y - ry, 2 * rx, 2 * ry, {}, _fill_color, true, 0);
}

inline void QuadContext::draw_circle_shadow(float x, float y, float radius, float blur)
{
    shape(x - radius, y - radius, radius * 2, radius * 2, {}, _fill_color, true, 0, blur);
}

inline void QuadContext::draw_rect_shadow(float x, float y, float w, float h, float blur)
{
    draw_rounded_rect_shadow(x, y, w, h, 0, blur);
}

inline void QuadContext::draw_rounded_rect_shadow(float x, float y, float w, float h, float radius,
                                                  float blur)
{
    draw_rounded_rect_shadow(x, y, w, h, radius, radius, radius, radius, blur);
}

inline void QuadContext::draw_rounded_rect_shadow(float x, float y, float w, float h, float nw,
                                                  float ne, float se, float sw, float blur)
{
    shape(x, y, w, h, {nw, ne, se, sw}, _fill_color, false, 0, blur);
}

inline void QuadContext::draw_inset_shadow(const InsetShadow &shadow)
{
    auto quad = make_quad(make_image_quad(shadow.x, shadow.y, shadow.width, shadow.height, {}),
                          _fill_color);
    quad.shape = {shadow.width, shadow.height, 0, shadow.ellipse ? 4.0f : 3.0f};
    quad.radii =
        repeated_radius(std::min(shadow.radius, std::min(shadow.width, shadow.height) * 0.5f));
    quad.effect = {shadow.spread_radius, shadow.blur_radius, shadow.offset_x, shadow.offset_y};
    paint(quad);
}

inline void QuadContext::image_quad(float x, float y, float w, float h, Image &image,
                                    const Transform &transform, std::array<float, 4> uv,
                                    float tint_mode, std::array<float, 4> radii)
{
    validate_resource(image);
    const auto geometry = make_image_quad(x, y, w, h, transform);
    validate_shadow_radii(radii[0], radii[1], radii[2], radii[3]);
    if (w == 0 || h == 0)
        return;
    auto quad = make_quad(geometry, _fill_color, uv);
    if (std::any_of(radii.begin(), radii.end(), [](float radius) { return radius > 0; }))
    {
        for (float &radius : radii)
            radius = std::min(radius, std::min(w, h) * 0.5f);
        quad.radii = radii;
        quad.shape = {w, h, 0, 1};
    }
    quad.effect[0] = tint_mode;
    paint(quad, &image);
}

inline void QuadContext::draw_image(float x, float y, float w, float h, Image &image, bool tint)
{
    draw_image(x, y, w, h, image, Transform{}, tint);
}

inline void QuadContext::draw_image(float x, float y, float w, float h, Image &image,
                                    const Transform &transform, bool tint)
{
    image_quad(x, y, w, h, image, transform, full_uv, tint ? 0.0f : 1.0f);
}

inline void QuadContext::draw_image(float x, float y, float w, float h, Image &image, float sx,
                                    float sy, float sw, float sh, bool tint)
{
    image_quad(x, y, w, h, image, {}, source_uv(image, sx, sy, sw, sh), tint ? 0.0f : 1.0f);
}

inline void QuadContext::draw_rounded_image(float x, float y, float w, float h, Image &image,
                                            float radius, bool tint)
{
    draw_rounded_image(x, y, w, h, image, radius, radius, radius, radius, tint);
}

inline void QuadContext::draw_rounded_image(float x, float y, float w, float h, Image &image,
                                            float nw, float ne, float se, float sw, bool tint)
{
    image_quad(x, y, w, h, image, {}, full_uv, tint ? 0.0f : 1.0f, {nw, ne, se, sw});
}

inline void QuadContext::draw_rounded_image(float x, float y, float w, float h, Image &image,
                                            float nw, float ne, float se, float sw, float sx,
                                            float sy, float source_w, float source_h, bool tint)
{
    image_quad(x, y, w, h, image, {}, source_uv(image, sx, sy, source_w, source_h),
               tint ? 0.0f : 1.0f, {nw, ne, se, sw});
}

inline void QuadContext::draw_text(float x, float y, std::string text)
{
    draw_text(x, y, detail::decode_utf8(text));
}

inline void QuadContext::draw_text(float x, float y, std::u32string text)
{
    text_quads(x, y, text, {}, false);
}

inline void QuadContext::draw_text(float x, float y, std::string text, const Transform &transform)
{
    text_quads(x, y, detail::decode_utf8(text), transform, false);
}

inline void QuadContext::draw_text(float x, float y, std::u32string text,
                                   const Transform &transform)
{
    text_quads(x, y, text, transform, false);
}

inline void QuadContext::text_quads(float x, float y, const std::u32string &text,
                                    const Transform &transform, bool mask)
{
    validate_transform(transform);
    auto &font = _font ? *_font : get_default_font();
    font.ensure_glyphs(text);
    auto &atlas = font.get_image();
    if (font.has_dirty_atlas())
    {
        font.sync_atlas_image_pixels();
        register_image(&atlas);
        font.clear_dirty_atlas();
    }
    const float msdf_px_range = font.msdf_px_range();
    detail::visit_glyph_placements(
        font.get_characters(), font.get_line_height(), _font_size, x, y, text,
        [&](const character &glyph, float left, float top, float width, float height) {
            const float uv_w =
                glyph.atlas_size.get_x() > 0.0f ? glyph.atlas_size.get_x() : glyph.size.get_x();
            const float uv_h =
                glyph.atlas_size.get_y() > 0.0f ? glyph.atlas_size.get_y() : glyph.size.get_y();
            const auto uv =
                source_uv(atlas, glyph.origin.get_x(), glyph.origin.get_y(), uv_w, uv_h);
            auto quad =
                make_quad(make_image_quad(left, top, width, height, transform), _fill_color, uv);
            if (!glyph.has_color && msdf_px_range > 0.0f)
            {
                quad.effect[0] = 3.0f;
                quad.effect[1] = msdf_px_range;
            }
            else
            {
                quad.effect[0] = !mask && glyph.has_color ? 1.0f : 2.0f;
            }
            paint(quad, &atlas);
        });
}

inline Context::ImageQuad QuadContext::device_quad(const detail::MeshQuad &mesh) const
{
    const auto project = [&](std::size_t index) {
        const auto point = mesh.vertices[index];
        return vec2(point.x / _width * 2 - 1, point.y / _height * 2 - 1);
    };
    return {project(0), project(1), project(2), project(3), {}};
}

inline void QuadContext::path_geometry(const detail::PathGeometry &geometry, float opacity)
{
    if (geometry.mask_quads.empty() || scissor_.empty())
        return;
    ensure_quad_capacity(geometry.mask_quads.size() + 2);
    Image *image = geometry.paint_image;
    if (geometry.raster_paint.type() != Paint::Type::None)
    {
        image = &acquire_cached_path_paint_texture(
            geometry.raster_paint, vec2(geometry.raster_minimum.x, geometry.raster_minimum.y),
            vec2(geometry.raster_maximum.x, geometry.raster_maximum.y));
    }
    else if (!geometry.paint_pixels.empty())
    {
        image = &acquire_path_paint_texture(geometry.paint_pixels);
    }
    const auto pipeline = geometry.mask_mode == detail::PathMaskMode::EvenOdd ? Pipeline::InvertPath
                                                                              : Pipeline::SetPath;
    for (const auto &mask : geometry.mask_quads)
        record(make_quad(device_quad(mask)), pipeline, path_bit);
    const auto fill = with_alpha(geometry.solid_color, geometry.solid_color.af() * opacity);
    record(make_quad(device_quad(geometry.paint_quad), fill,
                     {geometry.paint_uv_min.x, geometry.paint_uv_min.y, geometry.paint_uv_max.x,
                      geometry.paint_uv_max.y}),
           convex_clip_ ? Pipeline::PaintPathClip : Pipeline::PaintPath,
           path_bit | (convex_clip_ ? clip_bit : 0), image);
    const auto bounds = make_device_quad(geometry.mask_minimum.x, geometry.mask_minimum.y,
                                         geometry.mask_maximum.x - geometry.mask_minimum.x,
                                         geometry.mask_maximum.y - geometry.mask_minimum.y);
    record(make_quad(bounds), Pipeline::ClearPath, 0);
}

inline void QuadContext::submit_path_geometry(const detail::PathGeometry &geometry)
{
    path_geometry(geometry, 1);
}

inline void QuadContext::draw_tessellated_path_blur(const Path &path, const Paint &paint_value,
                                                    float line_width, const ShadowKernel &kernel,
                                                    float source_alpha, const Transform &transform)
{
    if (source_alpha <= 0 || scissor_.empty())
        return;
    const auto geometry = prepare_path_geometry(path, paint_value, line_width, transform,
                                                available_path_mesh_quads());
    if (geometry.mask_quads.empty())
        return;
    if (geometry.mask_quads.size() + 1 > _resource_limits.max_blur_commands / kernel.count)
        throw std::length_error("gCanvas quad renderer path blur command limit reached");
    ensure_quad_capacity((geometry.mask_quads.size() + 2) * kernel.count);
    auto shifted = geometry;
    for (std::size_t index = 0; index < kernel.count; ++index)
    {
        const auto &sample = kernel.samples[index];
        const float dx = sample.x * _metrics.scale_x * _metrics.dpi_scale;
        const float dy = sample.y * _metrics.scale_y * _metrics.dpi_scale;
        const auto shift = [&](detail::MeshPoint point) {
            return detail::MeshPoint{point.x + dx, point.y + dy};
        };
        const auto shift_mesh = [&](const detail::MeshQuad &input, detail::MeshQuad &output) {
            std::transform(input.vertices.begin(), input.vertices.end(), output.vertices.begin(),
                           shift);
        };
        for (std::size_t quad = 0; quad < geometry.mask_quads.size(); ++quad)
            shift_mesh(geometry.mask_quads[quad], shifted.mask_quads[quad]);
        shift_mesh(geometry.paint_quad, shifted.paint_quad);
        shifted.mask_minimum = shift(geometry.mask_minimum);
        shifted.mask_maximum = shift(geometry.mask_maximum);
        path_geometry(shifted, sample.alpha / source_alpha);
    }
}

inline void QuadContext::draw_text_alpha_mask(float x, float y, std::u32string text, float erosion,
                                              const Transform &transform)
{
    if (erosion > 0)
        throw std::logic_error("gCanvas quad renderer does not support eroded text shadows");
    text_quads(x, y, text, transform, true);
}

inline void QuadContext::draw_image_alpha_mask(float x, float y, float w, float h, Image &image,
                                               float erosion, const Transform &transform)
{
    if (erosion > 0)
        throw std::logic_error("gCanvas quad renderer does not support eroded image shadows");
    image_quad(x, y, w, h, image, transform, full_uv, 2);
}

inline void QuadContext::draw_tessellated_path_eroded_shadow(const Path &, float,
                                                             const ShadowKernel &,
                                                             const Transform &)
{
    throw std::logic_error("gCanvas quad renderer does not support eroded path shadows");
}

inline void QuadContext::draw_tessellated_path_inset_shadow(const Path &, float, float, float,
                                                            const ShadowKernel &, float,
                                                            const Transform &)
{
    throw std::logic_error("gCanvas quad renderer does not support inset path shadows");
}

inline void QuadContext::draw_text_inset_alpha_mask(float, float, std::u32string, float, float,
                                                    float, const Transform &)
{
    throw std::logic_error("gCanvas quad renderer does not support inset text shadows");
}

inline void QuadContext::draw_image_inset_alpha_mask(float, float, float, float, Image &, float,
                                                     float, float, const Transform &)
{
    throw std::logic_error("gCanvas quad renderer does not support inset image shadows");
}
} // namespace gcanvas::frontend::quad
