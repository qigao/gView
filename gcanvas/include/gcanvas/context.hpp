#ifndef GCANVAS_CONTEXT_HPP
#define GCANVAS_CONTEXT_HPP

#include <array>
#include <cstdint>
#include <cstddef>
#include <memory>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "gcanvas/color.hpp"
#include "gcanvas/gcanvas.hpp"
#include "gcanvas/font.hpp"
#include "gcanvas/image.hpp"
#include "gcanvas/layer_effect.hpp"
#include "gcanvas/paint.hpp"
#include "gcanvas/path.hpp"
#include "gcanvas/transform.hpp"
#include "gcanvas/vec2.hpp"

namespace gcanvas
{
    namespace detail { struct PathGeometry; }
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
    class ShaderAsset;
    class Shader;
    class Material;
    struct ShaderRuntimeStats;
#endif
    enum class Backend
    {
        OpenGL,
        OpenGLES,
        Vulkan,
        WebGPU,
        Metal
    };

    // The fragment ABI remains straight RGBA. This selects destination alpha
    // semantics, not the representation of incoming images or shader outputs.
    enum class TargetAlphaMode
    {
        CanvasAdditive,
        PremultipliedSourceOver
    };

    struct CanvasMetrics
    {
        int width = 1;
        int height = 1;
        float scale_x = 1.0f;
        float scale_y = 1.0f;
        float offset_x = 0.0f;
        float offset_y = 0.0f;
        float dpi_scale = 1.0f;
    };

    struct ResourceLimits
    {
        std::size_t max_images = 256;
        std::size_t max_fonts = 32;
        // Retained for source compatibility; now bounds reusable non-solid paint textures.
        std::size_t max_path_surfaces = 16;
        // Legacy full-surface limit retained for aggregate-initializer compatibility.
        std::size_t max_path_surface_pixels = 4096U * 4096U;
        std::size_t max_path_mesh_quads = 262144;
        std::size_t path_paint_texture_size = 256;
        std::size_t max_clip_vertices = 64;
        std::size_t max_shadow_samples = 25;
        // Bounds source-color Gaussian blur commands independently from shadow sampling.
        std::size_t max_blur_samples = 25;
        // Per blur call, including path mask and paint instances across every sample.
        std::size_t max_blur_commands = 65536;
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        // Runtime resources include the renderer's default image material.
        std::size_t max_shaders = 64;
        std::size_t max_materials = 256;
        std::size_t max_material_draws = 16384;
#endif
        // Aggregate retained full-extent RGBA8 + D24S8 targets (nominal 8 bytes/pixel).
        // Zero disables the corresponding layer budget.
        std::size_t max_layer_pixels = 4096U * 4096U;
        std::size_t max_layer_work_pixels = 64U * 1024U * 1024U;
        std::size_t max_layers_per_frame = 64U;
        // GL/GLES supports up to 16 simultaneous scopes, subject to pixel budget.
        std::size_t max_layer_depth = 4U;
    };

    // Recording budget for isolated full-target layers, not a guarantee of
    // GPU allocation or submission. Zero depth denotes an unsupported profile.
    struct LayerLimits
    {
        std::size_t max_depth = 0;
        std::size_t max_count = 0;
        std::size_t max_pixels = 0;       // all retained frame slots
        std::size_t max_work_pixels = 0;  // one frame
        std::size_t frame_slots = 1;
        // Per-slot retained depth/scratch at the current physical extent.
        // max_pixels is the raw total budget, including these allocations.
        std::size_t retained_depth = 0;
        std::size_t retained_scratch = 0;
        bool gaussian5 = false;
        bool gaussian17 = false; // explicit variable-weight associated filter
        std::size_t max_effect_stages = 0; // ordered separable stages per layer
        // First local profile: one top-level local effect per frame.
        bool local_effect_layers = false;
        // Actual retained local color + stencil target pixels across slots,
        // including scratch. Nominal payload, not driver allocation bytes.
        std::size_t retained_local_pixels = 0;
    };

    class GCANVAS_API Context
    {
    public:
        virtual ~Context();

        Context(const Context&) = delete;
        Context& operator=(const Context&) = delete;

        virtual Backend backend() const noexcept = 0;

        virtual void stroke_rect(float x, float y, float width, float height) = 0;
        virtual void stroke_rounded_rect(float x, float y, float width, float height,
                                         float border_radius) = 0;
        virtual void stroke_rounded_rect(float x, float y, float width, float height,
                                         float radius_nw, float radius_ne, float radius_se,
                                         float radius_sw) = 0;
        virtual void stroke_circle(float x, float y, float radius) = 0;
        virtual void stroke_ellipse(float x, float y, float radius_x, float radius_y) = 0;

        virtual void fill_rect(float x, float y, float width, float height) = 0;
        virtual void fill_rounded_rect(float x, float y, float width, float height,
                                       float border_radius) = 0;
        virtual void fill_rounded_rect(float x, float y, float width, float height,
                                       float radius_nw, float radius_ne, float radius_se,
                                       float radius_sw) = 0;
        virtual void fill_circle(float x, float y, float radius) = 0;
        virtual void fill_ellipse(float x, float y, float radius_x, float radius_y) = 0;

        // Path and paint objects are caller-owned immutable values for the duration of this call.
        // Image patterns borrow an image owned by this context. Non-solid paints use bounded,
        // reusable lookup textures; path geometry is rendered through the backend stencil buffer.
        void fill_path(const Path& path, const Paint& paint,
                       const Transform& transform = {});
        void stroke_path(const Path& path, const Paint& paint, float line_width,
                         const Transform& transform = {});

        // A shareable immutable CPU mesh and its paint for immediate replay.
        // The preparing Context must outlive the snapshot. Submit on that
        // context with the same physical extent and projection. A gradient
        // may acquire its bounded paint texture on submission.
        class PreparedPath
        {
        public:
            PreparedPath(const PreparedPath&) = default;
            PreparedPath(PreparedPath&&) noexcept = default;
            PreparedPath& operator=(const PreparedPath&) = default;
            PreparedPath& operator=(PreparedPath&&) noexcept = default;
            LayerPixelRect bounds() const noexcept { return bounds_; }

        private:
            friend class Context;
            PreparedPath() = default;
            const Context* owner_ = nullptr;
            CanvasMetrics metrics_{};
            int surface_width_ = 0, surface_height_ = 0;
            LayerPixelRect bounds_{};
            std::shared_ptr<const detail::PathGeometry> geometry_;
        };

        // Zero line width selects fill; positive width selects the existing
        // round stroke mesh. Solid and gradient paints are immutable.
        // Initialize one quad budget per replay plan. A successful nonempty
        // snapshot deducts retained mask capacity plus its paint quad.
        // A failed preparation or an empty snapshot leaves the budget intact.
        std::size_t prepared_path_quad_budget() const;
        PreparedPath prepare_path(const Path& path, const Paint& paint,
                                  float line_width, const Transform& transform,
                                  std::size_t& remaining_quads) const;
        void submit_prepared_path(const PreparedPath& prepared);

        /**
         * Draws a bounded sampled Gaussian blur of a filled or stroked path.
         * The source paint remains the color source; every tap is a GPU path command and
         * no framebuffer or CPU readback is allocated. A zero line width selects fill coverage.
         * @param path Caller-owned path retained only for this call.
         * @param paint Source paint, including its alpha.
         * @param line_width Zero selects fill coverage; a positive value selects stroke coverage.
         * @param blur_radius Non-negative blur radius in logical canvas units.
         * @param transform Affine transform applied before sampling offsets.
         * @throws std::invalid_argument for invalid paint, width, radius, or transform.
         * @throws std::length_error when configured geometry or blur-sample limits are exceeded.
         */
        void draw_path_blur(const Path& path, const Paint& paint, float line_width,
                            float blur_radius, const Transform& transform = {});
        /**
         * Draws source-colored text through the bounded Gaussian blur kernel.
         * @param x Text origin x coordinate.
         * @param y Text origin y coordinate.
         * @param text UTF-8 text copied during the call.
         * @param blur_radius Non-negative blur radius in logical canvas units.
         * @param transform Affine transform applied before sampling offsets.
         * @throws std::invalid_argument for invalid positions, radius, or transform.
         * @throws std::range_error for malformed UTF-8 input.
         * @throws std::length_error when the configured blur-sample limit is exceeded.
         */
        void draw_text_blur(float x, float y, std::string text, float blur_radius,
                            const Transform& transform = {});
        /**
         * Draws an image through the bounded Gaussian blur kernel. The current fill alpha is
         * the source opacity; fill RGB does not tint the image.
         * @param x Destination x coordinate.
         * @param y Destination y coordinate.
         * @param width Non-negative destination width.
         * @param height Non-negative destination height.
         * @param image Image owned by this context.
         * @param blur_radius Non-negative blur radius in logical canvas units.
         * @param transform Affine transform applied before sampling offsets.
         * @throws std::invalid_argument for invalid geometry, ownership, radius, or transform.
         * @throws std::length_error when the configured blur-sample limit is exceeded.
         */
        void draw_image_blur(float x, float y, float width, float height, Image& image,
                             float blur_radius, const Transform& transform = {});

        /**
         * Draws a sampled outer shadow for an arbitrary path using the current fill color.
         * A zero line width shadows the filled path; a positive line width shadows its stroke.
         * Path tessellation and all samples remain backend GPU draw commands. Signed spread
         * expands or contracts the sampled mask; an over-contracted stroke produces no draw.
         */
        void draw_path_shadow(const Path& path, float line_width, float blur_radius,
                              float spread_radius, const Transform& transform = {});
        /** Draws a sampled glyph-alpha outer shadow with signed spread using the current color. */
        void draw_text_shadow(float x, float y, std::string text, float blur_radius,
                              float spread_radius, const Transform& transform = {});
        /** Draws a sampled image-alpha outer shadow with signed spread using the current color. */
        void draw_image_shadow(float x, float y, float width, float height, Image& image,
                               float blur_radius, float spread_radius,
                               const Transform& transform = {});
        /**
         * Draws a sampled inset shadow clipped to an arbitrary filled or stroked path.
         * @param path Caller-owned path retained only for this call.
         * @param line_width Zero selects fill coverage; a positive value selects stroke coverage.
         * @param offset_x Horizontal shadow offset in logical canvas units.
         * @param offset_y Vertical shadow offset in logical canvas units.
         * @param blur_radius Non-negative sampled blur radius.
         * @param spread_radius Signed sampled spread radius. Positive values expand the
         * shadow mask; negative values contract it.
         * @param transform Affine transform applied to the source path before inset sampling.
         * @throws std::invalid_argument for invalid values or transforms.
         * @throws std::length_error when configured draw or shadow limits are exceeded.
         * @note Uses the current fill color and must be submitted after the source content.
         */
        void draw_path_inset_shadow(const Path& path, float line_width, float offset_x,
                                    float offset_y, float blur_radius, float spread_radius,
                                    const Transform& transform = {});
        /**
         * Draws a sampled inset shadow clipped by glyph alpha using the current font and color.
         * @param x Text origin x coordinate.
         * @param y Text origin y coordinate.
         * @param text UTF-8 text copied during the call.
         * @param offset_x Horizontal shadow offset in logical canvas units.
         * @param offset_y Vertical shadow offset in logical canvas units.
         * @param blur_radius Non-negative sampled blur radius.
         * @param spread_radius Signed sampled spread radius. Positive values expand the
         * shadow mask; negative values contract it.
         * @param transform Affine transform applied to the glyph quads.
         * @throws std::invalid_argument for invalid values or transforms.
         * @throws std::range_error for malformed UTF-8 input.
         * @throws std::length_error when the configured shadow limit is exceeded.
         * @note Submit after draw_text() so the inset color overlays the glyph interior.
         */
        void draw_text_inset_shadow(float x, float y, std::string text, float offset_x,
                                    float offset_y, float blur_radius, float spread_radius,
                                    const Transform& transform = {});
        /**
         * Draws a sampled inset shadow clipped by image alpha using the current fill color.
         * @param x Destination x coordinate.
         * @param y Destination y coordinate.
         * @param width Non-negative destination width.
         * @param height Non-negative destination height.
         * @param image Image owned by this context.
         * @param offset_x Horizontal shadow offset in logical canvas units.
         * @param offset_y Vertical shadow offset in logical canvas units.
         * @param blur_radius Non-negative sampled blur radius.
         * @param spread_radius Signed sampled spread radius. Positive values expand the
         * shadow mask; negative values contract it.
         * @param transform Affine transform applied to the image quad.
         * @throws std::invalid_argument for invalid geometry, values, transforms, or ownership.
         * @throws std::length_error when the configured shadow limit is exceeded.
         * @note Submit after draw_image() so the inset color overlays the image interior.
         */
        void draw_image_inset_shadow(float x, float y, float width, float height, Image& image,
                                     float offset_x, float offset_y, float blur_radius,
                                     float spread_radius, const Transform& transform = {});

        virtual void draw_text(float x, float y, std::string text) = 0;
        virtual void draw_text(float x, float y, std::u32string text) = 0;
        virtual void draw_text(float x, float y, std::string text,
                               const Transform& transform);
        virtual void draw_text(float x, float y, std::u32string text,
                               const Transform& transform);
        virtual void draw_image(float x, float y, float width, float height, Image& image,
                                bool tint = false) = 0;
        // Draws the complete image through an affine transform. The transform is applied before
        // canvas metrics; image ownership and tint semantics match the axis-aligned overload.
        virtual void draw_image(float x, float y, float width, float height, Image& image,
                                const Transform& transform, bool tint = false);
        virtual void draw_image(float x, float y, float width, float height, Image& image,
                                float src_x, float src_y, float src_width, float src_height,
                                bool tint = false) = 0;
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        // Material owns parameters only; image is the authoritative source.
        // Queued draws snapshot parameters and retain Context-owned resources.
        virtual void draw_image(float x, float y, float width, float height,
                                Image& image, Material& material,
                                const Transform& transform = {}) = 0;
        virtual void draw_image(float x, float y, float width, float height,
                                Image& image, Material& material,
                                float src_x, float src_y, float src_width, float src_height,
                                const Transform& transform = {}) = 0;
        virtual Shader& create_shader(const ShaderAsset& asset) = 0;
        virtual Material& create_material(Shader& shader) = 0;
        virtual ShaderRuntimeStats shader_runtime_stats() const = 0;
#endif
        virtual void draw_rounded_image(float x, float y, float width, float height, Image& image,
                                        float border_radius, bool tint = false) = 0;
        virtual void draw_rounded_image(float x, float y, float width, float height, Image& image,
                                        float radius_nw, float radius_ne, float radius_se,
                                        float radius_sw, bool tint = false) = 0;
        virtual void draw_rounded_image(float x, float y, float width, float height, Image& image,
                                        float radius_nw, float radius_ne, float radius_se,
                                        float radius_sw, float src_x, float src_y, float src_width,
                                        float src_height, bool tint = false) = 0;

        /**
         * Draws an outer shadow for the supplied primitive using the current fill color.
         * The primitive bounds describe the fully opaque interior; blur_radius extends
         * outwards from those bounds and is expressed in logical canvas units.
         * @param x Circle center on the logical x axis.
         * @param y Circle center on the logical y axis.
         * @param radius Non-negative logical circle radius.
         * @param blur_radius Non-negative outward falloff distance.
         * @throws std::invalid_argument if any value is invalid or the bounds overflow.
         */
        virtual void draw_circle_shadow(float x, float y, float radius,
                                        float blur_radius) = 0;
        /**
         * Draws an outer rectangular shadow using the current fill color.
         * @param x Left edge of the fully opaque interior.
         * @param y Top edge of the fully opaque interior.
         * @param width Non-negative logical interior width.
         * @param height Non-negative logical interior height.
         * @param blur_radius Non-negative outward falloff distance.
         * @throws std::invalid_argument if any value is invalid or the bounds overflow.
         */
        virtual void draw_rect_shadow(float x, float y, float width, float height,
                                      float blur_radius) = 0;
        /**
         * Draws an outer rounded-rectangle shadow with one logical corner radius.
         * @param x Left edge of the fully opaque interior.
         * @param y Top edge of the fully opaque interior.
         * @param width Non-negative logical interior width.
         * @param height Non-negative logical interior height.
         * @param border_radius Non-negative logical radius applied to every corner.
         * @param blur_radius Non-negative outward falloff distance.
         * @throws std::invalid_argument if any value is invalid or the bounds overflow.
         */
        virtual void draw_rounded_rect_shadow(float x, float y, float width, float height,
                                              float border_radius, float blur_radius) = 0;
        /**
         * Draws an outer rounded-rectangle shadow with independent logical corner radii.
         * @param x Left edge of the fully opaque interior.
         * @param y Top edge of the fully opaque interior.
         * @param width Non-negative logical interior width.
         * @param height Non-negative logical interior height.
         * @param radius_nw North-west corner radius.
         * @param radius_ne North-east corner radius.
         * @param radius_se South-east corner radius.
         * @param radius_sw South-west corner radius.
         * @param blur_radius Non-negative outward falloff distance.
         * @throws std::invalid_argument if any value is invalid or the bounds overflow.
         */
        virtual void draw_rounded_rect_shadow(float x, float y, float width, float height,
                                              float radius_nw, float radius_ne, float radius_se,
                                              float radius_sw, float blur_radius) = 0;
        /** Draws an inset rectangular shadow clipped analytically to the rectangle. */
        void draw_rect_inset_shadow(float x, float y, float width, float height,
                                    float offset_x, float offset_y, float blur_radius,
                                    float spread_radius);
        /** Draws an inset rounded-rectangle shadow clipped analytically to the shape. */
        void draw_rounded_rect_inset_shadow(
            float x, float y, float width, float height, float border_radius,
            float offset_x, float offset_y, float blur_radius, float spread_radius);
        /** Draws an inset circular shadow clipped analytically to the circle. */
        void draw_circle_inset_shadow(float x, float y, float radius, float offset_x,
                                      float offset_y, float blur_radius, float spread_radius);
        /** Draws an inset elliptical shadow clipped analytically to the ellipse. */
        void draw_ellipse_inset_shadow(float x, float y, float radius_x, float radius_y,
                                       float offset_x, float offset_y, float blur_radius,
                                       float spread_radius);

        void set_fill_color(color color);
        void set_stroke_color(color color);
        void set_line_width(float width);
        void set_font(Font& font);
        void use_default_font();
        void set_font_size(int size);
        /** Measure strict UTF-8 text using the current font and font size. */
        vec2 measure_text(const std::string& text);
        /** Measure strict UTF-8 text without changing the context's active font state. */
        vec2 measure_text(const std::string& text, Font& font, int font_size);

        /** Root-space, outward-rounded coverage quad bounds for ordinary text.
         * Uses the same glyph placement and vertex projection as drawing.
         * Does not change active font, atlas, or recorded commands.
         * Includes a two-pixel raster guard and clips to the root extent.
         * Excludes shadows/blur; an empty result means no intersecting quads.
         * The caller must use the same font data, size, transform and metrics
         * for replay. This query alone does not admit a local effect layer.
         */
        LayerPixelRect text_quad_bounds(const std::string& text, const Font& font,
                                        int font_size, float x, float y,
                                        const Transform& transform = {}) const;

        // Bounds of the emitted quads in physical root pixels with a two-pixel guard.
        LayerPixelRect image_quad_bounds(float x, float y, float width, float height,
                                         const Transform& transform = {}) const;
        LayerPixelRect rect_quad_bounds(float x, float y, float width, float height) const;
        LayerPixelRect ellipse_quad_bounds(float cx, float cy, float rx, float ry) const;

        // Shadow values after the caller applies its affine scale. Alpha is in [0, 1].
        struct SampledQuadShadow
        {
            float offset_x = 0;
            float offset_y = 0;
            float blur_radius = 0;
            float spread_radius = 0;
            float alpha = 0;
            bool inset = false;
        };

        // Synchronously query root-clipped quad bounds at the original transform
        // and each transform used by the current blur and outer-shadow kernels.
        // The callback must leave the context's projection and frame state intact.
        LayerPixelRect sampled_quad_bounds(
            const Transform& transform, float blur_radius, float content_alpha,
            const std::optional<SampledQuadShadow>& shadow,
            const std::function<LayerPixelRect(const Transform&)>& bounds) const;

        virtual void set_clear_color(color color) = 0;
        virtual void set_rect_mask(float x, float y, float width, float height) = 0;
        /**
         * Replaces the current mask with a convex polygon in canvas coordinates.
         * @param vertices Ordered clockwise or counter-clockwise vertices. An empty polygon
         * clips all drawing; one or two vertices are invalid. Implementations copy the values.
         * @throws std::invalid_argument for non-finite, degenerate, or non-convex geometry.
         * @throws std::length_error when ResourceLimits::max_clip_vertices is exceeded.
         */
        virtual void set_convex_mask(const std::vector<vec2>& vertices);
        virtual void remove_rect_mask() = 0;

        // Record an isolated, full-target group at this point in paint order.
        // The source starts transparent with an independent clip; the parent
        // clip is applied at composition and restored for subsequent draws.
        // Paint parameters remain the caller's responsibility, as for other draws.
        // GL/GLES: bounded nested scopes. A new physical extent is admitted only
        // at a closed frame boundary; old targets retire before replacement.
        // Vulkan (Shader/Material enabled): bounded nested/sequential groups
        // on linear RGBA8/BGRA8 managed windows or premultiplied external targets.
        // Managed window resources are retained per completed frame slot.
        // WebGPU: bounded nested scopes on the browser canvas.
        // Unsupported targets, unbalanced scopes and exhausted limits fail
        // explicitly. No CPU readback or ordinary Image exposure.
        virtual LayerLimits layer_limits() const noexcept { return {}; }
        virtual void begin_layer(float opacity);
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        // GL/GLES/Vulkan: a trusted offline gaussian5 filter asset
        // (portable-layer-filter-v1) is copied into Context ownership. The
        // two physical-pixel axis passes precede associated group composition.
        // One immutable asset identity per admitted Gaussian ABI per Context;
        // fixed and variable filters can coexist. Unsupported targets reject.
        virtual void begin_gaussian_layer(float opacity, const ShaderAsset& asset);
        // Bounded variable Gaussian17. Physical radius 0..8, sigma [0.25,8].
        // GL/GLES/Vulkan accept the trusted offline asset explicitly; parameters are
        // snapshotted per group. Unsupported backends reject, without fallback.
        virtual void begin_gaussian_layer(float opacity, const ShaderAsset& asset,
                                          int radius, double sigma);
        // Capture once, execute 1..max_effect_stages in order, composite once.
        // No stage-level opacity, backdrop read, fallback or arbitrary ABI.
        virtual void begin_effect_layer(float opacity, const LayerEffectStage* stages,
                                        std::size_t count);
        // Explicit conservative physical source support and requested output.
        // Caller promises source contains all nonzero captured paint; drawing
        // is restricted to the required capture. The parent clip applies only
        // to composition. No empty output, other layer in this frame, or
        // custom image Material is admitted by the initial local profile.
        // Filters must match the embedded Gaussian assets' content identities.
        // Read-only policy selection before beginning a frame. False means
        // no nonempty, lower-work local plan; an admitted local plan with
        // insufficient budget or invalid parameters throws, never retries full.
        virtual bool select_local_effect_layer(float opacity, const LayerEffectStage* stages,
                                               std::size_t count, LayerPixelRect source,
                                               LayerPixelRect requested_output) const;
        virtual void begin_local_effect_layer(float opacity, const LayerEffectStage* stages,
                                              std::size_t count, LayerPixelRect source,
                                              LayerPixelRect requested_output);
#endif
        virtual void end_layer();

        virtual void draw_frame() = 0;
        virtual void present_frame() = 0;
        virtual std::vector<std::uint8_t> read_pixels() = 0;

        /// Returns the current physical render-target width in pixels.
        int get_width();
        /// Returns the current physical render-target height in pixels.
        int get_height();
        /// Updates the physical render-target extent without changing logical canvas metrics.
        virtual void resize_context(int width, int height) = 0;
        virtual void set_vsync(bool enabled) = 0;
        Font& get_default_font();
        const CanvasMetrics& metrics() const noexcept;
        /// Updates logical canvas coordinates without changing the physical target extent.
        void set_metrics(const CanvasMetrics& metrics);

        // Returned references are owned by this context and remain valid until context teardown.
        virtual Image& create_image(const std::string& file_path,
                                    ImageConfig config = {}) = 0;
        // size must equal width * height * components; input pixels are copied before return.
        virtual Image& create_image(int width, int height, int components,
                                    const unsigned char* data, std::size_t size,
                                    ImageConfig config = {}) = 0;
        virtual Font& create_font(const std::string& file_path) = 0;
        virtual Font& create_font(const unsigned char* buffer, std::size_t size) = 0;

    private:
        friend class Image;
        void image_pixels_updated(Image& image);
        void validate_path_paint(const Paint& paint) const;

    protected:
        struct ImageQuad
        {
            vec2 top_left;
            vec2 top_right;
            vec2 bottom_left;
            vec2 bottom_right;
            vec2 resolution;
        };

        struct ShadowQuad
        {
            ImageQuad geometry;
            vec2 blur_radius;
        };

        struct InsetShadow
        {
            float x = 0.0f;
            float y = 0.0f;
            float width = 0.0f;
            float height = 0.0f;
            float radius = 0.0f;
            float offset_x = 0.0f;
            float offset_y = 0.0f;
            float blur_radius = 0.0f;
            float spread_radius = 0.0f;
            bool ellipse = false;
        };

        struct ShadowSample
        {
            float x = 0.0f;
            float y = 0.0f;
            float alpha = 0.0f;
        };

        struct ShadowKernel
        {
            static constexpr std::size_t capacity = 25U;
            std::array<ShadowSample, capacity> samples{};
            std::size_t count = 0;
        };

        explicit Context(CanvasMetrics metrics = {}, ResourceLimits limits = {});

        Image& own_image(std::unique_ptr<Image> image);
        Font& own_font(std::unique_ptr<Font> font);
        void release_owned_resources() noexcept;
        void validate_resource(const Image& image) const;
        void validate_resource(const Font& font) const;
        void validate_transform(const Transform& transform) const;
        void validate_rect_mask(float x, float y, float width, float height) const;
        LayerPixelRect project_rect_mask(float x, float y, float width, float height) const;
        void validate_convex_mask(const std::vector<vec2>& vertices) const;
        ImageQuad make_image_quad(float x, float y, float width, float height,
                                  const Transform& transform) const;
        ImageQuad make_rect_quad(float x, float y, float width, float height) const;
        ImageQuad make_ellipse_quad(float cx, float cy, float rx, float ry) const;
        ImageQuad make_device_quad(float x, float y, float width, float height) const;
        LayerPixelRect quad_pixel_bounds(const ImageQuad& quad) const;
        ShadowQuad make_shadow_quad(float x, float y, float width, float height,
                                    float blur_radius) const;
        void validate_shadow_radii(float radius_nw, float radius_ne, float radius_se,
                                   float radius_sw) const;
        void validate_inset_shadow(float offset_x, float offset_y, float blur_radius,
                                   float spread_radius) const;
        ShadowKernel make_shadow_kernel(float blur_radius, float spread_radius,
                                        float target_alpha) const;
        ShadowKernel make_blur_kernel(float blur_radius, float target_alpha) const;
        ShadowKernel make_filter_kernel(float blur_radius, float spread_radius,
                                        float target_alpha, std::size_t maximum_samples,
                                        const char* limit_message) const;
        Image& acquire_path_paint_texture(const std::vector<std::uint8_t>& pixels);
        Image& acquire_cached_path_paint_texture(const Paint& paint, vec2 minimum,
                                                 vec2 maximum);
        void reset_transient_path_resources() noexcept;

        virtual void register_image(Image* image) = 0;
        virtual void register_font(Font* font) = 0;
        virtual void update_image(Image* image) = 0;
        detail::PathGeometry prepare_path_geometry(const Path& path, const Paint& paint,
                                                   float line_width, const Transform& transform,
                                                   std::size_t maximum_quads) const;
        virtual void draw_tessellated_path(const Path& path, const Paint& paint,
                                           float line_width, const Transform& transform);
        virtual std::size_t available_path_mesh_quads() const;
        virtual void submit_path_geometry(const detail::PathGeometry& geometry);
        virtual void draw_tessellated_path_blur(
            const Path& path, const Paint& paint, float line_width,
            const ShadowKernel& kernel, float source_alpha,
            const Transform& transform) = 0;
        virtual void draw_text_alpha_mask(float x, float y, std::u32string text,
                                          float erosion_radius,
                                          const Transform& transform) = 0;
        virtual void draw_image_alpha_mask(float x, float y, float width, float height,
                                           Image& image, float erosion_radius,
                                           const Transform& transform) = 0;
        virtual void draw_tessellated_path_eroded_shadow(
            const Path& path, float erosion_radius, const ShadowKernel& kernel,
            const Transform& transform) = 0;
        virtual void draw_tessellated_path_inset_shadow(
            const Path& path, float line_width, float offset_x, float offset_y,
            const ShadowKernel& kernel, float dilation_radius,
            const Transform& transform) = 0;
        virtual void draw_text_inset_alpha_mask(float x, float y, std::u32string text,
                                                float sample_offset_x,
                                                float sample_offset_y,
                                                float dilation_radius,
                                                const Transform& transform) = 0;
        virtual void draw_image_inset_alpha_mask(float x, float y, float width, float height,
                                                 Image& image, float sample_offset_x,
                                                 float sample_offset_y,
                                                 float dilation_radius,
                                                 const Transform& transform) = 0;
        virtual void draw_inset_shadow(const InsetShadow& shadow) = 0;
        virtual void prepare() = 0;
        virtual bool is_surface_suspended() const noexcept { return false; }

        int _width = 0;
        int _height = 0;
        CanvasMetrics _metrics;
        ResourceLimits _resource_limits;

        color _clear_color;
        color _fill_color;
        color _stroke_color;
        float _line_width = 1;
        int _font_size = 10;
        Font* _font = nullptr;
        Font* _default_font = nullptr;
        std::vector<std::unique_ptr<Image>> _owned_images;
        std::vector<std::unique_ptr<Font>> _owned_fonts;
        struct CachedPathPaint
        {
            Paint paint;
            vec2 minimum;
            vec2 maximum;
            Image* texture = nullptr;
            std::size_t frame_generation = 0;
            bool occupied = false;
        };
        std::vector<CachedPathPaint> _cached_path_paints;
        std::size_t _path_paint_frame_generation = 1;
        std::size_t _path_paint_eviction_cursor = 0;
        std::size_t _active_path_paint_textures = 0;
        std::vector<Image*> _transient_path_paint_textures;
        std::size_t _transient_path_paint_texture_cursor = 0;

    public:
        // Consume the latest completed GPU duration without blocking. Unsupported
        // backends and frames without an available sample leave the argument intact.
        virtual bool take_gpu_time_ms(double&) noexcept { return false; }
    };
} // namespace gcanvas

#endif // GCANVAS_CONTEXT_HPP
