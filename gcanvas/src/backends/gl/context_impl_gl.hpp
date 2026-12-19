#ifndef GCANVAS_GL_CONTEXT_HPP
#define GCANVAS_GL_CONTEXT_HPP

#include "gcanvas/context.hpp"
#include "../../layer_region_plan.hpp"
#include "gl_backend.hpp"
#include "gl_api.hpp"
#include "../../frontend/frame_graph_2d.hpp"
#include "../../rhi/packet_device.hpp"

#include <string>
#include <vector>
#include <array>
#include <atomic>
#include <optional>

#include "gcanvas/vec2.hpp"
#include "gcanvas/color.hpp"
#include "image_impl_gl.hpp"
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
#include "../../shader_runtime.hpp"
#include "../../layer_effect_plan.hpp"
#endif

//#define UNIFORM_BUFFER_ARRAY_MAX_COUNT 65536*2
//#define UNIFORM_RECT_BUFFER_ARRAY_MAX_SIZE UNIFORM_BUFFER_ARRAY_MAX_COUNT * sizeof(uniform_rect)

namespace gcanvas
{
namespace GCANVAS_GL_PROFILE_NAMESPACE
{
    class ContextImplGl : public Context, public rhi::PacketDevice<ImageImplGl>
    {
    public:
        static constexpr int shader_texture_array_size = 10;
        static constexpr int shader_batch_capacity = GCANVAS_GL_SHADER_BATCH_CAPACITY;
        int MAX_UNIFORM_RECT_PER_BLOCK_COUNT = -1;

        struct uniform_rect
        {
            struct effect_values
            {
                float is_msdf;
                float shadow_blur_y;
                float reserved;
            };

            class color color;      // 32   1
            vec2 vertices[4];       // 64   2
            float border_radius[4]; // 32   1        
            float sampler_index;    //  
            float use_tint;         // 
            vec2 resolution;        // 32   1
            vec2 uvs[2];            // 32   1
            float line_width[4];    // 32   1
            float shadow_blur_x;    //
            effect_values effects;  // is_msdf, shadow_blur_y, reserved
        };
        static_assert(sizeof(uniform_rect) == 128,
                      "GL uniform_rect must match eight std140 vec4 slots");

        struct point_vertex
        {
            vec2 position;
        };

        enum draw_call_type
        {
            UNSET,
            COLOR,
            PATH,
            PATH_ERODE,
            PATH_INSET,
            SCISSOR,
            CONVEX_MASK,
            SCISSOR_CLEAR,
            TEXTURE_BATCH,
            LAYER_BEGIN,
            LAYER_END,
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
            MATERIAL_IMAGE,
#endif
        };
        struct draw_call_chain
        {
            int instance_index;
            int scissor_index;
            draw_call_type type;
            int path_index = -1;
            float layer_opacity = 1.0f;
            bool layer_filter = false;
            std::size_t layer_filter_index = 0;
        };
        struct path_draw
        {
            int instance_index;
            int mask_count;
            bool even_odd;
        };
        struct path_inset_draw
        {
            int instance_index;
            int original_mask_count;
            int shifted_base_count;
            int shifted_extra_count;
            int sample_count;
            bool original_even_odd;
            bool shifted_even_odd;
        };
        struct path_erode_draw
        {
            int instance_index;
            int base_mask_count;
            int erosion_mask_count;
            int sample_count;
            bool even_odd;
        };
        struct convex_mask_draw
        {
            int instance_index;
            int triangle_count;
        };
        struct scissor_primitive
        {
            GLint x;
            GLint y;
            GLsizei width;
            GLsizei height;
        };

       
        frontend::FrameGraph2D frame_graph_;
        GLuint primitive_programs_[2]{};
        GLuint primitive_buffers_[3]{};
        GLuint primitive_vao_{};
        GLint atlas_locations_[2]{};
        void create_primitive_programs();
        void draw_primitive(const rhi::DrawBatch& batch, const rhi::UnpackedPipelineKey& key);
        void upload_packet_texture(ImageImplGl& image) override { image.upload(); }
        void encode_packet(const rhi::FramePacket&, rhi::SurfaceTarget&) override;
        void notifyContextLost() noexcept override;
        void abandon_packet_texture(ImageImplGl& image) noexcept override
        {
            // Never delete names belonging to a lost EGL context.
            image._uploaded = false;
        }
        struct texture_batch
        {
            std::array<ImageImplGl*, shader_texture_array_size> images{};
            int count = 0;
        };
        std::vector<texture_batch> texture_batches;
        std::vector<std::unique_ptr<ImageImplGl>> image_versions_;

        //std::vector<vertex> rect_vertices = {{vec2(0)}, {vec2(1, 0)}, {vec2(0, 1)}, {vec2(1)}};
        std::vector<uint32_t> rect_indices = {0, 1, 2, 1, 3, 2};
        
        std::vector<point_vertex> rect_vertices = {
            {vec2(0)}, {vec2(1, 0)}, {vec2(0, 1)}, {vec2(1)}
        };

        std::vector<scissor_primitive> scissor_primitives = {};
        std::vector<draw_call_chain> draw_call_indices = {};
        std::vector<path_draw> path_draws = {};
        std::vector<path_erode_draw> path_erode_draws = {};
        std::vector<path_inset_draw> path_inset_draws = {};
        std::vector<convex_mask_draw> convex_mask_draws = {};
        int current_color_call_cnt = 0;
        draw_call_type current_type = UNSET;

        ///std::vector<uniform_rect> uniforms = {};
        std::vector<uniform_rect> storage = {};
        int last_uniform_cnt = 0;

        detail::GlHost _host;
        detail::GlPresentationMode _presentation;
        Backend _backend = Backend::OpenGL;
        const TargetAlphaMode _target_alpha;
        GLint capture_framebuffer_ = 0;
        void validate_capture_target() const;

        // Private targets, one per live nesting depth. Siblings reuse a target
        // in GL command order; the aggregate pool is bounded before recording.
        static constexpr std::size_t layer_depth_limit = 16U;
        struct layer_target
        {
            GLuint framebuffer = 0, texture = 0;
            GLuint msaa_framebuffer = 0, msaa_color = 0, msaa_stencil = 0;
        };
        std::array<layer_target, layer_depth_limit> layer_targets_{};
        std::size_t layer_target_count_ = 0;
        GLuint layer_program_ = 0;
        GLint layer_source_location_ = -1;
        GLint layer_opacity_location_ = -1;
        GLint layer_origin_location_ = -1;
        int layer_width_ = 0, layer_height_ = 0;
        int queued_layer_width_ = 0, queued_layer_height_ = 0;
        std::size_t layer_count_ = 0;
        std::size_t layer_depth_ = 0;
        std::size_t layer_peak_depth_ = 0;
        std::size_t layer_work_units_ = 0;
        bool layer_needs_filter_ = false;
        layer_target layer_filter_scratch_{};
        // A local frame has exactly one top-level scope; after end_layer
        // the plan remains queued until submission. Pool dimensions are
        // independent of the root surface extent.
        std::optional<detail::LayerRegionPlan> local_layer_region_;
        bool local_layer_pool_ = false;
        void begin_layer_impl(float opacity, bool filter, std::size_t added_work,
                              std::size_t filter_index = 0,
                              const detail::LayerRegionPlan* local = nullptr);
        void validate_layer_begin(float opacity, bool filter, std::size_t added_work,
                                  const detail::LayerRegionPlan* local) const;
        void set_local_layer_scissor(LayerPixelRect area) const;
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        // Exactly two admitted ABI slots: Gaussian5 and Gaussian17. Never
        // replace a pinned identity or grow a program cache with parameter changes.
        struct layer_filter_program
        {
            std::optional<ShaderAsset> asset;
            GLuint program = 0;
            GLint source_location = -1;
        };
        std::array<layer_filter_program, 2> layer_filter_programs_{};
        struct layer_filter_parameters
        {
            std::array<std::array<std::uint8_t, 48>, detail::kMaxLayerFragmentPasses> blocks{};
            detail::LayerEffectPlan effect;
        };
        // Indexed by recorded LAYER_BEGIN, retained through replay. Distinct
        // sibling/nested groups must never observe the last recorded weights.
        std::vector<layer_filter_parameters> layer_filter_parameters_;
        void record_effect_layer(float opacity, const LayerEffectStage* stages,
                                 std::size_t count, const LayerPixelRect* source,
                                 const LayerPixelRect* requested);
        void prepare_layer_filter(std::size_t program_index);
        void execute_layer_filter(layer_target& source, const layer_filter_parameters& parameters);
#endif
        void prepare_layer_target();
        static void destroy_layer_target(layer_target& target) noexcept;
        void release_layer_targets() noexcept;
        void release_layer_target() noexcept;

        const detail::GlRuntime* _runtime = nullptr;
        const char* _vertex_shader_source = nullptr;
        const char* _fragment_shader_source = nullptr;

        std::atomic<bool> resizing = false;
        std::atomic<bool> rendering = false;
        bool headless = false;
        bool dirty = true;
        

        int shaderProgram = 0;
        int instance_offset_location = -1;

        GLuint vertex_array_object{};
        GLuint vertex_buffer{};
        GLuint index_buffer{};
        bool use_uniform_rects_ = false;

        GLuint storageBuffer{};

#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        struct image_program
        {
            const Shader* shader;
            GLuint program;
        };
        struct shader_program_binding
        {
            const Shader* shader;
            std::size_t program_index;
        };
        struct image_material_draw
        {
            ImageImplGl* image;
            std::size_t program_index;
            std::size_t parameter_offset;
            std::size_t parameter_size;
        };

        std::unique_ptr<shader::RuntimeResources> shader_resources;
        std::vector<image_program> image_programs;
        std::vector<shader_program_binding> shader_program_bindings;
        std::vector<image_material_draw> image_material_draws;
        std::vector<std::uint8_t> image_parameter_bytes;
        Material* default_image_material = nullptr;
        GLuint image_renderer_buffer = 0;
        GLuint image_material_buffer = 0;
        std::uint64_t material_programs_created = 0;
        std::uint64_t material_cache_hits = 0;
#endif

        explicit ContextImplGl(const detail::GlCreateInfo& create_info);
        ~ContextImplGl() override;

        Backend backend() const noexcept override { return _backend; }
        void stroke_rect(float x, float y, float width, float height) override;
        void stroke_rounded_rect(float x, float y, float width, float height,
                                 float border_radius) override;
        void stroke_rounded_rect(float x, float y, float width, float height, float radius_nw,
                                 float radius_ne, float radius_se, float radius_sw) override;
        void stroke_circle(float x, float y, float radius) override;
        void stroke_ellipse(float x, float y, float radius_x, float radius_y) override;
        void fill_rect(float x, float y, float width, float height) override;
        void fill_rounded_rect(float x, float y, float width, float height,
                               float border_radius) override;
        void fill_rounded_rect(float x, float y, float width, float height, float radius_nw,
                               float radius_ne, float radius_se, float radius_sw) override;
        void fill_circle(float x, float y, float radius) override;
        void fill_ellipse(float x, float y, float radius_x, float radius_y) override;
        void draw_text(float x, float y, std::string text) override;
        void draw_text(float x, float y, std::u32string text) override;
        void draw_text(float x, float y, std::string text,
                       const Transform& transform) override;
        void draw_text(float x, float y, std::u32string text,
                       const Transform& transform) override;
        void draw_image(float x, float y, float width, float height, Image& image,
                        bool tint = false) override;
        void draw_image(float x, float y, float width, float height, Image& image,
                        const Transform& transform, bool tint = false) override;
        void draw_image(float x, float y, float width, float height, Image& image, float src_x,
                        float src_y, float src_width, float src_height,
                        bool tint = false) override;
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        Shader& create_shader(const ShaderAsset& asset) override;
        Material& create_material(Shader& shader) override;
        ShaderRuntimeStats shader_runtime_stats() const override;
        void draw_image(float x, float y, float width, float height, Image& image,
                        Material& material, const Transform& transform = {}) override;
        void draw_image(float x, float y, float width, float height, Image& image,
                        Material& material, float src_x, float src_y, float src_width,
                        float src_height, const Transform& transform = {}) override;
#endif
        void draw_rounded_image(float x, float y, float width, float height, Image& image,
                                float border_radius, bool tint = false) override;
        void draw_rounded_image(float x, float y, float width, float height, Image& image,
                                float radius_nw, float radius_ne, float radius_se, float radius_sw,
                                bool tint = false) override;
        void draw_rounded_image(float x, float y, float width, float height, Image& image,
                                float radius_nw, float radius_ne, float radius_se, float radius_sw,
                                float src_x, float src_y, float src_width, float src_height,
                                bool tint = false) override;
        void draw_circle_shadow(float x, float y, float radius, float shadow_size) override;
        void draw_rect_shadow(float x, float y, float width, float height,
                              float shadow_size) override;
        void draw_rounded_rect_shadow(float x, float y, float width, float height,
                                      float border_radius, float shadow_size) override;
        void draw_rounded_rect_shadow(float x, float y, float width, float height, float radius_nw,
                                      float radius_ne, float radius_se, float radius_sw,
                                      float shadow_size) override;
        void set_clear_color(color value) override;
        void set_rect_mask(float x, float y, float width, float height) override;
        void set_convex_mask(const std::vector<vec2>& vertices) override;
        void remove_rect_mask() override;
        LayerLimits layer_limits() const noexcept override
        {
            const auto depth = _resource_limits.max_layer_depth;
            const bool same_extent = layer_width_ == _width && layer_height_ == _height;
            LayerLimits limits{depth < layer_depth_limit ? depth : layer_depth_limit,
                    _resource_limits.max_layers_per_frame, _resource_limits.max_layer_pixels,
                    _resource_limits.max_layer_work_pixels, 1U,
                    same_extent ? layer_target_count_ : 0U,
                    same_extent && layer_filter_scratch_.framebuffer ? 1U : 0U};
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
            limits.gaussian5 = true;
            limits.gaussian17 = true;
            limits.max_effect_stages = kMaxLayerEffectStages;
            limits.local_effect_layers = true;
            if (local_layer_pool_)
                limits.retained_local_pixels = static_cast<std::size_t>(layer_width_) *
                    static_cast<std::size_t>(layer_height_) *
                    (layer_target_count_ + (layer_filter_scratch_.framebuffer ? 1U : 0U));
#endif
            return limits;
        }
        void begin_layer(float opacity) override;
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        void begin_gaussian_layer(float opacity, const ShaderAsset& asset) override;
        void begin_gaussian_layer(float opacity, const ShaderAsset& asset,
                                  int radius, double sigma) override;
        void begin_effect_layer(float opacity, const LayerEffectStage* stages,
                                std::size_t count) override;
        bool select_local_effect_layer(float opacity, const LayerEffectStage* stages,
                                       std::size_t count, LayerPixelRect source,
                                       LayerPixelRect requested_output) const override;
        void begin_local_effect_layer(float opacity, const LayerEffectStage* stages,
                                      std::size_t count, LayerPixelRect source,
                                      LayerPixelRect requested_output) override;
#endif
        void end_layer() override;
        void draw_frame() override;
        void present_frame() override;
        std::vector<std::uint8_t> read_pixels() override;
        void resize_context(int width, int height) override;
        void set_vsync(bool enabled) override;
        Image& create_image(const std::string& file_path, ImageConfig config = {}) override;
        Image& create_image(int width, int height, int components, const unsigned char* data,
                            std::size_t size, ImageConfig config = {}) override;
        Font& create_font(const std::string& file_path) override;
        Font& create_font(const unsigned char* buffer, std::size_t size) override;

        void configure_surface();
        void create_uniform_buffer();
        //void create_storage_buffer();
        void create_vertex_array();
        void create_shader_programm();
        void initialize_resources();
        void update_viewport(uint32_t width, uint32_t height);
        void cleanup() noexcept;

        bool shared_retained_ = false;

        void update_uniform_buffer();
        //void update_storage_buffer();

        void queue_color_call();
        void clear_draw_queue() noexcept;
    protected:
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        void initialize_image_materials();
        void realize_image_shader(const Shader& shader);
        void queue_default_image(float x, float y, float width, float height, Image& image,
                                 float src_x, float src_y, float src_width, float src_height,
                                 const Transform& transform, bool tint);
        void draw_image_material(const draw_call_chain& command);
#endif
        int frame_sampler(ImageImplGl& image);
        void register_image(Image* image) override;
        void register_font(Font* font) override;
        void update_image(Image* image) override;
        void prepare() override;
        bool is_surface_suspended() const noexcept override { return headless; }
        void submit_path_geometry(const detail::PathGeometry& geometry) override;
        void draw_tessellated_path_blur(const Path& path, const Paint& paint,
                                        float line_width, const ShadowKernel& kernel,
                                        float source_alpha,
                                        const Transform& transform) override;
        void draw_text_alpha_mask(float x, float y, std::u32string text, float erosion_radius,
                                  const Transform& transform) override;
        void draw_image_alpha_mask(float x, float y, float width, float height, Image& image,
                                   float erosion_radius, const Transform& transform) override;
        void draw_tessellated_path_eroded_shadow(
            const Path& path, float erosion_radius, const ShadowKernel& kernel,
            const Transform& transform) override;
        void draw_tessellated_path_inset_shadow(
            const Path& path, float line_width, float offset_x, float offset_y,
            const ShadowKernel& kernel, float dilation_radius,
            const Transform& transform) override;
        void draw_text_inset_alpha_mask(float x, float y, std::u32string text,
                                        float sample_offset_x, float sample_offset_y,
                                        float dilation_radius,
                                        const Transform& transform) override;
        void draw_image_inset_alpha_mask(float x, float y, float width, float height,
                                         Image& image, float sample_offset_x,
                                         float sample_offset_y,
                                         float dilation_radius,
                                         const Transform& transform) override;
        void draw_inset_shadow(const InsetShadow& shadow) override;
        void draw_text_impl(float x, float y, const std::u32string& text,
                            const Transform& transform, bool alpha_mask,
                            const vec2* inset_sample_offset = nullptr,
                            float morphology_radius = 0.0f);
    };

} // namespace GCANVAS_GL_PROFILE_NAMESPACE
} // namespace gcanvas

#endif // GCANVAS_GL_CONTEXT_HPP
