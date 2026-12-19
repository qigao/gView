#ifndef GCANVAS_VULKAN_CONTEXT_HPP
#define GCANVAS_VULKAN_CONTEXT_HPP

#include "../../frontend/frame_graph_2d.hpp"
#include "../../rhi/packet_device.hpp"
#include <map>
#include <array>
#include <atomic>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "gcanvas/backends/vulkan.hpp"
#include "gcanvas/color.hpp"
#include "gcanvas/context.hpp"
#include "../../layer_region_plan.hpp"
#include "gcanvas/vec2.hpp"
#include "image_impl_vulkan.hpp"
#include "vertex.hpp"
#include "vulkan_shared_info.hpp"
#include "vulkan_utils.hpp"

#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
#include "../../shader_runtime.hpp"
#include "../../layer_effect_plan.hpp"
#include <map>
#include <optional>
#include <tuple>
#include <utility>
#endif

namespace gcanvas
{
    class ContextImplVulkan : public Context, public rhi::PacketDevice<ImageImplVulkan>
    {
    public:
        struct uniform_rect
        {
            struct effect_values
            {
                float is_msdf;
                float shadow_blur_y;
                float reserved;
            };

            class color color;      // 16   1
            vec2 vertices[4];       // 32   2
            float border_radius[4]; // 16   1
            float sampler_index;    //
            float use_tint;         //
            vec2 resolution;        // 16   1
            vec2 uvs[2];            // 16   1
            float line_width[4];    // 16   1
            float shadow_blur_x;    //
            effect_values effects;  // is_msdf, shadow_blur_y, reserved
        };                          // 128

#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
        static_assert(sizeof(uniform_rect) == 128U);
        static_assert(offsetof(uniform_rect, color) == 0U);
        static_assert(offsetof(uniform_rect, vertices) == 16U);
        static_assert(offsetof(uniform_rect, border_radius) == 48U);
        static_assert(offsetof(uniform_rect, sampler_index) == 64U);
        static_assert(offsetof(uniform_rect, uvs) == 80U);
        static_assert(offsetof(uniform_rect, line_width) == 96U);
        static_assert(offsetof(uniform_rect, shadow_blur_x) == 112U);
#endif

        static constexpr std::size_t uniform_rect_capacity = 65536U * 2U;
        static constexpr std::size_t initial_storage_capacity = 1024U;
        static constexpr VkDeviceSize uniform_rect_buffer_size =
            uniform_rect_capacity * sizeof(uniform_rect);
        // A submitted slot remains immutable until its fence signals; two slots let CPU recording
        // overlap the previous GPU submission without retaining any scene or draw command.
        static constexpr std::size_t frames_in_flight = 2U;
        static constexpr std::uint32_t invalid_image_index =
            std::numeric_limits<std::uint32_t>::max();

        struct draw_sequence
        {
            int start_index;
            VkRect2D scissor;
            std::uint32_t mask_instance_index = 0;
            std::uint32_t mask_triangle_count = 0;
            bool convex_mask_active = false;
        };
        using path_draw = frontend::PathDraw;

        static constexpr VkSampleCountFlagBits msaa_samples = VK_SAMPLE_COUNT_4_BIT;
#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
        static constexpr std::size_t layer_depth_limit = 16U;
        struct layer_target
        {
            VkImage image = VK_NULL_HANDLE, msaa_image = VK_NULL_HANDLE, stencil = VK_NULL_HANDLE;
            VmaAllocation image_allocation = nullptr, msaa_allocation = nullptr,
                          stencil_allocation = nullptr;
            VkImageView view = VK_NULL_HANDLE, msaa_view = VK_NULL_HANDLE,
                        stencil_view = VK_NULL_HANDLE;
            VkFramebuffer framebuffer = VK_NULL_HANDLE;
            VkFramebuffer filter_framebuffer = VK_NULL_HANDLE;
            VkDescriptorPool descriptor_pool = VK_NULL_HANDLE;
            VkDescriptorSet texture_set = VK_NULL_HANDLE;
        };
#endif
        using ImageVersions = std::vector<std::shared_ptr<ImageImplVulkan>>;
        ImageVersions image_versions_;
        std::size_t reserved_samplers_ = 0;

        struct frame_resources
        {
            ImageVersions image_versions;
            VkDescriptorPool primitive_pool{};
            VkBuffer primitive_buffer{};
            VmaAllocation primitive_allocation{};
            std::size_t primitive_capacity = 0;
            std::size_t primitive_set_capacity = 0;
            std::map<std::uint32_t, VkDescriptorSet> primitive_sets;
            void* primitive_mapped = nullptr;
            VkBuffer storage_buffer = VK_NULL_HANDLE;
            VmaAllocation storage_allocation = nullptr;
            void* storage_mapped_data = nullptr;
            std::size_t storage_capacity = 0U;
            VkDescriptorSet descriptor_set = VK_NULL_HANDLE;
            VkSemaphore image_available = VK_NULL_HANDLE;
            VkSemaphore rendering_complete = VK_NULL_HANDLE;
            VkFence render_fence = VK_NULL_HANDLE;
            VkQueryPool timestamps = VK_NULL_HANDLE;
            bool timestamps_pending = false;
#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
            VkBuffer material_buffer = VK_NULL_HANDLE;
            VmaAllocation material_allocation = nullptr;
            void* material_mapped_data = nullptr;
            VkDeviceSize material_capacity = 0;
            VkDescriptorPool material_pool = VK_NULL_HANDLE;
            std::uint32_t material_shader_capacity = 0;
            std::uint32_t material_image_capacity = 0;
            VkDescriptorSet image_renderer_set = VK_NULL_HANDLE;
            std::map<const Shader*, VkDescriptorSet> material_sets;
            std::map<ImageImplVulkan*, VkDescriptorSet> image_sets;
            std::array<layer_target, layer_depth_limit> layer_targets{};
            std::size_t layer_target_count = 0;
            VkExtent2D layer_extent{};
            bool local_layer_pool = false;
            layer_target layer_filter_scratch{};
            // One descriptor per admitted ABI, with its exact block range.
            std::array<VkDescriptorSet, 2> layer_filter_material_sets{};
            // One dynamic offset per pass, backed by this completed slot's UBO.
            std::vector<std::array<std::uint32_t, detail::kMaxLayerFragmentPasses>> layer_filter_offsets;
#endif
        };

#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
        struct material_image_draw
        {
            std::uint32_t instance_index;
            std::uint32_t parameter_offset;
            const Shader* shader;
            ImageImplVulkan* image;
            bool layer_composite = false;
            std::size_t layer_target_index = 0;
        };

        struct image_pipeline_resources
        {
            VkShaderModule fragment = VK_NULL_HANDLE;
            VkPipeline regular = VK_NULL_HANDLE;
            VkPipeline clipped = VK_NULL_HANDLE;
            std::string payload;
            shader::Schema schema;
            shader::BindingPlan plan;
        };

        std::unique_ptr<shader::RuntimeResources> shader_runtime_;
        Shader* default_image_shader_ = nullptr;
        Material* default_image_material_ = nullptr;
        std::map<std::tuple<std::string, std::uint64_t, TargetAlphaMode>,
                 image_pipeline_resources> image_pipelines_;
        std::vector<material_image_draw> material_image_draws_;
        std::vector<std::uint8_t> material_parameters_;
        VkDeviceSize material_alignment_ = 1;
        VkDescriptorSetLayout image_renderer_layout_ = VK_NULL_HANDLE;
        VkDescriptorSetLayout image_material_layout_ = VK_NULL_HANDLE;
        VkDescriptorSetLayout image_texture_layout_ = VK_NULL_HANDLE;
        VkPipelineLayout image_pipeline_layout_ = VK_NULL_HANDLE;
        VkShaderModule image_vertex_module_ = VK_NULL_HANDLE;
        std::uint64_t image_programs_created_ = 0;
        std::uint64_t image_pipelines_created_ = 0;
        std::uint64_t image_cache_hits_ = 0;

        // One private target per live depth in each existing frame slot.
        // Managed windows wait on that slot's fence; external hosts complete it.
        struct layer_scope
        {
            draw_sequence parent_clip{};
            float opacity = 1.0f;
            bool filter = false;
            std::size_t filter_index = 0;
        };
        struct layer_boundary
        {
            std::size_t sequence;
            std::uint32_t instance;
            std::size_t target;
            bool begin;
            bool filter;
            std::size_t filter_index = 0;
        };
        std::array<layer_scope, layer_depth_limit> layer_scopes_{};
        std::vector<layer_boundary> layer_boundaries_;
        std::size_t layer_depth_ = 0, layer_peak_depth_ = 0, layer_count_ = 0;
        std::size_t layer_work_units_ = 0;
        bool layer_needs_filter_ = false;
        std::optional<detail::LayerRegionPlan> local_layer_region_;
        struct layer_filter_program
        {
            std::optional<ShaderAsset> asset;
            VkPipeline pipeline = VK_NULL_HANDLE;
        };
        // Exactly two pinned semantic ABI slots, independent of frame slots.
        std::array<layer_filter_program, 2> layer_filter_programs_{};
        struct layer_filter_snapshot
        {
            std::array<std::array<float, 9>, kMaxLayerEffectStages> weights{};
            detail::LayerEffectPlan effect;
        };
        // Native normalized weights copied at enqueue; fixed Gaussian5
        // uses a placeholder entry. Axis steps are packed at submission.
        std::vector<layer_filter_snapshot> layer_filter_weights_;
        void begin_layer_impl(float opacity, bool filter, std::size_t work,
                              std::size_t filter_index = 0,
                              const detail::LayerRegionPlan* local = nullptr);
        void validate_layer_begin(float opacity, bool filter, std::size_t added_work,
                                  const detail::LayerRegionPlan* local) const;
        void record_effect_layer(float opacity, const LayerEffectStage* stages,
                                 std::size_t count, const LayerPixelRect* source,
                                 const LayerPixelRect* requested);
        VkExtent2D layer_extent(const detail::LayerRegionPlan* local) const noexcept;
        static std::size_t retained_layer_pixels(const frame_resources& frame) noexcept;
        static void release_layer_slot(frame_resources& frame) noexcept;
        void prepare_layer_filter_pipeline(std::size_t program_index);
        VkRenderPass layer_clear_pass_ = VK_NULL_HANDLE;
        VkRenderPass layer_resume_pass_ = VK_NULL_HANDLE;
        VkRenderPass layer_filter_pass_ = VK_NULL_HANDLE;
        VkSampler layer_sampler_ = VK_NULL_HANDLE;
        VkPipeline layer_pipeline_ = VK_NULL_HANDLE, layer_clipped_pipeline_ = VK_NULL_HANDLE;
        VkPipeline layer_child_pipeline_ = VK_NULL_HANDLE, layer_child_clipped_pipeline_ = VK_NULL_HANDLE;
        void prepare_layer_resources(frame_resources& frame);
        static void destroy_layer_target(layer_target& target) noexcept;
        void destroy_layer_resources() noexcept;
        std::uint32_t enqueue_layer_composite(float opacity, std::size_t target);
        void record_layer_frame(VkCommandBuffer command_buffer, VkFramebuffer framebuffer,
                                VkDescriptorSet descriptor_set);
#endif

        ImageImplVulkan* dummy = nullptr;
        VkDescriptorSetLayout primitive_set_layout_{};
        VkPipelineLayout primitive_layout_{};
        void upload_packet_texture(ImageImplVulkan& image) override { image.upload(commandPool, queue); }
        void encode_packet(const rhi::FramePacket&, rhi::SurfaceTarget&) override;
        void upload_primitives(frame_resources&);
        void release_primitives(frame_resources&) noexcept;
        std::vector<ImageImplVulkan*> images;

        // std::vector<vertex> rect_vertices = {{vec2(0)}, {vec2(1, 0)}, {vec2(0, 1)}, {vec2(1)}};
        std::vector<uint32_t> rect_indices = {0, 1, 2, 1, 3, 2};

        std::vector<point_vertex> rect_vertices = {
            {vec2(0)}, {vec2(1, 0)}, {vec2(0, 1)}, {vec2(1)}};

        std::vector<draw_sequence> draw_sequence_chain = {};
        std::vector<path_draw> path_draws = {};
        std::vector<vec2> path_sample_offsets = {};

        /// std::vector<uniform_rect> uniforms = {};
        std::vector<uniform_rect> storage = {};
        std::uint32_t texture_array_size = 0;

        vulkan::Host _host;
        bool _vsync = true;

        std::atomic<bool> resizing = false;
        std::atomic<bool> rendering = false;
        bool headless = false;
        bool dirty = true;
        bool swapchain_suboptimal = false;

        // Valid only while rendering is true: submitted by draw_frame(), consumed by
        // present_frame(). The context is single-thread driven despite atomic lifecycle flags.
        uint32_t imageIndex = invalid_image_index;

        VkClearValue clearValue = {};
        const TargetAlphaMode target_alpha_ = TargetAlphaMode::CanvasAdditive;
        void validate_capture_target() const;
        VkFormat selectedImageFormat;
        VkFormat renderPassImageFormat = VK_FORMAT_UNDEFINED;
        VkFormat renderPassStencilFormat = VK_FORMAT_UNDEFINED;
        VkExtent2D swapchainExtent{};

        VkSurfaceKHR surface{};
        VkQueue queue{};
        VkSwapchainKHR swapchain = VK_NULL_HANDLE;
        std::vector<VkImage> swapchainImages;
        uint32_t swapchainImageCount = 0;
        std::vector<VkImageView> imageViews;
        VkFormat stencilFormat = VK_FORMAT_UNDEFINED;
        std::vector<VkImage> msaaColorImages;
        std::vector<VmaAllocation> msaaColorAllocations;
        std::vector<VkImageView> msaaColorImageViews;
        std::vector<VkImage> stencilImages;
        std::vector<VmaAllocation> stencilAllocations;
        std::vector<VkImageView> stencilImageViews;
        VkShaderModule fragShaderModule{};
        VkShaderModule vertShaderModule{};
        VkPipelineLayout pipelineLayout{};
        VkRenderPass renderPass{};
        struct legacy_pipeline_set
        {
            VkPipeline pipeline{};
            VkPipeline clippedPipeline{};
            VkPipeline convexMaskPipeline{};
            std::array<std::array<VkPipeline, 2>, 2> primitives{};
            static constexpr auto preset_count =
                static_cast<std::size_t>(rhi::StencilPreset::InsetSourceInvert) + 1;
            std::array<std::array<VkPipeline, 2>, preset_count> paths{};

            VkPipeline& path(rhi::StencilPreset op, bool clip)
            {
                return paths[static_cast<std::size_t>(op)][clip];
            }

            VkPipeline path(rhi::StencilPreset op, bool clip) const
            {
                return paths[static_cast<std::size_t>(op)][clip];
            }
        };
        legacy_pipeline_set root_pipelines_{};
#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
        legacy_pipeline_set child_pipelines_{};
#endif
        std::vector<VkFramebuffer> frameBuffers;
        VkCommandPool commandPool{};
        std::vector<VkCommandBuffer> commandBuffers;

        VkBuffer indexBuffer{};
        VmaAllocation indexBufferAllocation = nullptr;

        VkDescriptorSetLayout descriptorSetLayout{};
        VkDescriptorPool descriptorPool{};
        std::array<frame_resources, frames_in_flight> frameResources{};
        std::vector<VkFence> imagesInFlight;
        std::size_t currentFrame = 0U;
        std::uint64_t timestamp_mask_ = 0;
        double timestamp_ms_ = 0;
        double gpu_time_ms_ = 0;
        bool timing_requested_ = false;

        explicit ContextImplVulkan(const vulkan::CreateInfo& create_info);
        explicit ContextImplVulkan(const vulkan::ExternalCreateInfo& create_info);
        ~ContextImplVulkan() override;

        Backend backend() const noexcept override { return Backend::Vulkan; }
        bool take_gpu_time_ms(double& milliseconds) noexcept override
        {
            timing_requested_ = true;
            if (gpu_time_ms_ <= 0)
                return false;
            milliseconds = gpu_time_ms_;
            gpu_time_ms_ = 0;
            return true;
        }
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
#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
        Shader& create_shader(const ShaderAsset& asset) override;
        Material& create_material(Shader& shader) override;
        ShaderRuntimeStats shader_runtime_stats() const override;
        void draw_image(float x, float y, float width, float height, Image& image,
                        Material& material, const Transform& transform = {}) override;
        void draw_image(float x, float y, float width, float height, Image& image,
                        Material& material, float src_x, float src_y,
                        float src_width, float src_height,
                        const Transform& transform = {}) override;

        void initialize_material_runtime();
        void destroy_material_runtime() noexcept;
        void destroy_image_pipelines() noexcept;
        image_pipeline_resources& image_pipeline(const Shader& shader)
        {
            return image_pipeline(shader, target_alpha_);
        }
        image_pipeline_resources& image_pipeline(const Shader& shader, TargetAlphaMode mode);
        void enqueue_material_image(float x, float y, float width, float height,
                                    Image& image, const MaterialSnapshot& snapshot,
                                    float src_x, float src_y, float src_width,
                                    float src_height, const Transform& transform);
        void enqueue_default_image(float x, float y, float width, float height,
                                   Image& image, bool tint, float src_x, float src_y,
                                   float src_width, float src_height, const Transform& transform);
        void update_material_storage(frame_resources& frame);
        void record_material_batch(VkCommandBuffer command_buffer, const rhi::DrawBatch& batch,
                                   bool clipped, TargetAlphaMode mode);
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
#ifdef GCANVAS_ENABLE_SHADER_RUNTIME
        LayerLimits layer_limits() const noexcept override
        {
            if ((external_target_ && target_alpha_ != TargetAlphaMode::PremultipliedSourceOver) ||
                (selectedImageFormat != VK_FORMAT_R8G8B8A8_UNORM &&
                 selectedImageFormat != VK_FORMAT_B8G8R8A8_UNORM))
                return {};
            const auto depth = _resource_limits.max_layer_depth;
            auto count = _resource_limits.max_layers_per_frame;
            if (count > uniform_rect_capacity) count = uniform_rect_capacity;
            if (count > _resource_limits.max_material_draws) count = _resource_limits.max_material_draws;
            std::size_t retained_depth = 0, local_pixels = 0;
            bool scratch = false;
            for (const auto& frame : frameResources)
            {
                if (frame.local_layer_pool)
                    local_pixels += retained_layer_pixels(frame);
                if (frame.layer_extent.width == swapchainExtent.width &&
                    frame.layer_extent.height == swapchainExtent.height)
                {
                    if (frame.layer_target_count > retained_depth)
                        retained_depth = frame.layer_target_count;
                    scratch = scratch || frame.layer_filter_scratch.filter_framebuffer != VK_NULL_HANDLE;
                }
            }
            return {depth < layer_depth_limit ? depth : layer_depth_limit, count,
                    _resource_limits.max_layer_pixels, _resource_limits.max_layer_work_pixels,
                    external_target_ ? 1U : frames_in_flight, retained_depth,
                    scratch ? 1U : 0U, true, true, kMaxLayerEffectStages, true, local_pixels};
        }
        void begin_layer(float opacity) override;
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
        void end_layer() override;
#endif
        void set_clear_color(color value) override;
        void set_rect_mask(float x, float y, float width, float height) override;
        void set_convex_mask(const std::vector<vec2>& vertices) override;
        void remove_rect_mask() override;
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

        void initialize_limits();
        void create_surface();
        void create_queue();
        void create_swapchain();
        void check_surface_support();
        void create_image_views();
        void create_msaa_attachments();
        void destroy_msaa_attachments() noexcept;
        void create_render_pass();
        VkRenderPass create_target_render_pass(bool resume, bool segmented = false);
        VkRenderPass create_filter_render_pass();
        void create_descriptor_set_layout();
        void create_pipeline();
        void create_legacy_pipelines(legacy_pipeline_set& target, TargetAlphaMode mode);
        void destroy_legacy_pipelines(legacy_pipeline_set& target) noexcept;
        const legacy_pipeline_set& legacy_pipelines(TargetAlphaMode mode) const noexcept;
        void destroy_pipeline_resources() noexcept;
        void create_framebuffer();
        void create_command_pool();
        void create_command_buffers();
        void create_index_buffers();
        void create_storage_buffer();
        void ensure_storage_capacity(frame_resources& frame, std::size_t required_rects);
        void release_swapchain_targets() noexcept;
        void create_descriptor_pool();
        void create_descriptor_set();
        void record_command_buffer(std::uint32_t image_index, VkDescriptorSet descriptor_set);
        void record_draw_commands(VkCommandBuffer command_buffer, VkFramebuffer framebuffer,
                                  VkDescriptorSet descriptor_set);
        frontend::FrameGraph2D frame_graph_;
        rhi::FramePacket packet_;
        rhi::FramePacket compile_frame();
        void record_draw_pass(VkCommandBuffer command_buffer, VkDescriptorSet descriptor_set,
                              const rhi::RenderPassCmd& pass, TargetAlphaMode mode,
                              const detail::LayerRegionPlan* local = nullptr);
        void record_external_frame();
        void sync_external_target();
        void append_uniform(uniform_rect value);
        void clear_draw_queue();
        void reset_frame_state() noexcept;
        void create_semaphores();
        void initialize_resources();

        void update_storage(frame_resources& frame);
        void update_swapchain(uint32_t width, uint32_t height);
        void update_image_descriptor(ImageImplVulkan& image);
        int legacy_sampler_index(ImageImplVulkan& image);
        void cleanup() noexcept;

        bool shared_retained_ = false;
        vulkan::ExternalTarget* external_target_ = nullptr;

    protected:
        void register_image(Image* image) override;
        void register_font(Font* font) override;
        void update_image(Image* image) override;
        void prepare() override;
        bool is_surface_suspended() const noexcept override { return headless; }
        std::size_t available_path_mesh_quads() const override;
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

} // namespace gcanvas

#endif // GCANVAS_VULKAN_CONTEXT_HPP
