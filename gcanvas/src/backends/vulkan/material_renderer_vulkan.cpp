#include "context_impl_vulkan.hpp"

#ifdef GCANVAS_ENABLE_SHADER_RUNTIME

#include "../../shader_builtins.hpp"
#include "../../layer_filter_contract.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <tuple>

namespace gcanvas
{
namespace
{

using Pipeline = ContextImplVulkan::image_pipeline_resources;

template <class T>
void reserve_command(std::vector<T>& values, std::size_t limit)
{
    if (values.size() < values.capacity()) return;
    const auto growth = (std::max)(values.capacity() / 2U, std::size_t{1});
    const auto capacity = values.capacity() > limit - (std::min)(limit, growth)
        ? limit : values.capacity() + growth;
    values.reserve((std::min)(limit, (std::max)(values.size() + 1U, capacity)));
}

void destroy_pipeline(VkDevice device, Pipeline& value) noexcept
{
    if (value.clipped != VK_NULL_HANDLE) vkDestroyPipeline(device, value.clipped, nullptr);
    if (value.regular != VK_NULL_HANDLE) vkDestroyPipeline(device, value.regular, nullptr);
    if (value.fragment != VK_NULL_HANDLE) vkDestroyShaderModule(device, value.fragment, nullptr);
    value.clipped = value.regular = VK_NULL_HANDLE;
    value.fragment = VK_NULL_HANDLE;
}

bool same_schema(const shader::Schema& a, const shader::Schema& b)
{
    if (a.id != b.id || a.cpp_name != b.cpp_name || a.field_count != b.field_count) return false;
    for (std::size_t i = 0; i < a.field_count; ++i)
        if (a.fields[i].id != b.fields[i].id || a.fields[i].name != b.fields[i].name ||
            a.fields[i].type != b.fields[i].type || a.fields[i].defaults != b.fields[i].defaults)
            return false;
    return true;
}

bool same_plan(const shader::BindingPlan& a, const shader::BindingPlan& b)
{
    if (a.asset_abi != b.asset_abi || a.profile != b.profile || a.target != b.target ||
        a.entry != b.entry || a.block.name != b.block.name || a.block.size != b.block.size ||
        a.block.set != b.block.set || a.block.binding != b.block.binding ||
        a.block.field_count != b.block.field_count) return false;
    for (std::size_t i = 0; i < a.block.field_count; ++i)
    {
        const auto& x = a.block.fields[i];
        const auto& y = b.block.fields[i];
        if (std::tie(x.id, x.offset, x.matrix_stride, x.matrix_major, x.matrix_transposed) !=
            std::tie(y.id, y.offset, y.matrix_stride, y.matrix_major, y.matrix_transposed)) return false;
    }
    const auto& x = a.texture;
    const auto& y = b.texture;
    return std::tie(x.image_id, x.sampler_id, x.image_name, x.sampler_name, x.combined_name,
                    x.image_set, x.image_binding, x.sampler_set, x.sampler_binding, x.texture_unit) ==
           std::tie(y.image_id, y.sampler_id, y.image_name, y.sampler_name, y.combined_name,
                    y.image_set, y.image_binding, y.sampler_set, y.sampler_binding, y.texture_unit);
}

VkShaderModule shader_module(VkDevice device, const std::uint32_t* words, std::size_t count)
{
    VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    info.codeSize = count * sizeof(std::uint32_t);
    info.pCode = words;
    VkShaderModule module = VK_NULL_HANDLE;
    vku::err_check(vkCreateShaderModule(device, &info, nullptr, &module));
    return module;
}

VkPipeline create_image_pipeline(VkDevice device, VkRenderPass render_pass,
                                 VkPipelineLayout layout, VkShaderModule vertex,
                                 VkShaderModule fragment, bool clipped,
                                 TargetAlphaMode target_alpha, bool associated_source = false,
                                 bool replace = false,
                                 VkSampleCountFlagBits sample_count = ContextImplVulkan::msaa_samples)
{
    std::array<VkPipelineShaderStageCreateInfo, 2> stages{};
    for (auto& stage : stages)
    {
        stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stage.pName = "main";
    }
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vertex;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = fragment;
    VkPipelineVertexInputStateCreateInfo input{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkViewport viewport{};
    viewport.width = viewport.height = viewport.maxDepth = 1.0f;
    VkRect2D scissor{{0, 0}, {1, 1}};
    VkPipelineViewportStateCreateInfo view{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    view.viewportCount = view.scissorCount = 1;
    view.pViewports = &viewport;
    view.pScissors = &scissor;
    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.frontFace = VK_FRONT_FACE_CLOCKWISE;
    raster.lineWidth = 1.0f;
    VkPipelineMultisampleStateCreateInfo samples{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    samples.rasterizationSamples = sample_count;
    VkPipelineColorBlendAttachmentState attachment{};
    attachment.blendEnable = replace ? VK_FALSE : VK_TRUE;
    attachment.srcColorBlendFactor = associated_source
        ? VK_BLEND_FACTOR_ONE : VK_BLEND_FACTOR_SRC_ALPHA;
    attachment.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    attachment.colorBlendOp = VK_BLEND_OP_ADD;
    // The fixed Context target mode participates in every pipeline creation.
    // Shader/Material results still use straight RGBA; the capture attachment
    // stores associated RGB with source-over alpha, not accumulated alpha.
    attachment.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    attachment.dstAlphaBlendFactor = target_alpha == TargetAlphaMode::PremultipliedSourceOver
        ? VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA : VK_BLEND_FACTOR_ONE;
    attachment.alphaBlendOp = VK_BLEND_OP_ADD;
    attachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount = 1;
    blend.pAttachments = &attachment;
    VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    depth.depthCompareOp = VK_COMPARE_OP_ALWAYS;
    depth.stencilTestEnable = clipped ? VK_TRUE : VK_FALSE;
    depth.front.compareOp = VK_COMPARE_OP_EQUAL;
    depth.front.failOp = depth.front.depthFailOp = depth.front.passOp = VK_STENCIL_OP_KEEP;
    depth.front.compareMask = depth.front.reference =
        rhi::resolveStencilConfig(rhi::StencilPreset::TestClipBit, true).reference;
    depth.back = depth.front;
    const VkDynamicState states[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount = 2;
    dynamic.pDynamicStates = states;
    VkGraphicsPipelineCreateInfo info{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    info.stageCount = static_cast<std::uint32_t>(stages.size());
    info.pStages = stages.data();
    info.pVertexInputState = &input;
    info.pInputAssemblyState = &assembly;
    info.pViewportState = &view;
    info.pRasterizationState = &raster;
    info.pMultisampleState = &samples;
    info.pDepthStencilState = &depth;
    info.pColorBlendState = &blend;
    info.pDynamicState = &dynamic;
    info.layout = layout;
    info.renderPass = render_pass;
    VkPipeline pipeline = VK_NULL_HANDLE;
    vku::err_check(vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &pipeline));
    return pipeline;
}

} // namespace

void ContextImplVulkan::initialize_material_runtime()
{
    auto registry = std::make_unique<shader::RuntimeResources>(*this, shader::Target::Vulkan,
                                                               _resource_limits);
    VkPhysicalDeviceProperties properties{};
    vkGetPhysicalDeviceProperties(VulkanSharedInfo::getInstance()->bestPhysicalDevice, &properties);
    material_alignment_ = (std::max)(VkDeviceSize{1}, properties.limits.minUniformBufferOffsetAlignment);
    if (material_alignment_ > (std::numeric_limits<std::uint32_t>::max)() ||
        properties.limits.maxUniformBufferRange < kMaxMaterialParameterBytes)
        throw std::runtime_error("Vulkan material uniform limits do not support the shader profile");
    const VkDevice device = VulkanSharedInfo::getInstance()->device;
    std::array<VkDescriptorSetLayout, 3> layouts{};
    const auto create = [&](std::size_t index, const VkDescriptorSetLayoutBinding* bindings,
                            std::uint32_t count)
    {
        VkDescriptorSetLayoutCreateInfo info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
        info.bindingCount = count;
        info.pBindings = bindings;
        vku::err_check(vkCreateDescriptorSetLayout(device, &info, nullptr, &layouts[index]));
    };
    try
    {
        VkDescriptorSetLayoutBinding renderer{};
        renderer.binding = 0;
        renderer.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        renderer.descriptorCount = 1;
        renderer.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
        create(0, &renderer, 1);
        VkDescriptorSetLayoutBinding material{};
        material.binding = 0;
        material.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC;
        material.descriptorCount = 1;
        material.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        create(1, &material, 1);
        std::array<VkDescriptorSetLayoutBinding, 2> texture{};
        texture[0].binding = 0;
        texture[0].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        texture[1].binding = 1;
        texture[1].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLER;
        for (auto& binding : texture)
        {
            binding.descriptorCount = 1;
            binding.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        create(2, texture.data(), static_cast<std::uint32_t>(texture.size()));
    }
    catch (...)
    {
        for (auto layout : layouts)
            if (layout != VK_NULL_HANDLE) vkDestroyDescriptorSetLayout(device, layout, nullptr);
        throw;
    }
    image_renderer_layout_ = layouts[0];
    image_material_layout_ = layouts[1];
    image_texture_layout_ = layouts[2];
    shader_runtime_ = std::move(registry);
}

ContextImplVulkan::image_pipeline_resources& ContextImplVulkan::image_pipeline(
    const Shader& shader, TargetAlphaMode mode)
{
    // Context-local pipeline variants include the actual destination alpha
    // mode; a straight-output shader is shared semantically, not its blend state.
    const auto key = std::make_tuple(std::string(shader.asset().identity()),
                                     shader.layout_fingerprint(), mode);
    const auto found = image_pipelines_.find(key);
    if (found != image_pipelines_.end())
    {
        if (found->second.payload != shader.payload() ||
            !same_schema(found->second.schema, shader.asset().model().schema) ||
            !same_plan(found->second.plan, shader.plan()))
            throw std::invalid_argument("Vulkan shader cache identity has different code or layout metadata");
        ++image_cache_hits_;
        return found->second;
    }
    const VkDevice device = VulkanSharedInfo::getInstance()->device;
    if (image_pipeline_layout_ == VK_NULL_HANDLE)
    {
        const VkDescriptorSetLayout layouts[] = {image_renderer_layout_, image_material_layout_,
                                                 image_texture_layout_};
        VkPipelineLayoutCreateInfo info{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        info.setLayoutCount = 3;
        info.pSetLayouts = layouts;
        vku::err_check(vkCreatePipelineLayout(device, &info, nullptr, &image_pipeline_layout_));
    }
    if (image_vertex_module_ == VK_NULL_HANDLE)
    {
        const auto& words = shader::renderer_image_vertex_spirv();
        image_vertex_module_ = shader_module(device, words.data(), words.size());
    }
    Pipeline candidate;
    candidate.payload = shader.payload();
    candidate.schema = shader.asset().model().schema;
    candidate.plan = shader.plan();
    std::vector<std::uint32_t> words(candidate.payload.size() / sizeof(std::uint32_t));
    if (words.empty() || words.size() * sizeof(std::uint32_t) != candidate.payload.size())
        throw std::invalid_argument("Vulkan shader payload is not aligned SPIR-V");
    std::memcpy(words.data(), candidate.payload.data(), candidate.payload.size());
    try
    {
        candidate.fragment = shader_module(device, words.data(), words.size());
        candidate.regular = create_image_pipeline(device, renderPass, image_pipeline_layout_,
                                                   image_vertex_module_, candidate.fragment,
                                                   false, mode);
        candidate.clipped = create_image_pipeline(device, renderPass, image_pipeline_layout_,
                                                   image_vertex_module_, candidate.fragment,
                                                   true, mode);
        const auto inserted = image_pipelines_.emplace(key, std::move(candidate));
        ++image_programs_created_;
        image_pipelines_created_ += 2;
        return inserted.first->second;
    }
    catch (...)
    {
        destroy_pipeline(device, candidate);
        throw;
    }
}

Shader& ContextImplVulkan::create_shader(const ShaderAsset& asset)
{
    return shader_runtime_->create_shader(asset, [this](const Shader& shader) { image_pipeline(shader); });
}

Material& ContextImplVulkan::create_material(Shader& shader)
{
    return shader_runtime_->create_material(shader);
}

ShaderRuntimeStats ContextImplVulkan::shader_runtime_stats() const
{
    auto stats = shader_runtime_->stats();
    stats.programs_created = image_programs_created_;
    stats.pipelines_created = image_pipelines_created_;
    stats.cache_hits = image_cache_hits_;
    return stats;
}

void ContextImplVulkan::draw_image(float x, float y, float width, float height, Image& image,
                                  Material& material, const Transform& transform)
{
    draw_image(x, y, width, height, image, material, 0.0f, 0.0f,
                static_cast<float>(image.get_width()), static_cast<float>(image.get_height()), transform);
}

void ContextImplVulkan::draw_image(float x, float y, float width, float height, Image& image,
                                  Material& material, float src_x, float src_y,
                                  float src_width, float src_height, const Transform& transform)
{
    const auto snapshot = shader_runtime_->snapshot(material);
    // The fixed color matrix samples image UVs independent of the cropped target origin.
    if (local_layer_region_ && layer_depth_ != 0U && &material != default_image_material_ &&
        snapshot.shader->asset().identity() != shader::color_matrix_asset().identity())
        throw std::invalid_argument("Local effect capture does not admit custom image Material");
    enqueue_material_image(x, y, width, height, image, snapshot, src_x, src_y,
                            src_width, src_height, transform);
}

void ContextImplVulkan::enqueue_default_image(float x, float y, float width, float height,
                                              Image& image, bool tint, float src_x, float src_y,
                                              float src_width, float src_height,
                                              const Transform& transform)
{
    shader_runtime_->require_owner_thread();
    validate_resource(image);
    if (default_image_material_ == nullptr)
    {
        if (default_image_shader_ == nullptr)
            default_image_shader_ = &create_shader(shader::default_image_asset());
        default_image_material_ = &create_material(*default_image_shader_);
    }
    shader::set_default_image_tint(*default_image_material_,
                                   tint ? _fill_color : color(255, 255, 255, 255));
    const auto snapshot = shader_runtime_->snapshot(*default_image_material_);
    enqueue_material_image(x, y, width, height, image, snapshot, src_x, src_y,
                            src_width, src_height, transform);
}

void ContextImplVulkan::enqueue_material_image(float x, float y, float width, float height,
                                               Image& image, const MaterialSnapshot& snapshot,
                                               float src_x, float src_y, float src_width,
                                               float src_height, const Transform& transform)
{
    shader_runtime_->require_owner_thread();
    validate_resource(image);
    const auto quad = make_image_quad(x, y, width, height, transform);
    if (!std::isfinite(src_x) || !std::isfinite(src_y) || !std::isfinite(src_width) ||
        !std::isfinite(src_height) || !std::isfinite(src_x + src_width) || !std::isfinite(src_y + src_height))
        throw std::invalid_argument("Vulkan image crop bounds must be finite");
    if (width == 0.0f || height == 0.0f) return;
    if (material_image_draws_.size() >= _resource_limits.max_material_draws ||
        storage.size() >= uniform_rect_capacity)
        throw std::length_error("Vulkan material image draw limit reached");
    if (!snapshot.shader || snapshot.parameter_size == 0 ||
        snapshot.parameter_size > snapshot.parameters.size() ||
        snapshot.parameter_size != snapshot.shader->plan().block.size)
        throw std::logic_error("Vulkan material snapshot violates the shader binding plan");
    const VkDeviceSize offset = (material_parameters_.size() + material_alignment_ - 1U) /
                                material_alignment_ * material_alignment_;
    const VkDeviceSize end = offset + snapshot.parameter_size;
    if (end > (std::numeric_limits<std::uint32_t>::max)() ||
        end > (std::numeric_limits<std::size_t>::max)())
        throw std::length_error("Vulkan material uniform arena exceeds dynamic offset limits");

    // Prepare all allocations before publishing the paired geometry/command.
    reserve_command(storage, uniform_rect_capacity);
    reserve_command(material_image_draws_, (std::min)(uniform_rect_capacity,
                                                     _resource_limits.max_material_draws));
    material_parameters_.resize(static_cast<std::size_t>(end), 0);
    std::memcpy(material_parameters_.data() + offset, snapshot.parameters.data(), snapshot.parameter_size);
    uniform_rect record{};
    record.vertices[0] = quad.top_left;
    record.vertices[1] = quad.top_right;
    record.vertices[2] = quad.bottom_left;
    record.vertices[3] = quad.bottom_right;
    record.resolution = quad.resolution;
    record.uvs[0] = vec2(src_x / image.get_width(), src_y / image.get_height());
    record.uvs[1] = vec2((src_x + src_width) / image.get_width(),
                          (src_y + src_height) / image.get_height());
    const auto index = static_cast<std::uint32_t>(storage.size());
    storage.push_back(record);
    material_image_draws_.push_back({index, static_cast<std::uint32_t>(offset), snapshot.shader,
                                     static_cast<ImageImplVulkan*>(&image)});
}

std::uint32_t ContextImplVulkan::enqueue_layer_composite(float opacity, std::size_t target)
{
    const std::size_t instances = local_layer_region_ ? 2U : 1U;
    if (material_image_draws_.size() >= _resource_limits.max_material_draws ||
        storage.size() > uniform_rect_capacity - instances)
        throw std::length_error("Vulkan layer composite draw limit exceeded");

    // The existing default-image fragment multiplies all four channels by
    // tint. Here tint is group opacity, and a private associated-source
    // pipeline uses ONE rather than SRC_ALPHA. No ordinary Image is exposed.
    if (!default_image_material_)
    {
        if (!default_image_shader_)
            default_image_shader_ = &create_shader(shader::default_image_asset());
        default_image_material_ = &create_material(*default_image_shader_);
    }
    shader::set_default_image_tint(*default_image_material_,
        color(opacity, opacity, opacity, opacity));
    const auto snapshot = shader_runtime_->snapshot(*default_image_material_);
    if (snapshot.shader != default_image_shader_ || snapshot.parameter_size == 0 ||
        snapshot.parameter_size > snapshot.parameters.size() ||
        snapshot.parameter_size != snapshot.shader->plan().block.size)
        throw std::logic_error("Vulkan layer composite parameter ABI mismatch");

    const VkDeviceSize offset = (material_parameters_.size() + material_alignment_ - 1U) /
                                material_alignment_ * material_alignment_;
    const VkDeviceSize end = offset + snapshot.parameter_size;
    if (end > (std::numeric_limits<std::uint32_t>::max)() ||
        end > (std::numeric_limits<std::size_t>::max)())
        throw std::length_error("Vulkan layer composite uniform offset exceeded");
    reserve_command(storage, uniform_rect_capacity);
    if (local_layer_region_) storage.reserve(storage.size() + instances);
    reserve_command(material_image_draws_, (std::min)(uniform_rect_capacity,
                                                      _resource_limits.max_material_draws));
    material_parameters_.resize(static_cast<std::size_t>(end), 0);
    std::memcpy(material_parameters_.data() + offset, snapshot.parameters.data(),
                snapshot.parameter_size);
    // Physical full-target quad, independent of logical transform or DPI.
    uniform_rect record{};
    record.vertices[0] = vec2(-1, -1);
    record.vertices[1] = vec2(1, -1);
    record.vertices[2] = vec2(-1, 1);
    record.vertices[3] = vec2(1, 1);
    record.resolution = vec2(_width, _height);
    record.uvs[0] = vec2(0);
    record.uvs[1] = vec2(1);
    if (local_layer_region_)
    {
        // Private filter geometry fills the local viewport and samples the
        // whole tile. Parent geometry/UVs cover only the requested output.
        const auto tile = local_layer_region_->allocation;
        const auto out = local_layer_region_->output;
        const float w = static_cast<float>(tile.x1-tile.x0);
        const float h = static_cast<float>(tile.y1-tile.y0);
        record.resolution = vec2(w,h);
        storage.push_back(record);
        const auto nx = [&](int x) { return 2.0f*static_cast<float>(x)/static_cast<float>(_width)-1.0f; };
        const auto ny = [&](int y) { return 2.0f*static_cast<float>(y)/static_cast<float>(_height)-1.0f; };
        record.vertices[0] = vec2(nx(out.x0),ny(out.y0));
        record.vertices[1] = vec2(nx(out.x1),ny(out.y0));
        record.vertices[2] = vec2(nx(out.x0),ny(out.y1));
        record.vertices[3] = vec2(nx(out.x1),ny(out.y1));
        record.resolution = vec2(out.x1-out.x0,out.y1-out.y0);
        record.uvs[0] = vec2(static_cast<float>(out.x0-tile.x0)/w,
                             static_cast<float>(out.y0-tile.y0)/h);
        record.uvs[1] = vec2(static_cast<float>(out.x1-tile.x0)/w,
                             static_cast<float>(out.y1-tile.y0)/h);
    }
    const auto instance = static_cast<std::uint32_t>(storage.size());
    storage.push_back(record);
    material_image_draws_.push_back({instance,
        static_cast<std::uint32_t>(offset), snapshot.shader, nullptr, true, target});
    return instance;
}

void ContextImplVulkan::destroy_layer_target(layer_target& target) noexcept
{
    auto* shared = VulkanSharedInfo::getInstance();
    const auto device = shared->device;
    if (target.descriptor_pool) vkDestroyDescriptorPool(device, target.descriptor_pool, nullptr);
    if (target.filter_framebuffer) vkDestroyFramebuffer(device, target.filter_framebuffer, nullptr);
    if (target.framebuffer) vkDestroyFramebuffer(device, target.framebuffer, nullptr);
    if (target.msaa_view) vkDestroyImageView(device, target.msaa_view, nullptr);
    if (target.view) vkDestroyImageView(device, target.view, nullptr);
    if (target.stencil_view) vkDestroyImageView(device, target.stencil_view, nullptr);
    if (target.msaa_image) vmaDestroyImage(shared->allocator, target.msaa_image, target.msaa_allocation);
    if (target.image) vmaDestroyImage(shared->allocator, target.image, target.image_allocation);
    if (target.stencil) vmaDestroyImage(shared->allocator, target.stencil, target.stencil_allocation);
    target = {};
}

void ContextImplVulkan::release_layer_slot(frame_resources& frame) noexcept
{
    for (std::size_t i = 0; i < frame.layer_target_count; ++i)
        destroy_layer_target(frame.layer_targets[i]);
    frame.layer_target_count = 0;
    destroy_layer_target(frame.layer_filter_scratch);
    frame.layer_extent = {};
    frame.local_layer_pool = false;
    frame.layer_filter_material_sets.fill(VK_NULL_HANDLE);
    frame.layer_filter_offsets.clear();
}

void ContextImplVulkan::destroy_layer_resources() noexcept
{
    const auto device = VulkanSharedInfo::getInstance()->device;
    for (auto& frame : frameResources)
        release_layer_slot(frame);
    for (auto& filter : layer_filter_programs_)
    {
        if (filter.pipeline) vkDestroyPipeline(device, filter.pipeline, nullptr);
        filter.pipeline = VK_NULL_HANDLE;
    }
    for (auto* handle : {&layer_pipeline_, &layer_clipped_pipeline_,
                         &layer_child_pipeline_, &layer_child_clipped_pipeline_})
    {
        if (*handle) vkDestroyPipeline(device, *handle, nullptr);
        *handle = VK_NULL_HANDLE;
    }
    if (layer_sampler_) vkDestroySampler(device, layer_sampler_, nullptr);
    if (layer_clear_pass_) vkDestroyRenderPass(device, layer_clear_pass_, nullptr);
    if (layer_resume_pass_) vkDestroyRenderPass(device, layer_resume_pass_, nullptr);
    if (layer_filter_pass_) vkDestroyRenderPass(device, layer_filter_pass_, nullptr);
    layer_sampler_ = VK_NULL_HANDLE;
    layer_clear_pass_ = layer_resume_pass_ = layer_filter_pass_ = VK_NULL_HANDLE;
}

void ContextImplVulkan::prepare_layer_filter_pipeline(std::size_t program_index)
{
    auto& filter = layer_filter_programs_[program_index];
    if (filter.pipeline != VK_NULL_HANDLE)
        return;
    const auto device = VulkanSharedInfo::getInstance()->device;
    const auto payload = filter.asset->payload(shader::Target::Vulkan);
    std::vector<std::uint32_t> words(payload.size() / sizeof(std::uint32_t));
    if (words.empty() || words.size() * sizeof(std::uint32_t) != payload.size())
        throw std::invalid_argument("Vulkan Gaussian filter payload is not aligned SPIR-V");
    // ShaderAsset already validated the byte payload; decode little-endian
    // explicitly, preserving the SPIR-V word interpretation on the host.
    for (std::size_t i = 0; i < payload.size(); ++i)
        words[i / 4U] |= std::uint32_t(static_cast<unsigned char>(payload[i])) << ((i % 4U) * 8U);
    const auto module = shader_module(device, words.data(), words.size());
    try
    {
        filter.pipeline = create_image_pipeline(device, layer_filter_pass_,
            image_pipeline_layout_, image_vertex_module_, module, false,
            TargetAlphaMode::PremultipliedSourceOver, true, true, VK_SAMPLE_COUNT_1_BIT);
    }
    catch (...)
    {
        vkDestroyShaderModule(device, module, nullptr);
        throw;
    }
    vkDestroyShaderModule(device, module, nullptr);
}

void ContextImplVulkan::prepare_layer_resources(frame_resources& frame)
{
    const auto extent = layer_extent(local_layer_region_ ? &*local_layer_region_ : nullptr);
    const bool changed = frame.layer_target_count != 0U &&
        (frame.layer_extent.width != extent.width || frame.layer_extent.height != extent.height);
    auto* shared = VulkanSharedInfo::getInstance();
    if (local_layer_region_)
    {
        VkPhysicalDeviceProperties properties{};
        vkGetPhysicalDeviceProperties(shared->bestPhysicalDevice, &properties);
        const auto& limits = properties.limits;
        const auto tile = local_layer_region_->allocation;
        if (extent.width > limits.maxFramebufferWidth || extent.height > limits.maxFramebufferHeight ||
            extent.width > limits.maxImageDimension2D || extent.height > limits.maxImageDimension2D ||
            swapchainExtent.width > limits.maxViewportDimensions[0] ||
            swapchainExtent.height > limits.maxViewportDimensions[1] ||
            -static_cast<double>(tile.x0) < limits.viewportBoundsRange[0] ||
            -static_cast<double>(tile.y0) < limits.viewportBoundsRange[0] ||
            static_cast<double>(_width)-tile.x0 > limits.viewportBoundsRange[1] ||
            static_cast<double>(_height)-tile.y0 > limits.viewportBoundsRange[1])
            throw std::length_error("Vulkan local layer exceeds device dimensions");
    }
    // Only the selected completed slot is retired; other in-flight slots
    // retain their own attachments/descriptors. No device-wide wait.
    if (changed) release_layer_slot(frame);
    const bool filters_ready = std::all_of(layer_filter_weights_.begin(), layer_filter_weights_.end(),
        [&](const auto& filter) {
            for (std::size_t i = 0; i < filter.effect.pass_count; ++i)
                if (layer_filter_programs_[detail::layer_program_slot(
                        filter.effect.passes[i].abi)].pipeline == VK_NULL_HANDLE)
                    return false;
            return true;
        });
    if (frame.layer_target_count >= layer_peak_depth_ && filters_ready &&
        (!layer_needs_filter_ || frame.layer_filter_scratch.filter_framebuffer != VK_NULL_HANDLE))
    {
        frame.local_layer_pool = local_layer_region_.has_value();
        return;
    }
    const auto device = shared->device;
    VkFormatProperties properties{};
    vkGetPhysicalDeviceFormatProperties(shared->bestPhysicalDevice, selectedImageFormat, &properties);
    const VkFormatFeatureFlags required = VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT |
        VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BLEND_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT;
    if ((properties.optimalTilingFeatures & required) != required)
        throw std::runtime_error("Vulkan layer format does not support blended sampled targets");
    const auto allocate_image = [&](VkFormat format, VkSampleCountFlagBits samples,
                                   VkImageUsageFlags usage, VkImageAspectFlags aspect,
                                   VkImage& image, VmaAllocation& allocation, VkImageView& view)
    {
        VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        info.imageType = VK_IMAGE_TYPE_2D;
        info.format = format;
        info.extent = {extent.width, extent.height, 1};
        info.mipLevels = info.arrayLayers = 1;
        info.samples = samples;
        info.tiling = VK_IMAGE_TILING_OPTIMAL;
        info.usage = usage;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        VmaAllocationCreateInfo alloc{};
        alloc.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
        alloc.requiredFlags = VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
        vku::err_check(vmaCreateImage(shared->allocator, &info, &alloc, &image,
                                      &allocation, nullptr));
        VkImageViewCreateInfo view_info{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        view_info.image = image;
        view_info.viewType = VK_IMAGE_VIEW_TYPE_2D;
        view_info.format = format;
        view_info.subresourceRange = {aspect, 0, 1, 0, 1};
        vku::err_check(vkCreateImageView(device, &view_info, nullptr, &view));
    };
    const auto previous_count = frame.layer_target_count;
    const bool new_shared = layer_resume_pass_ == VK_NULL_HANDLE;
    const bool new_scratch = layer_needs_filter_ && !frame.layer_filter_scratch.filter_framebuffer;
    try
    {
        if (new_shared)
        {
            layer_clear_pass_ = create_target_render_pass(false, true);
            layer_resume_pass_ = create_target_render_pass(true, true);
            layer_filter_pass_ = create_filter_render_pass();
            VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
            sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
            sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
            sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
                VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
            vku::err_check(vkCreateSampler(device, &sampler, nullptr, &layer_sampler_));
            auto& program = image_pipeline(*default_image_shader_);
            layer_pipeline_ = create_image_pipeline(device, layer_resume_pass_, image_pipeline_layout_,
                image_vertex_module_, program.fragment, false, target_alpha_, true);
            layer_clipped_pipeline_ = create_image_pipeline(device, layer_resume_pass_, image_pipeline_layout_,
                image_vertex_module_, program.fragment, true, target_alpha_, true);
            if (target_alpha_ != TargetAlphaMode::PremultipliedSourceOver)
            {
                create_legacy_pipelines(child_pipelines_, TargetAlphaMode::PremultipliedSourceOver);
                layer_child_pipeline_ = create_image_pipeline(device, layer_resume_pass_,
                    image_pipeline_layout_, image_vertex_module_, program.fragment, false,
                    TargetAlphaMode::PremultipliedSourceOver, true);
                layer_child_clipped_pipeline_ = create_image_pipeline(device, layer_resume_pass_,
                    image_pipeline_layout_, image_vertex_module_, program.fragment, true,
                    TargetAlphaMode::PremultipliedSourceOver, true);
            }
        }

        for (const auto& filter : layer_filter_weights_)
            for (std::size_t i = 0; i < filter.effect.pass_count; ++i)
                prepare_layer_filter_pipeline(detail::layer_program_slot(filter.effect.passes[i].abi));

        // The host or the managed frame fence has completed this slot.
        // Allocate each private target through the same attachment/descriptor path.
        const auto allocate_target = [&](layer_target& target, bool with_msaa)
        {
            allocate_image(selectedImageFormat, VK_SAMPLE_COUNT_1_BIT,
                            VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                            VK_IMAGE_ASPECT_COLOR_BIT,
                            target.image, target.image_allocation, target.view);
            VkFramebufferCreateInfo filter_fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
            filter_fb.renderPass = layer_filter_pass_;
            filter_fb.attachmentCount = 1;
            filter_fb.pAttachments = &target.view;
            filter_fb.width = extent.width;
            filter_fb.height = extent.height;
            filter_fb.layers = 1;
            vku::err_check(vkCreateFramebuffer(device, &filter_fb, nullptr,
                                               &target.filter_framebuffer));
            if (with_msaa)
            {
                allocate_image(selectedImageFormat, msaa_samples,
                                VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, VK_IMAGE_ASPECT_COLOR_BIT,
                                target.msaa_image, target.msaa_allocation, target.msaa_view);
                allocate_image(stencilFormat, msaa_samples,
                                VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,
                                VK_IMAGE_ASPECT_STENCIL_BIT, target.stencil,
                                target.stencil_allocation, target.stencil_view);
                const VkImageView attachments[] = {target.msaa_view, target.stencil_view,
                                                   target.view};
                VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
                fb.renderPass = layer_clear_pass_;
                fb.attachmentCount = 3;
                fb.pAttachments = attachments;
                fb.width = extent.width;
                fb.height = extent.height;
                fb.layers = 1;
                vku::err_check(vkCreateFramebuffer(device, &fb, nullptr, &target.framebuffer));
            }

            const VkDescriptorPoolSize sizes[] = {{VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 1},
                                                   {VK_DESCRIPTOR_TYPE_SAMPLER, 1}};
            VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
            pool.maxSets = 1;
            pool.poolSizeCount = 2;
            pool.pPoolSizes = sizes;
            vku::err_check(vkCreateDescriptorPool(device, &pool, nullptr, &target.descriptor_pool));
            VkDescriptorSetAllocateInfo set{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
            set.descriptorPool = target.descriptor_pool;
            set.descriptorSetCount = 1;
            set.pSetLayouts = &image_texture_layout_;
            vku::err_check(vkAllocateDescriptorSets(device, &set, &target.texture_set));
            const VkDescriptorImageInfo image{VK_NULL_HANDLE, target.view,
                                              VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            const VkDescriptorImageInfo sampler_info{layer_sampler_, VK_NULL_HANDLE,
                                                     VK_IMAGE_LAYOUT_UNDEFINED};
            std::array<VkWriteDescriptorSet, 2> writes{};
            for (std::uint32_t j = 0; j < writes.size(); ++j)
            {
                writes[j].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                writes[j].dstSet = target.texture_set;
                writes[j].dstBinding = j;
                writes[j].descriptorCount = 1;
            }
            writes[0].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
            writes[0].pImageInfo = &image;
            writes[1].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLER;
            writes[1].pImageInfo = &sampler_info;
            vkUpdateDescriptorSets(device, static_cast<std::uint32_t>(writes.size()),
                                   writes.data(), 0, nullptr);
        };
        for (std::size_t i = previous_count; i < layer_peak_depth_; ++i)
            allocate_target(frame.layer_targets[i], true);
        if (new_scratch)
            allocate_target(frame.layer_filter_scratch, false);
        frame.layer_target_count = (std::max)(previous_count, layer_peak_depth_);
        frame.layer_extent = extent;
        frame.local_layer_pool = local_layer_region_.has_value();
    }
    catch (...)
    {
        for (std::size_t i = previous_count; i < layer_peak_depth_; ++i)
            destroy_layer_target(frame.layer_targets[i]);
        if (new_scratch)
            destroy_layer_target(frame.layer_filter_scratch);
        if (new_shared)
        {
            destroy_layer_resources();
            destroy_legacy_pipelines(child_pipelines_);
        }
        throw;
    }
}

void ContextImplVulkan::record_layer_frame(VkCommandBuffer command_buffer, VkFramebuffer framebuffer,
                                           VkDescriptorSet descriptor_set)
{
    auto& frame = frameResources[external_target_ ? 0U : currentFrame];
    const auto begin_pass = [&](VkRenderPass pass, VkFramebuffer target, VkClearValue clear,
                                VkExtent2D extent)
    {
        VkRenderPassBeginInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        info.renderPass = pass;
        info.framebuffer = target;
        info.renderArea.extent = extent;
        std::array<VkClearValue, 2> values{};
        values[0] = clear;
        values[1].depthStencil = {1.0f, 0};
        info.clearValueCount = static_cast<std::uint32_t>(values.size());
        info.pClearValues = values.data();
        vkCmdBeginRenderPass(command_buffer, &info, VK_SUBPASS_CONTENTS_INLINE);
    };
    constexpr VkPipelineStageFlags attachments = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
        VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    constexpr VkAccessFlags attachment_writes = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
        VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    constexpr VkAccessFlags attachment_access = attachment_writes |
        VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT;
    // Child and scratch images transition to shader-read only between
    // passes. Before an attachment is reused, order every prior sample and
    // attachment write before the next implicit CLEAR layout transition.
    const auto sample_ready = [&](const layer_target& input)
    {
        VkMemoryBarrier dependency{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        dependency.srcAccessMask = attachment_writes | VK_ACCESS_SHADER_READ_BIT;
        dependency.dstAccessMask = attachment_access | VK_ACCESS_SHADER_READ_BIT;
        VkImageMemoryBarrier sample{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        sample.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        sample.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        sample.oldLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        sample.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        sample.srcQueueFamilyIndex = sample.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        sample.image = input.image;
        sample.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(command_buffer, attachments | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
            attachments | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 1, &dependency,
            0, nullptr, 1, &sample);
    };
    const auto filter_pass = [&](const layer_target& input, const layer_target& output,
                                 std::uint32_t instance, std::uint32_t parameter_offset,
                                 std::size_t program_index, std::size_t pass_index)
    {
        VkRenderPassBeginInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        info.renderPass = layer_filter_pass_;
        info.framebuffer = output.filter_framebuffer;
        info.renderArea.extent = frame.layer_extent;
        VkClearValue clear{};
        info.clearValueCount = 1;
        info.pClearValues = &clear;
        vkCmdBeginRenderPass(command_buffer, &info, VK_SUBPASS_CONTENTS_INLINE);
        VkViewport viewport{};
        viewport.width = static_cast<float>(frame.layer_extent.width);
        viewport.height = static_cast<float>(frame.layer_extent.height);
        viewport.maxDepth = 1.0f;
        VkRect2D scissor{{0, 0}, frame.layer_extent};
        if (local_layer_region_)
        {
            const auto tile = local_layer_region_->allocation;
            const auto area = local_layer_region_->passes[pass_index].output;
            scissor = {{area.x0-tile.x0, area.y0-tile.y0},
                {static_cast<std::uint32_t>(area.x1-area.x0),
                 static_cast<std::uint32_t>(area.y1-area.y0)}};
        }
        vkCmdSetViewport(command_buffer, 0, 1, &viewport);
        vkCmdSetScissor(command_buffer, 0, 1, &scissor);
        vkCmdBindIndexBuffer(command_buffer, indexBuffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdBindPipeline(command_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS,
                          layer_filter_programs_[program_index].pipeline);
        const VkDescriptorSet sets[] = {frame.image_renderer_set,
            frame.layer_filter_material_sets[program_index], input.texture_set};
        vkCmdBindDescriptorSets(command_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS,
            image_pipeline_layout_, 0, 3, sets, 1, &parameter_offset);
        // Full frames reuse the composite quad; local frames use their
        // private full-tile quad excluded from ordinary paint replay.
        vkCmdDrawIndexed(command_buffer, static_cast<std::uint32_t>(rect_indices.size()),
                         1, 0, 0, instance);
        vkCmdEndRenderPass(command_buffer);
    };

    std::array<bool, layer_depth_limit> used{};
    std::size_t pass_index = 0;
    auto active_alpha = target_alpha_;
    bool capturing_local = false;
    begin_pass(layer_clear_pass_, framebuffer, clearValue, swapchainExtent);
    for (const auto& boundary : layer_boundaries_)
    {
        record_draw_pass(command_buffer, descriptor_set, packet_.passes[pass_index++],
                         active_alpha, capturing_local ? &*local_layer_region_ : nullptr);
        vkCmdEndRenderPass(command_buffer);
        auto& target = frame.layer_targets[boundary.target];
        const auto& next = packet_.passes[pass_index];
        if (next.load_action == rhi::LoadAction::Clear)
        {
            if (used[boundary.target])
            {
                // The previous sibling's composite sampled this same slot.
                // Order that read and prior stencil writes before the next
                // CLEAR / implicit attachment-layout transition. No CPU wait.
                VkMemoryBarrier reuse{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
                reuse.srcAccessMask = attachment_writes | VK_ACCESS_SHADER_READ_BIT;
                reuse.dstAccessMask = attachment_access;
                vkCmdPipelineBarrier(command_buffer, attachments | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                    attachments, 0, 1, &reuse, 0, nullptr, 0, nullptr);
            }
            used[boundary.target] = true;
            active_alpha = TargetAlphaMode::PremultipliedSourceOver;
            begin_pass(layer_clear_pass_, target.framebuffer, VkClearValue{}, frame.layer_extent);
            capturing_local = local_layer_region_.has_value();
        }
        else
        {
            // On closing a child, make its completed associated pixels
            // available to sampling. If filtered, H writes scratch and V
            // overwrites the child; neither samples its active attachment.
            sample_ready(target);
            if (boundary.filter)
            {
                auto& scratch = frame.layer_filter_scratch;
                const auto& offsets = frame.layer_filter_offsets[boundary.filter_index];
                const auto& effect = layer_filter_weights_[boundary.filter_index].effect;
                const auto attachment = [&](detail::LayerAttachment which) -> layer_target& {
                    return which == detail::LayerAttachment::Layer ? target : scratch;
                };
                // The input was made sample-ready on scope close or by the
                // preceding IR pass. Each output gets the same ordered GPU
                // dependency before any subsequent sampling, including composite.
                for (std::size_t i = 0; i < effect.pass_count; ++i)
                {
                    const auto& operation = effect.passes[i];
                    auto& output = attachment(operation.output);
                    filter_pass(attachment(operation.input), output, boundary.instance,
                                offsets[operation.parameter_slot], detail::layer_program_slot(operation.abi), i);
                    sample_ready(output);
                }
            }

            // Parent color survives STORE/LOAD. Stencil is cleared and the
            // immediate parent's clip is reconstructed by the resumed sequence.
            const VkFramebuffer parent_target = next.layer_depth == 0 ? framebuffer
                : frame.layer_targets[next.layer_depth - 1U].framebuffer;
            active_alpha = boundary.target == 0 ? target_alpha_
                : TargetAlphaMode::PremultipliedSourceOver;
            begin_pass(layer_resume_pass_, parent_target, clearValue,
                       boundary.target == 0 ? swapchainExtent : frame.layer_extent);
            capturing_local = false;
        }
    }

    record_draw_pass(command_buffer, descriptor_set, packet_.passes[pass_index], active_alpha);
    vkCmdEndRenderPass(command_buffer);
    if (!external_target_)
    {
        // Segmented passes keep the root in color-attachment layout.
        // Publish the acquired image to presentation only after the final pass.
        VkImageMemoryBarrier present{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        present.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        present.oldLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        present.newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
        present.srcQueueFamilyIndex = present.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        present.image = swapchainImages[imageIndex];
        present.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(command_buffer, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                             VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0, 0, nullptr,
                             0, nullptr, 1, &present);
    }
}

void ContextImplVulkan::update_material_storage(frame_resources& frame)
{
    const VkDevice device = VulkanSharedInfo::getInstance()->device;
    frame.material_sets.clear();
    frame.image_sets.clear();
    frame.image_renderer_set = VK_NULL_HANDLE;
    frame.layer_filter_material_sets.fill(VK_NULL_HANDLE);
    if (frame.material_pool != VK_NULL_HANDLE)
        vku::err_check(vkResetDescriptorPool(device, frame.material_pool, 0));
    if (material_image_draws_.empty()) return;
    for (const auto& draw : material_image_draws_)
    {
        frame.material_sets.emplace(draw.shader, VK_NULL_HANDLE);
        if (!draw.layer_composite)
            frame.image_sets.emplace(draw.image, VK_NULL_HANDLE);
        image_pipeline(*draw.shader);
        if (!layer_boundaries_.empty() &&
            target_alpha_ != TargetAlphaMode::PremultipliedSourceOver)
            image_pipeline(*draw.shader, TargetAlphaMode::PremultipliedSourceOver);
    }
    std::array<bool, 2> used_filter_programs{};
    for (const auto& snapshot : layer_filter_weights_)
        for (std::size_t i = 0; i < snapshot.effect.pass_count; ++i)
            used_filter_programs[detail::layer_program_slot(snapshot.effect.passes[i].abi)] = true;
    const auto shaders = static_cast<std::uint32_t>(frame.material_sets.size()) +
        static_cast<std::uint32_t>(std::count(used_filter_programs.begin(),
                                             used_filter_programs.end(), true));
    const auto images = static_cast<std::uint32_t>(frame.image_sets.size());
    if (frame.material_pool == VK_NULL_HANDLE || shaders > frame.material_shader_capacity ||
        images > frame.material_image_capacity)
    {
        // A composite-only frame uses its persistent private texture set.
        // Vulkan pool entries must have nonzero descriptor counts.
        const auto texture_capacity = (std::max)(images, 1U);
        const VkDescriptorPoolSize sizes[] = {{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1},
            {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, shaders},
            {VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, texture_capacity},
            {VK_DESCRIPTOR_TYPE_SAMPLER, texture_capacity}};
        VkDescriptorPoolCreateInfo info{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
        info.maxSets = 1U + shaders + texture_capacity;
        info.poolSizeCount = 4;
        info.pPoolSizes = sizes;
        VkDescriptorPool pool = VK_NULL_HANDLE;
        vku::err_check(vkCreateDescriptorPool(device, &info, nullptr, &pool));
        if (frame.material_pool != VK_NULL_HANDLE) vkDestroyDescriptorPool(device, frame.material_pool, nullptr);
        frame.material_pool = pool;
        frame.material_shader_capacity = shaders;
        frame.material_image_capacity = texture_capacity;
    }
    // Each recorded layer owns its H/V blocks in the completed frame slot.
    // The draw queue can be cleared as soon as commands are submitted; GPU
    // offsets address only this slot's mapped bytes until its fence/host completion.
    VkDeviceSize required = material_parameters_.size();
    using PassBlocks = std::array<detail::LayerPassBlock, detail::kMaxLayerFragmentPasses>;
    std::vector<PassBlocks> packed_filters;
    frame.layer_filter_offsets.clear();
    if (layer_needs_filter_)
    {
        const auto align = [&](VkDeviceSize value) {
            return (value + material_alignment_ - 1U) / material_alignment_ * material_alignment_;
        };
        packed_filters.resize(layer_filter_weights_.size());
        frame.layer_filter_offsets.resize(layer_filter_weights_.size());
        for (std::size_t i = 0; i < layer_filter_weights_.size(); ++i)
        {
            const auto& snapshot = layer_filter_weights_[i];
            for (std::size_t j = 0; j < snapshot.effect.pass_count; ++j)
            {
                const auto& pass = snapshot.effect.passes[j];
                const auto& asset = *layer_filter_programs_[detail::layer_program_slot(pass.abi)].asset;
                const auto bytes = detail::layer_filter_block_bytes(pass.abi);
                const auto slot = pass.parameter_slot;
                packed_filters[i][slot] = detail::pack_layer_effect_pass(
                    pass, snapshot.weights[j / 2U], asset, shader::Target::Vulkan,
                    static_cast<int>(frame.layer_extent.width), static_cast<int>(frame.layer_extent.height));
                const auto offset = align(required);
                required = offset + bytes;
                if (required > (std::numeric_limits<std::uint32_t>::max)() ||
                    required > (std::numeric_limits<std::size_t>::max)())
                    throw std::length_error("Vulkan layer effect uniform extent exceeded");
                frame.layer_filter_offsets[i][slot] = static_cast<std::uint32_t>(offset);
            }
        }
    }
    if (required > frame.material_capacity)
    {
        VkBuffer buffer = VK_NULL_HANDLE;
        VmaAllocation allocation = nullptr;
        VmaAllocationInfo allocation_info{};
        vku::create_buffer(required, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, buffer,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            allocation, VMA_ALLOCATION_CREATE_MAPPED_BIT, &allocation_info);
        if (!allocation_info.pMappedData)
        {
            vmaDestroyBuffer(VulkanSharedInfo::getInstance()->allocator, buffer, allocation);
            throw std::runtime_error("Vulkan material buffer persistent mapping is unavailable");
        }
        if (frame.material_buffer != VK_NULL_HANDLE)
            vmaDestroyBuffer(VulkanSharedInfo::getInstance()->allocator, frame.material_buffer,
                              frame.material_allocation);
        frame.material_buffer = buffer;
        frame.material_allocation = allocation;
        frame.material_mapped_data = allocation_info.pMappedData;
        frame.material_capacity = required;
    }
    std::memcpy(frame.material_mapped_data, material_parameters_.data(), material_parameters_.size());
    if (layer_needs_filter_)
    {
        auto* mapped = static_cast<std::uint8_t*>(frame.material_mapped_data);
        for (std::size_t i = 0; i < packed_filters.size(); ++i)
        {
            const auto& effect = layer_filter_weights_[i].effect;
            for (std::size_t j = 0; j < effect.pass_count; ++j)
            {
                const auto& pass = effect.passes[j];
                const auto slot = pass.parameter_slot;
                std::memcpy(mapped + frame.layer_filter_offsets[i][slot],
                            packed_filters[i][slot].data(), detail::layer_filter_block_bytes(pass.abi));
            }
        }
    }
    const auto allocate = [&](VkDescriptorSetLayout layout)
    {
        VkDescriptorSetAllocateInfo info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        info.descriptorPool = frame.material_pool;
        info.descriptorSetCount = 1;
        info.pSetLayouts = &layout;
        VkDescriptorSet set = VK_NULL_HANDLE;
        vku::err_check(vkAllocateDescriptorSets(device, &info, &set));
        return set;
    };
    const auto write_buffer = [&](VkDescriptorSet set, VkDescriptorType type,
                                  VkBuffer buffer, VkDeviceSize size)
    {
        VkDescriptorBufferInfo info{buffer, 0, size};
        VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        write.dstSet = set;
        write.dstBinding = 0;
        write.descriptorCount = 1;
        write.descriptorType = type;
        write.pBufferInfo = &info;
        vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    };
    frame.image_renderer_set = allocate(image_renderer_layout_);
    write_buffer(frame.image_renderer_set, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                  frame.storage_buffer,
                  static_cast<VkDeviceSize>(frame.storage_capacity) * sizeof(uniform_rect));
    for (auto& entry : frame.material_sets)
    {
        entry.second = allocate(image_material_layout_);
        write_buffer(entry.second, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC,
                      frame.material_buffer, entry.first->plan().block.size);
    }
    for (std::size_t i = 0; i < used_filter_programs.size(); ++i)
    {
        if (!used_filter_programs[i]) continue;
        auto& set = frame.layer_filter_material_sets[i];
        set = allocate(image_material_layout_);
        write_buffer(set, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, frame.material_buffer,
            layer_filter_programs_[i].asset->plan(shader::Target::Vulkan).block.size);
    }
    for (auto& entry : frame.image_sets)
    {
        entry.second = allocate(image_texture_layout_);
        const VkDescriptorImageInfo image{VK_NULL_HANDLE, entry.first->_imageView,
                                          VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        const VkDescriptorImageInfo sampler{entry.first->_sampler, VK_NULL_HANDLE,
                                            VK_IMAGE_LAYOUT_UNDEFINED};
        std::array<VkWriteDescriptorSet, 2> writes{};
        for (std::size_t i = 0; i < writes.size(); ++i)
        {
            writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[i].dstSet = entry.second;
            writes[i].dstBinding = static_cast<std::uint32_t>(i);
            writes[i].descriptorCount = 1;
        }
        writes[0].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        writes[0].pImageInfo = &image;
        writes[1].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLER;
        writes[1].pImageInfo = &sampler;
        vkUpdateDescriptorSets(device, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);
    }
}

void ContextImplVulkan::record_material_batch(VkCommandBuffer command_buffer,
                                               const rhi::DrawBatch& batch, bool clipped,
                                               TargetAlphaMode mode)
{
    auto& frame = frameResources[external_target_ ? 0U : currentFrame];
    const auto& draw = material_image_draws_.at(batch.material_index - 1);
    auto& program = image_pipeline(*draw.shader, mode);
    const VkPipeline composite = mode == target_alpha_
        ? (clipped ? layer_clipped_pipeline_ : layer_pipeline_)
        : (clipped ? layer_child_clipped_pipeline_ : layer_child_pipeline_);
    const VkPipeline selected = draw.layer_composite
        ? composite : (clipped ? program.clipped : program.regular);
    vkCmdBindPipeline(command_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
    const VkDescriptorSet sets[] = {frame.image_renderer_set,
        frame.material_sets.at(draw.shader),
        draw.layer_composite ? frame.layer_targets[draw.layer_target_index].texture_set
                              : frame.image_sets.at(draw.image)};
    vkCmdBindDescriptorSets(command_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS,
        image_pipeline_layout_, 0, 3, sets, 1, &batch.uniform_byte_offset);
    vkCmdDrawIndexed(command_buffer, static_cast<std::uint32_t>(rect_indices.size()),
                       batch.instance_count, 0, 0, batch.first_instance);
}

void ContextImplVulkan::destroy_image_pipelines() noexcept
{
    const VkDevice device = VulkanSharedInfo::getInstance()->device;
    for (auto& entry : image_pipelines_) destroy_pipeline(device, entry.second);
    image_pipelines_.clear();
    if (image_vertex_module_ != VK_NULL_HANDLE) vkDestroyShaderModule(device, image_vertex_module_, nullptr);
    if (image_pipeline_layout_ != VK_NULL_HANDLE) vkDestroyPipelineLayout(device, image_pipeline_layout_, nullptr);
    image_vertex_module_ = VK_NULL_HANDLE;
    image_pipeline_layout_ = VK_NULL_HANDLE;
}

void ContextImplVulkan::destroy_material_runtime() noexcept
{
    const auto* shared = VulkanSharedInfo::getInstance();
    destroy_layer_resources();
    destroy_image_pipelines();
    for (auto& frame : frameResources)
    {
        if (frame.material_pool != VK_NULL_HANDLE) vkDestroyDescriptorPool(shared->device, frame.material_pool, nullptr);
        if (frame.material_buffer != VK_NULL_HANDLE)
            vmaDestroyBuffer(shared->allocator, frame.material_buffer, frame.material_allocation);
        frame.material_pool = VK_NULL_HANDLE;
        frame.material_buffer = VK_NULL_HANDLE;
        frame.material_allocation = nullptr;
        frame.material_mapped_data = nullptr;
        frame.material_capacity = 0;
        frame.material_sets.clear();
        frame.image_sets.clear();
    }
    for (const auto layout : {image_renderer_layout_, image_material_layout_, image_texture_layout_})
        if (layout != VK_NULL_HANDLE) vkDestroyDescriptorSetLayout(shared->device, layout, nullptr);
    image_renderer_layout_ = image_material_layout_ = image_texture_layout_ = VK_NULL_HANDLE;
    material_image_draws_.clear();
    material_parameters_.clear();
    default_image_material_ = nullptr;
    default_image_shader_ = nullptr;
    for (auto& filter : layer_filter_programs_)
        filter.asset.reset();
    if (shader_runtime_) shader_runtime_->clear();
    shader_runtime_.reset();
}

} // namespace gcanvas

#endif // GCANVAS_ENABLE_SHADER_RUNTIME
