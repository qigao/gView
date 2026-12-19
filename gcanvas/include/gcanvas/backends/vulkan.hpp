#ifndef GCANVAS_BACKENDS_VULKAN_HPP
#define GCANVAS_BACKENDS_VULKAN_HPP

#include "gcanvas/context.hpp"

#include <memory>
#include <cstdint>
#include <vulkan/vulkan.h>

namespace gcanvas
{
    namespace vulkan
    {
        struct Host
        {
            void* user_data = nullptr;
            const char* const* (*required_instance_extensions)(void* user_data,
                                                                std::uint32_t* count) = nullptr;
            int (*create_surface)(void* user_data, std::uintptr_t instance,
                                  std::uint64_t* surface) = nullptr;
        };

        struct CreateInfo
        {
            CanvasMetrics metrics;
            ResourceLimits resource_limits;
            Host host;
            bool vsync = true;
        };

        /**
         * Mutable, non-owning destination supplied by an embedding Vulkan host.
         *
         * The device identity, queue and extent are fixed for the context lifetime. The host may
         * replace image and command_buffer between synchronized frames. command_buffer must be
         * recording when Context::draw_frame() is called. This context reuses one frame resource
         * slot: the host must complete prior submissions that reference it before every subsequent
         * draw_frame(), before changing this object, and before destroying the context. Context
         * creation, image/font uploads, and first use of an image on a legacy rounded/path draw may
         * submit work or wait on queue; the host must externally synchronize all access to it.
         * Devices using VK_KHR_portability_subset must enable imageViewFormatSwizzle for R8 views.
         * With the image Shader/Material runtime enabled, api_version must explicitly be >= 1.1.
         */
        struct ExternalTarget
        {
            VkInstance instance = VK_NULL_HANDLE;
            std::uint32_t api_version = VK_API_VERSION_1_0;
            VkPhysicalDevice physical_device = VK_NULL_HANDLE;
            VkDevice device = VK_NULL_HANDLE;
            VkQueue queue = VK_NULL_HANDLE;
            std::uint32_t queue_family_index = 0;
            VkCommandBuffer command_buffer = VK_NULL_HANDLE;
            VkImage image = VK_NULL_HANDLE;
            VkExtent2D extent{};
            VkFormat format = VK_FORMAT_B8G8R8A8_UNORM;
            VkImageLayout image_layout = VK_IMAGE_LAYOUT_UNDEFINED;
            VkImageLayout final_layout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
            VkPipelineStageFlags final_stage_mask = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
            VkAccessFlags final_access_mask = VK_ACCESS_MEMORY_READ_BIT;
        };

        struct ExternalCreateInfo
        {
            CanvasMetrics metrics;
            ResourceLimits resource_limits;
            ExternalTarget* target = nullptr;
            // Immutable per-context destination alpha policy. Capture requires
            // a host-owned single-sample linear RGBA8/BGRA8 color attachment.
            // Host guarantees image usage, lifetime and queue completion.
            // Output must transition to shader-read-only (fragment sampling)
            // or transfer-source (readback/copy), with matching access/stage.
            // Straight fragment ABI remains unchanged; result RGB is associated.
            TargetAlphaMode target_alpha = TargetAlphaMode::CanvasAdditive;
        };

        /**
         * Creates a Vulkan canvas using borrowed surface integration callbacks.
         * host.user_data must outlive the context. Extension names are copied during creation.
         */
        GCANVAS_API std::unique_ptr<Context> create_context(const CreateInfo& create_info);
        GCANVAS_API std::unique_ptr<Context> create_external_context(
            const ExternalCreateInfo& create_info);

        class DeviceLease;
        /// Keep the current gCanvas-owned Vulkan device between successive windows.
        /// Acquire while a window context is live. Release the last copy on the
        /// rendering thread. Does not retain any window, surface or swapchain.
        /// Throws std::logic_error without an active owned Vulkan device.
        [[nodiscard]] GCANVAS_API std::shared_ptr<DeviceLease> retain_device();
#define GCANVAS_VULKAN_DEVICE_LEASE 1
    }
}

#endif
