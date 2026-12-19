#pragma once

#include "gcanvas/context.hpp"
#include <memory>

namespace gcanvas::metal
{
struct CreateInfo
{
    CanvasMetrics metrics;
    ResourceLimits resource_limits;
    // An existing CAMetalLayer. The native view retains and sizes its layer.
    void *layer = nullptr;
    bool vsync = true;
    TargetAlphaMode target_alpha = TargetAlphaMode::PremultipliedSourceOver;
};

// Construct, submit and present on the view owner thread.
std::unique_ptr<Context> create_context(const CreateInfo &info);
} // namespace gcanvas::metal
