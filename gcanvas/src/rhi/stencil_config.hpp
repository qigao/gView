#pragma once
#include <cstdint>

namespace gcanvas::rhi
{

enum class StencilPreset : uint8_t
{
    Disabled = 0,
    TestClipBit,
    ClearClipBit,
    WriteClipBit,
    PathMaskWrite,
    PathMaskCarve,
    PathCoverAndClear,
    InsetSourceWrite,
    InsetTapCoverAndClear,
    InsetSourceClear,
    PathMaskInvert,
    InsetSourceInvert
};

enum class CompareOp : uint8_t
{
    Always,
    Equal,
    NotEqual
};
enum class StencilAction : uint8_t
{
    Keep,
    Zero,
    Replace,
    Invert
};

struct StencilHwConfig
{
    bool stencil_test_enable = false;
    bool color_write_enable = true;
    CompareOp compare_op = CompareOp::Always;
    StencilAction fail_op = StencilAction::Keep;
    StencilAction pass_op = StencilAction::Keep;
    uint8_t reference = 0x00;
    uint8_t compare_mask = 0xFF;
    uint8_t write_mask = 0x00;
};

// Bit 7 (0x80): convex polygon clip plane
// Bit 6 (0x40): inset shadow unshifted source plane
// Bits 0..5 (0x3F): path fill/stroke and blur tap working mask plane (cleared in-place on cover)
constexpr StencilHwConfig resolveStencilConfig(StencilPreset preset, bool clip_active) noexcept
{
    switch (preset)
    {
    case StencilPreset::PathMaskInvert:
    case StencilPreset::InsetSourceInvert: {
        auto mask = resolveStencilConfig(preset == StencilPreset::PathMaskInvert
                                             ? StencilPreset::PathMaskWrite
                                             : StencilPreset::InsetSourceWrite,
                                         clip_active);
        mask.pass_op = StencilAction::Invert;
        return mask;
    }
    case StencilPreset::Disabled:
        return clip_active ? StencilHwConfig{true,
                                             true,
                                             CompareOp::Equal,
                                             StencilAction::Keep,
                                             StencilAction::Keep,
                                             0x80,
                                             0x80,
                                             0x00}
                           : StencilHwConfig{false, true};
    case StencilPreset::TestClipBit:
        return {true, true, CompareOp::Equal, StencilAction::Keep, StencilAction::Keep, 0x80,
                0x80, 0x00};
    case StencilPreset::ClearClipBit:
        return {true, false, CompareOp::Always, StencilAction::Keep, StencilAction::Zero, 0x00,
                0x00, 0x80};
    case StencilPreset::WriteClipBit:
        return {true, false, CompareOp::Always, StencilAction::Keep, StencilAction::Replace, 0x80,
                0x00, 0x80};
    case StencilPreset::PathMaskWrite:
        return clip_active ? StencilHwConfig{true,
                                             false,
                                             CompareOp::Equal,
                                             StencilAction::Keep,
                                             StencilAction::Replace,
                                             0x81,
                                             0x80,
                                             0x3F}
                           : StencilHwConfig{true,
                                             false,
                                             CompareOp::Always,
                                             StencilAction::Keep,
                                             StencilAction::Replace,
                                             0x01,
                                             0x00,
                                             0x3F};
    case StencilPreset::PathMaskCarve:
        return {true, false, CompareOp::Always, StencilAction::Keep, StencilAction::Zero, 0x00,
                0x00, 0x3F};
    case StencilPreset::PathCoverAndClear:
        return {true, true, CompareOp::NotEqual, StencilAction::Zero, StencilAction::Zero, 0x00,
                0x3F, 0x3F};
    case StencilPreset::InsetSourceWrite:
        return clip_active ? StencilHwConfig{true,
                                             false,
                                             CompareOp::Equal,
                                             StencilAction::Keep,
                                             StencilAction::Replace,
                                             0xC0,
                                             0x80,
                                             0x40}
                           : StencilHwConfig{true,
                                             false,
                                             CompareOp::Always,
                                             StencilAction::Keep,
                                             StencilAction::Replace,
                                             0x40,
                                             0x00,
                                             0x40};
    case StencilPreset::InsetTapCoverAndClear:
        return {true, true, CompareOp::Equal, StencilAction::Zero, StencilAction::Zero, 0x40,
                0x7F, 0x3F};
    case StencilPreset::InsetSourceClear:
        return {true, false, CompareOp::Always, StencilAction::Keep, StencilAction::Zero, 0x00,
                0x00, 0x40};
    }
    return {};
}

} // namespace gcanvas::rhi
