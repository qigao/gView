#include "gcanvas/context.hpp"
#include "gcanvas/path.hpp"
#include "gcanvas/window.hpp"
#include "../src/font_atlas_packer.hpp"
#include "../src/path_tessellator.hpp"
#include "../src/layer_region_plan.hpp"
#include "../src/text_glyph_layout.hpp"
#include <vector>

#include <cmath>
#include <type_traits>
#include <utility>
#include "tinytest.hpp"

template <typename T, typename = void>
struct has_destroy : std::false_type
{
};

template <typename T>
struct has_destroy<T, std::void_t<decltype(std::declval<T&>().destroy())>> : std::true_type
{
};

static_assert(std::is_abstract_v<gcanvas::Context>);
static_assert(std::has_virtual_destructor_v<gcanvas::Context>);
static_assert(!std::is_copy_constructible_v<gcanvas::Context>);
static_assert(!std::is_copy_assignable_v<gcanvas::Context>);
static_assert(std::is_destructible_v<gcanvas::Image>);
static_assert(std::is_destructible_v<gcanvas::Font>);
static_assert(!has_destroy<gcanvas::Context>::value);
static_assert(!has_destroy<gcanvas::Image>::value);
static_assert(!has_destroy<gcanvas::Font>::value);
static_assert(!has_destroy<gcanvas::Window>::value);
static_assert(
    std::is_same_v<decltype(gcanvas::Window::create(std::declval<gcanvas::WindowConfig>())),
                   std::unique_ptr<gcanvas::Window>>);
static_assert(std::is_same_v<decltype(std::declval<gcanvas::Window&>().subscribe_focus_listener(
                                 std::declval<std::function<void(gcanvas::focus_event)>>())),
                             gcanvas::WindowListenerSubscription>);
static_assert(std::is_same_v<decltype(std::declval<gcanvas::Window&>().subscribe_close_listener(
                                 std::declval<std::function<void(gcanvas::close_event)>>())),
                             gcanvas::WindowListenerSubscription>);
static_assert(!std::is_copy_constructible_v<gcanvas::WindowListenerSubscription>);
static_assert(std::is_nothrow_move_constructible_v<gcanvas::WindowListenerSubscription>);
static_assert(std::is_same_v<
              decltype(std::declval<const gcanvas::Window&>().supports_pointer_capture()), bool>);
static_assert(
    std::is_same_v<decltype(std::declval<const gcanvas::Window&>().has_pointer_capture()), bool>);
static_assert(
    std::is_same_v<decltype(std::declval<const gcanvas::Window&>().is_minimized()), bool>);
static_assert(std::is_same_v<decltype(std::declval<gcanvas::Window&>().get_content_scale()),
                             gcanvas::vec2>);
static_assert(std::is_same_v<
              decltype(std::declval<gcanvas::Context&>().measure_text(
                  std::declval<const std::string&>())),
              gcanvas::vec2>);
static_assert(std::is_same_v<
              decltype(std::declval<gcanvas::Context&>().measure_text(
                  std::declval<const std::string&>(), std::declval<gcanvas::Font&>(), 16)),
              gcanvas::vec2>);

static_assert(std::is_same_v<
    decltype(std::declval<gcanvas::Font&>().get_characters()),
    const std::map<char32_t, gcanvas::character>&>);
static_assert(std::is_same_v<
    decltype(std::declval<const gcanvas::Font&>().measure_dimensions(U"j", 16)),
    gcanvas::vec2>);

namespace {

bool verify_glyph_placement()
{
    using namespace gcanvas;
    std::map<char32_t, character> glyphs;
    glyphs.emplace(U'j', character{vec2(14,60),vec2(-4,48),vec2(1,2),16,false});
    glyphs.emplace(U' ', character{vec2(0,0),vec2(0,0),vec2(0,0),12,false});
    glyphs.emplace(U'W', character{vec2(42,44),vec2(2,43),vec2(3,4),40,true});
    glyphs.emplace(0, character{vec2(8,8),vec2(0,8),vec2(5,6),10,false});
    struct Placement { float x,y,w,h; bool colored; };
    std::vector<Placement> actual;
    const auto visit = [&](const character& ch,float x,float y,float w,float h) {
        actual.push_back({x,y,w,h,ch.has_color});
    };
    // Negative bearing, empty advancing space, missing positive codepoint,
    // newline reset and explicit zero-codepoint fallback. Preserve existing
    // glyph lookup semantics rather than changing shaping/fallback here.
    std::u32string text = U"j W\u0301\nW";
    text.push_back(0);
    detail::visit_glyph_placements(glyphs,72.0f,32,10.0f,20.0f,text,visit);
    const std::vector<Placement> expected{
        {8,28,7,30,false},
        {25,30.5f,21,22,true},
        {11,66.5f,21,22,true},
        {30,84,4,4,false}
    };
    if (actual.size()!=expected.size() || glyphs.size()!=4U) return false;
    for (std::size_t i=0;i<expected.size();++i)
    {
        const auto& a=actual[i];
        const auto& e=expected[i];
        if (a.x!=e.x || a.y!=e.y || a.w!=e.w || a.h!=e.h || a.colored!=e.colored)
            return false;
    }
    actual.clear();
    detail::visit_glyph_placements(glyphs,72.0f,32,10.0f,20.0f,U" \u0301",visit);
    return actual.empty() && glyphs.size()==4U;
}

bool verify_layer_effect_plan()
{
    using namespace gcanvas::detail;
    LayerEffectPlan plan{};
    LayerEffectCost cost{};
    if (!validate_layer_effect_plan(plan, cost) || cost.work_units != 1U ||
        cost.scratch_targets != 0U || cost.halo_x != 0U || cost.halo_y != 0U)
        return false;
    if (!append_layer_filter(plan, LayerFilterAbi::Gaussian5) ||
        !validate_layer_effect_plan(plan, cost) || cost.work_units != 3U ||
        cost.scratch_targets != 1U || cost.halo_x != 2U || cost.halo_y != 2U)
        return false;
    if (!append_layer_filter(plan, LayerFilterAbi::Gaussian17) ||
        !validate_layer_effect_plan(plan, cost) || cost.work_units != 39U ||
        cost.scratch_targets != 1U || cost.halo_x != 10U || cost.halo_y != 10U)
        return false;
    LayerEffectPlan variable{};
    if (!append_layer_filter(variable, LayerFilterAbi::Gaussian17) ||
        !validate_layer_effect_plan(variable, cost) || cost.work_units != 37U ||
        cost.halo_x != 8U || cost.halo_y != 8U)
        return false;

    // Fail without publishing new costs for uninitialized input, attachment
    // feedback, odd terminal state, wrong ABI/axis/slot, or excessive count.
    const LayerEffectCost sentinel{123U, 456U, 789U, 321U};
    const auto reject = [&](const LayerEffectPlan& invalid) {
        auto unchanged = sentinel;
        return !validate_layer_effect_plan(invalid, unchanged) &&
            unchanged.work_units == sentinel.work_units &&
            unchanged.scratch_targets == sentinel.scratch_targets &&
            unchanged.halo_x == sentinel.halo_x && unchanged.halo_y == sentinel.halo_y;
    };
    auto invalid = plan;
    invalid.passes[0].input = LayerAttachment::Scratch;
    if (!reject(invalid)) return false;
    invalid = plan;
    invalid.passes[0].output = LayerAttachment::Layer;
    if (!reject(invalid)) return false;
    invalid = plan;
    invalid.pass_count = 3U;
    if (!reject(invalid)) return false;
    invalid = plan;
    invalid.passes[1].axis = LayerAxis::Horizontal;
    if (!reject(invalid)) return false;
    invalid = plan;
    invalid.passes[1].abi = LayerFilterAbi::Gaussian17;
    if (!reject(invalid)) return false;
    invalid = plan;
    invalid.passes[2].parameter_slot = 0U;
    if (!reject(invalid)) return false;
    invalid = plan;
    invalid.passes[2].abi = static_cast<LayerFilterAbi>(255U);
    if (!reject(invalid)) return false;
    invalid = plan;
    invalid.pass_count = kMaxLayerFragmentPasses + 2U;
    if (!reject(invalid)) return false;

    if (!append_layer_filter(plan, LayerFilterAbi::Gaussian5) ||
        !append_layer_filter(plan, LayerFilterAbi::Gaussian17) ||
        !validate_layer_effect_plan(plan, cost) ||
        plan.pass_count != kMaxLayerFragmentPasses || cost.work_units != 77U ||
        cost.halo_x != 20U || cost.halo_y != 20U ||
        append_layer_filter(plan, LayerFilterAbi::Gaussian17) ||
        plan.pass_count != kMaxLayerFragmentPasses ||
        !validate_layer_effect_plan(plan, cost) || cost.work_units != 77U)
        return false;
    return !append_layer_filter(variable, static_cast<LayerFilterAbi>(255U)) &&
           variable.pass_count == 2U;
}

// Independent discrete UNORM8 convolution, with zero-initialized output
// per pass. Compare a local-origin allocation against a whole surface.
// This deliberately exercises full shader support (not the user radius).
using RegionPixel = std::array<int, 4>;

std::vector<RegionPixel> render_region_reference(
    const gcanvas::detail::LayerEffectPlan& effect,
    const gcanvas::detail::LayerRegionPlan& region)
{
    using namespace gcanvas::detail;
    const auto tile = region.allocation;
    const int width = tile.x1 - tile.x0, height = tile.y1 - tile.y0;
    const auto index = [&](int x, int y) {
        return static_cast<std::size_t>((y - tile.y0) * width + x - tile.x0);
    };
    const auto within = [](LayerPixelRect r, int x, int y) {
        return x >= r.x0 && x < r.x1 && y >= r.y0 && y < r.y1;
    };
    std::vector<RegionPixel> pixels(static_cast<std::size_t>(width * height));
    for (int y = region.capture.y0; y < region.capture.y1; ++y)
        for (int x = region.capture.x0; x < region.capture.x1; ++x)
        {
            const int alpha = (x * 17 + y * 29) % 256;
            pixels[index(x,y)] = {alpha, alpha / 2, (x + y) % (alpha + 1), alpha};
        }
    for (std::size_t i = 0; i < effect.pass_count; ++i)
    {
        const auto& pass = effect.passes[i];
        const auto& area = region.passes[i];
        const bool horizontal = pass.axis == LayerAxis::Horizontal;
        const int radius = pass.abi == LayerFilterAbi::Gaussian5 ? 2 : 8;
        const double sigma = pass.abi == LayerFilterAbi::Gaussian5 ? 1.0 : 3.0;
        const auto weight = [sigma](int k) {
            const double q = static_cast<double>(k) / sigma;
            return std::exp(-0.5 * q * q);
        };
        double total = 0.0;
        for (int k = -radius; k <= radius; ++k) total += weight(k);
        std::vector<RegionPixel> next(pixels.size());
        for (int y = area.output.y0; y < area.output.y1; ++y)
            for (int x = area.output.x0; x < area.output.x1; ++x)
            {
                std::array<double, 4> sums{};
                for (int k = -radius; k <= radius; ++k)
                {
                    const int sx = x + (horizontal ? k : 0);
                    const int sy = y + (horizontal ? 0 : k);
                    if (!within(tile,sx,sy)) continue;
                    const auto& p = pixels[index(sx,sy)];
                    for (std::size_t ch = 0; ch < p.size(); ++ch)
                        sums[ch] += weight(k) * p[ch] / total;
                }
                for (std::size_t ch = 0; ch < sums.size(); ++ch)
                    next[index(x,y)][ch] = static_cast<int>(std::lround(sums[ch]));
            }
        pixels.swap(next);
    }
    return pixels;
}

bool verify_layer_regions()
{
    using namespace gcanvas::detail;
    using gcanvas::LayerFilterAbi;
    LayerEffectPlan mixed{};
    if (!append_layer_filter(mixed, LayerFilterAbi::Gaussian5) ||
        !append_layer_filter(mixed, LayerFilterAbi::Gaussian17))
        return false;
    LayerRegionPlan r{};
    constexpr LayerPixelRect whole{0,0,100,80};
    if (!plan_layer_regions(mixed,100,80,whole,whole,r) ||
        !(r.allocation == whole) || !(r.capture == whole) ||
        r.target_pixels != 8000U || r.scope_pixels != 16000U ||
        r.work_pixels != 344000U || r.scratch_targets != 1U)
        return false;
    // Full isolated contribution, then crop requested output independently.
    if (!plan_layer_regions(mixed,100,80,{30,25,50,45},whole,r) ||
        !(r.output == LayerPixelRect{20,15,60,55}) ||
        !(r.capture == LayerPixelRect{30,25,50,45}) ||
        !(r.allocation == LayerPixelRect{20,14,60,56}) || r.target_pixels != 1680U ||
        r.work_pixels != 72240U || r.scope_pixels != 3360U)
        return false;
    if (!plan_layer_regions(mixed,100,80,whole,{45,35,46,36},r) ||
        !(r.capture == LayerPixelRect{35,25,56,46}) ||
        !(r.allocation == LayerPixelRect{34,24,56,46}) ||
        r.target_pixels != 484U || r.scope_pixels != 968U ||
        r.work_pixels != 20812U ||
        !(r.passes[0].output == LayerPixelRect{37,25,54,46}) ||
        !(r.passes[3].sample == LayerPixelRect{45,27,46,44}) ||
        !(r.passes[3].output == LayerPixelRect{45,35,46,36}))
        return false;
    // A final parent clip may select only the halo of a source outside it.
    if (!plan_layer_regions(mixed,100,80,{30,25,50,45},{51,30,54,35},r) ||
        r.capture.empty() || r.output.empty() ||
        !(r.output == LayerPixelRect{51,30,54,35}))
        return false;
    if (!plan_layer_regions(mixed,100,80,{-10,-5,3,4},whole,r) ||
        !(r.source_support == LayerPixelRect{0,0,3,4}) ||
        !(r.output == LayerPixelRect{0,0,13,14}))
        return false;
    if (!plan_layer_regions(mixed,100,80,{10,10,11,11},{90,70,91,71},r) ||
        !r.output.empty() || !r.allocation.empty() || r.scope_pixels != 0U ||
        r.work_pixels != 0U || r.scratch_targets != 0U)
        return false;
    r.work_pixels = 123U;
    if (plan_layer_regions(mixed,100,80,{5,5,4,7},whole,r) || r.work_pixels != 123U ||
        plan_layer_regions(mixed,0,80,whole,whole,r) || r.work_pixels != 123U)
        return false;
    const auto max = (std::numeric_limits<int>::max)();
    const LayerPixelRect enormous{0,0,max,max};
    if (plan_layer_regions(mixed,max,max,enormous,enormous,r) || r.work_pixels != 123U)
        return false;
    if (!plan_layer_regions(mixed,max,max,{max-2,max-2,max,max},
                            {max-1,max-1,max,max},r) ||
        r.allocation.x1 != max || r.allocation.y1 != max)
        return false;

    // Odd root height: align GL's bottom-origin offset, not the numeric
    // top-left lower edge. Vulkan's y0 and both X origins are also even.
    if (!plan_layer_regions(mixed,101,81,{30,25,50,45},{0,0,101,81},r) ||
        !(r.output == LayerPixelRect{20,15,60,55}) ||
        !(r.allocation == LayerPixelRect{20,14,60,55}) ||
        r.target_pixels != 1640U || r.scope_pixels != 3280U ||
        r.work_pixels != 70520U)
        return false;

    if (check_full_layer_budget(100,80,1,true,2,0,39,32000,312000) != LayerFrameBudget::Ok ||
        check_full_layer_budget(100,80,1,true,2,0,39,31999,312000) != LayerFrameBudget::Retained ||
        check_full_layer_budget(100,80,1,true,2,0,39,32000,311999) != LayerFrameBudget::Work ||
        check_full_layer_budget(100,80,1,false,1,0,1,7999,8000) != LayerFrameBudget::Target ||
        check_full_layer_budget(100,80,1,true,1,1,39,16000,312000) != LayerFrameBudget::Work ||
        check_full_layer_budget(100,80,1,true,0,0,39,32000,312000) != LayerFrameBudget::Retained)
        return false;

    // All 31 stage sequences: reconstruct full-frame associated RGBA from
    // independently allocated requested tiles, including the physical
    // surface boundaries and a partial source bound. No tile seam allowed.
    constexpr int w = 19, h = 17;
    constexpr LayerPixelRect surface{0,0,w,h};
    constexpr LayerPixelRect sources[] = {{0,0,w,h},{-3,3,8,15},{8,5,16,12},{17,16,22,20}};
    for (std::size_t count = 0; count <= gcanvas::kMaxLayerEffectStages; ++count)
        for (std::size_t mask = 0; mask < (std::size_t{1} << count); ++mask)
        {
            LayerEffectPlan effect{};
            for (std::size_t i = 0; i < count; ++i)
                if (!append_layer_filter(effect, (mask & (std::size_t{1} << i)) != 0U
                        ? LayerFilterAbi::Gaussian17 : LayerFilterAbi::Gaussian5))
                    return false;
            for (const auto source : sources)
            {
                // Render the independent baseline on the WHOLE physical
                // surface, not a forward-support-optimized planner output.
                LayerRegionPlan full{};
                full.surface = full.allocation = full.output = surface;
                full.capture = intersect_layer_rect(source,surface);
                full.pass_count = effect.pass_count;
                for (std::size_t i = 0; i < effect.pass_count; ++i)
                    full.passes[i] = {surface,surface,surface};
                const auto expected = render_region_reference(effect, full);
                for (int y0 = 0; y0 < h; y0 += 5)
                    for (int x0 = 0; x0 < w; x0 += 6)
                    {
                        const LayerPixelRect request{x0,y0,min_edge(x0+6,w),min_edge(y0+5,h)};
                        LayerRegionPlan local{};
                        if (!plan_layer_regions(effect,w,h,source,request,local))
                            return false;
                        if (!local.allocation.empty() &&
                            (local.allocation.x0 % 2 || local.allocation.y0 % 2 ||
                             (h - local.allocation.y1) % 2))
                            return false;
                        const auto actual = render_region_reference(effect,local);
                        const int lw = local.allocation.x1 - local.allocation.x0;
                        for (int y = request.y0; y < request.y1; ++y)
                            for (int x = request.x0; x < request.x1; ++x)
                            {
                                RegionPixel p{};
                                if (x >= local.output.x0 && x < local.output.x1 &&
                                    y >= local.output.y0 && y < local.output.y1)
                                    p = actual[static_cast<std::size_t>(
                                        (y-local.allocation.y0)*lw+x-local.allocation.x0)];
                                if (p != expected[static_cast<std::size_t>(y*w+x)])
                                    return false;
                            }
                    }
            }
        }
    return true;
}

void verify_font_atlas_packing()
{
    gcanvas::detail::FontAtlasPacker packer(32);
    const auto require_rejection = [&](unsigned int width, unsigned int height) {
        try
        {
            (void)packer.place(width, height);
        }
        catch (const std::length_error&)
        {
            return;
        }
        check(false, "%s", (std::string("out-of-bounds glyph was admitted to the atlas")).c_str());
    };

    require_rejection(25, 1);
    require_rejection(1, 25);
    const auto tall = packer.place(9, 11);
    require_rejection(24, 20);
    (void)packer.place(0, 0);
    const auto short_glyph = packer.place(11, 3);
    const auto wrapped = packer.place(24, 9);
    if (tall.x != 4 || tall.y != 4 || short_glyph.x != 17 || short_glyph.y != 4 ||
        wrapped.x != 4 || wrapped.y != 19)
        check(false, "%s", (std::string("atlas packing lost row height or placement after rejection")).c_str());
    require_rejection(1, 1);
}
} // namespace

suite("gcanvas contract") {
    it("packs each 16-triangle round cap into eight quads without losing its outer rim") {
        const auto path = gcanvas::Path::from_svg("M10 10 L30 10");
        const auto paint = gcanvas::Paint::solid(gcanvas::color(255, 255, 255, 255));
        // One line segment plus two round caps.
        const auto mesh = gcanvas::detail::tessellate_path(path, paint, {}, 4.0f, 17, 256);
        check(mesh.mask_quads.size() == 17U);
        for (std::size_t i = 1; i < mesh.mask_quads.size(); ++i)
        {
            const auto& vertices = mesh.mask_quads[i].vertices;
            const float x = i <= 8 ? 10.0f : 30.0f;
            check(vertices[2].x == x && vertices[2].y == 10.0f);
            for (int j : {0, 1, 3})
            {
                const float radius = std::hypot(vertices[j].x - x, vertices[j].y - 10.0f);
                check(std::abs(radius - 2.0f) < 1e-5f);
            }
        }
        check_throws_as(gcanvas::detail::tessellate_path(path, paint, {}, 4.0f, 16, 256),
                        std::length_error);
    }

    it("holds the public API contract") {

    verify_font_atlas_packing();
    check(!(!verify_layer_effect_plan()));
    check(!(!verify_layer_regions()));
    check(!(!verify_glyph_placement()));
    gcanvas::WindowConfig config{};
    gcanvas::ResourceLimits limits{};
    check(config.backend == gcanvas::Backend::Vulkan);
    check(!(gcanvas::Backend::OpenGL == gcanvas::Backend::OpenGLES ||
        gcanvas::Backend::OpenGL == gcanvas::Backend::Vulkan ||
        gcanvas::Backend::OpenGLES == gcanvas::Backend::Vulkan));
    check(!(limits.max_images != 256 || limits.max_fonts != 32 || limits.max_path_surfaces != 16 ||
        limits.max_path_surface_pixels != 4096U * 4096U || limits.max_path_mesh_quads != 262144U ||
        limits.path_paint_texture_size != 256U || limits.max_clip_vertices != 64U ||
        limits.max_shadow_samples != 25U || limits.max_blur_samples != 25U ||
        limits.max_blur_commands != 65536U));
    const gcanvas::Path path =
        gcanvas::Path::from_svg("M1 2 L3 4 h5 v6 q1 2 3 4 c1 2 3 4 5 6 a4 3 30 0 1 10 8 z");
    check(!(path.empty() || path.commands().size() < 8U));
    const gcanvas::Transform transform = gcanvas::Transform::translation(4.0f, 5.0f) *
                                         gcanvas::Transform::rotation(0.5f) *
                                         gcanvas::Transform::scaling(2.0f, 3.0f);
    gcanvas::Transform inverse;
    check(!(!transform.invert(inverse)));
    float x = 0.0f, y = 0.0f, restored_x = 0.0f, restored_y = 0.0f;
    transform.map(7.0f, 9.0f, x, y);
    inverse.map(x, y, restored_x, restored_y);
    check(!(std::fabs(restored_x - 7.0f) > 0.001f || std::fabs(restored_y - 9.0f) > 0.001f));
    const auto gradient = gcanvas::Paint::linear_gradient(
        0.0f, 0.0f, 10.0f, 0.0f,
        {{1.0f, gcanvas::color(0, 0, 255)}, {0.0f, gcanvas::color(255, 0, 0)}});
    check(!(gradient.stops().front().offset != 0.0f || gradient.stops().back().offset != 1.0f));
    }
}
