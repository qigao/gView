#define TINYTEST_NO_MAIN
#define TT_NO_CONTEXT_KEYWORD
#include "tinytest.hpp"

#include <gcanvas/shader_assets.hpp>
#include "layer_filter_contract.hpp"
#include "shader_builtins.hpp"
#include "shader_runtime.hpp"
#include "shaders/generated/image_assets.inc"
#include "shaders/generated/gaussian5_assets.inc"
#include "shaders/generated/gaussian17_assets.inc"

#include "../src/shader_json.hpp"
#include <picosha2.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace
{

using namespace gcanvas;
namespace model = gcanvas::shader;
using gcanvas::shader::Json;

#define CHECK_RUNTIME(expression) \
    do { if (!(expression)) check(false, "%s", (std::string(\
        std::string("shader runtime line ") + std::to_string(__LINE__) + ": " #expression)).c_str()); } while (false)

template<typename Exception, typename Function>
bool rejects(Function&& operation)
{
    try { operation(); }
    catch (const Exception&) { return true; }
    return false;
}

template<std::size_t N>
std::string_view bytes(const char (&source)[N]) { return {source, N - 1U}; }

float packed_float(const MaterialSnapshot& value, std::size_t offset)
{
    CHECK_RUNTIME(offset + sizeof(float) <= value.parameter_size);
    float result = 0;
    std::memcpy(&result, value.parameters.data() + offset, sizeof(result));
    return result;
}

struct AssetInputs
{
    Json manifest = Json::parse(bytes(model::embedded::color_matrix_manifest));
    std::array<std::string, 3> payloads = {
        std::string(bytes(model::embedded::color_matrix_spirv)),
        std::string(bytes(model::embedded::color_matrix_glsl410)),
        std::string(bytes(model::embedded::color_matrix_essl300))};

    ShaderAsset load() const
    {
        return ShaderAsset::from_memory(manifest.dump(), {payloads[0], payloads[1], payloads[2]});
    }

    void update_payload_digest(std::size_t index)
    {
        const char* names[] = {"fragment.spv", "fragment.glsl410", "fragment.essl300"};
        auto& metadata = manifest.at("artifacts").at(names[index]);
        metadata["bytes"] = payloads[index].size();
        metadata["sha256"] = picosha2::hash256_hex_string(payloads[index]);
    }
};

// This owner exercises the production resource registry without a GPU. Any
// accidental rendering call fails; backend pixel tests cover actual execution.
class CpuContext final : public Context
{
public:
    explicit CpuContext(model::Target target = model::Target::OpenGL410,
                        ResourceLimits limits = {})
        : Context({}, limits), resources(*this, target, limits), target_(target) {}

    Backend backend() const noexcept override
    {
        if (target_ == model::Target::Vulkan) return Backend::Vulkan;
        return target_ == model::Target::OpenGLES300 ? Backend::OpenGLES : Backend::OpenGL;
    }
    Shader& create_shader(const ShaderAsset& asset) override
    {
        return resources.create_shader(asset, [](const Shader&) {});
    }
    Material& create_material(Shader& shader) override { return resources.create_material(shader); }
    ShaderRuntimeStats shader_runtime_stats() const override { return resources.stats(); }

    void stroke_rect(float, float, float, float) override { unsupported(); }
    void stroke_rounded_rect(float, float, float, float, float) override { unsupported(); }
    void stroke_rounded_rect(float, float, float, float, float, float, float, float) override { unsupported(); }
    void stroke_circle(float, float, float) override { unsupported(); }
    void stroke_ellipse(float, float, float, float) override { unsupported(); }
    void fill_rect(float, float, float, float) override { unsupported(); }
    void fill_rounded_rect(float, float, float, float, float) override { unsupported(); }
    void fill_rounded_rect(float, float, float, float, float, float, float, float) override { unsupported(); }
    void fill_circle(float, float, float) override { unsupported(); }
    void fill_ellipse(float, float, float, float) override { unsupported(); }
    void draw_text(float, float, std::string) override { unsupported(); }
    void draw_text(float, float, std::u32string) override { unsupported(); }
    void draw_image(float, float, float, float, Image&, bool) override { unsupported(); }
    void draw_image(float, float, float, float, Image&, float, float, float, float, bool) override { unsupported(); }
    void draw_image(float, float, float, float, Image&, Material&, const Transform&) override { unsupported(); }
    void draw_image(float, float, float, float, Image&, Material&, float, float, float, float,
                    const Transform&) override { unsupported(); }
    void draw_rounded_image(float, float, float, float, Image&, float, bool) override { unsupported(); }
    void draw_rounded_image(float, float, float, float, Image&, float, float, float, float, bool) override { unsupported(); }
    void draw_rounded_image(float, float, float, float, Image&, float, float, float, float,
                            float, float, float, float, bool) override { unsupported(); }
    void draw_circle_shadow(float, float, float, float) override { unsupported(); }
    void draw_rect_shadow(float, float, float, float, float) override { unsupported(); }
    void draw_rounded_rect_shadow(float, float, float, float, float, float) override { unsupported(); }
    void draw_rounded_rect_shadow(float, float, float, float, float, float, float, float, float) override { unsupported(); }
    void set_clear_color(color) override { unsupported(); }
    void set_rect_mask(float, float, float, float) override { unsupported(); }
    void remove_rect_mask() override { unsupported(); }
    void draw_frame() override { unsupported(); }
    void present_frame() override { unsupported(); }
    std::vector<std::uint8_t> read_pixels() override { unsupported(); }
    void resize_context(int, int) override { unsupported(); }
    void set_vsync(bool) override { unsupported(); }
    Image& create_image(const std::string&, ImageConfig) override { unsupported(); }
    Image& create_image(int, int, int, const unsigned char*, std::size_t, ImageConfig) override { unsupported(); }
    Font& create_font(const std::string&) override { unsupported(); }
    Font& create_font(const unsigned char*, std::size_t) override { unsupported(); }

    model::RuntimeResources resources;

private:
    [[noreturn]] static void unsupported() { throw std::logic_error("CPU resource owner cannot render"); }
    void register_image(Image*) override { unsupported(); }
    void register_font(Font*) override { unsupported(); }
    void update_image(Image*) override { unsupported(); }
    void draw_tessellated_path(const Path&, const Paint&, float, const Transform&) override { unsupported(); }
    void draw_tessellated_path_blur(const Path&, const Paint&, float, const ShadowKernel&,
                                    float, const Transform&) override { unsupported(); }
    void draw_text_alpha_mask(float, float, std::u32string, float, const Transform&) override { unsupported(); }
    void draw_image_alpha_mask(float, float, float, float, Image&, float,
                               const Transform&) override { unsupported(); }
    void draw_tessellated_path_eroded_shadow(const Path&, float, const ShadowKernel&,
                                            const Transform&) override { unsupported(); }
    void draw_tessellated_path_inset_shadow(const Path&, float, float, float, const ShadowKernel&,
                                           float, const Transform&) override { unsupported(); }
    void draw_text_inset_alpha_mask(float, float, std::u32string, float, float, float,
                                    const Transform&) override { unsupported(); }
    void draw_image_inset_alpha_mask(float, float, float, float, Image&, float, float, float,
                                     const Transform&) override { unsupported(); }
    void draw_inset_shadow(const InsetShadow&) override { unsupported(); }
    void prepare() override { unsupported(); }
    model::Target target_;
};

// Same semantic identity, deliberately different host names/order/offsets.
struct PaddedParameters
{
    std::uint64_t application_state = 0;
    model::Float4 offset{};
    unsigned char unrelated[12]{};
    model::Float4x4 transform{};
};

cmeta_reflect_data(PaddedParameters, "gcanvas.image.color_matrix.parameters.v1",
    cmeta_data_field_id(model::Float4, offset, "gcanvas.image.color_matrix.bias",
        &model::Float4_cmeta_data, &model::Float4_cmeta_type)
    cmeta_data_field_id(model::Float4x4, transform, "gcanvas.image.color_matrix.matrix",
        &model::Float4x4_cmeta_data, &model::Float4x4_cmeta_type)
);

void check_asset_input_lifetime_and_validation()
{
    const auto& builtin = model::color_matrix_asset();
    AssetInputs input;
    const auto asset = input.load();
    CHECK_RUNTIME(asset.identity() == builtin.identity());
    CHECK_RUNTIME(asset.identity().size() == 64);
    CHECK_RUNTIME(cmeta_data_desc_valid(&asset.parameter_schema()));
    CHECK_RUNTIME(cmeta_data_desc_equal(&asset.parameter_schema(), generated::ColorMatrixParams_data()));
    const auto original_gl = std::string(asset.payload(model::Target::OpenGL410));
    const auto descriptor = &asset.parameter_schema();
    const auto copied = asset;
    input.manifest = Json::object();
    for (auto& payload : input.payloads) payload.assign(17, 'x');
    CHECK_RUNTIME(copied.payload(model::Target::OpenGL410) == original_gl);
    CHECK_RUNTIME(&copied.parameter_schema() == descriptor);
    CHECK_RUNTIME(std::string_view(descriptor->stable_id) == asset.model().schema.id);
    CHECK_RUNTIME(cmeta_data_desc_valid(descriptor));

    for (std::size_t index = 0; index < 3; ++index)
    {
        AssetInputs corrupt;
        corrupt.payloads[index].back() ^= 1;
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] { corrupt.load(); }));
        corrupt = AssetInputs{};
        corrupt.payloads[index].clear();
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] { corrupt.load(); }));
    }
    AssetInputs corrupt;
    corrupt.manifest["contract"]["input_alpha"] = "premultiplied";
    CHECK_RUNTIME(rejects<std::invalid_argument>([&] { corrupt.load(); }));
    corrupt = AssetInputs{};
    corrupt.manifest["provenance"]["runtime_test_host"] = "different";
    CHECK_RUNTIME(rejects<std::invalid_argument>([&] { corrupt.load(); }));
    corrupt = AssetInputs{};
    corrupt.manifest["artifacts"]["fragment.spv"]["bytes"] = 4U;
    CHECK_RUNTIME(rejects<std::invalid_argument>([&] { corrupt.load(); }));
    corrupt = AssetInputs{};
    corrupt.payloads[0][0] = 0;
    corrupt.update_payload_digest(0);
    CHECK_RUNTIME(rejects<std::invalid_argument>([&] { corrupt.load(); }));
    corrupt = AssetInputs{};
    corrupt.payloads[1].replace(0, 12, "#version 450");
    corrupt.update_payload_digest(1);
    CHECK_RUNTIME(rejects<std::invalid_argument>([&] { corrupt.load(); }));
    corrupt = AssetInputs{};
    corrupt.payloads[0][20] = 0;
    corrupt.payloads[0][21] = 0;
    corrupt.payloads[0][22] = 0;
    corrupt.payloads[0][23] = 0;
    corrupt.update_payload_digest(0);
    CHECK_RUNTIME(rejects<std::invalid_argument>([&] { corrupt.load(); }));

    // Actual payload content participates in native program cache identity,
    // even when supplied manifests have identical compiler provenance.
    AssetInputs changed;
    changed.payloads[1] += "\n// distinct validated payload\n";
    changed.update_payload_digest(1);
    CHECK_RUNTIME(changed.load().identity() != builtin.identity());

    // Host paths/tool provenance do not prevent reuse of identical content.
    AssetInputs another_host;
    another_host.manifest["provenance"]["runtime_test_host"] = "different";
    const auto key = picosha2::hash256_hex_string(another_host.manifest.at("provenance").dump());
    another_host.manifest["build_key"] = key;
    for (auto& [name, item] : another_host.manifest["artifacts"].members())
        item["path"] = "generations/" + key + "/" + name;
    CHECK_RUNTIME(another_host.load().identity() == builtin.identity());
}

void check_material_snapshots()
{
    for (const auto target : {model::Target::Vulkan, model::Target::OpenGL410, model::Target::OpenGLES300})
    {
        CpuContext context(target);
        const Shader* realized = nullptr;
        auto& shader = context.resources.create_shader(model::color_matrix_asset(),
            [&](const Shader& candidate) { realized = &candidate; });
        CHECK_RUNTIME(realized == &shader);
        CHECK_RUNTIME(shader.plan().target == target);
        CHECK_RUNTIME(shader.payload() == shader.asset().payload(target));
        auto& material = context.create_material(shader);
        const auto defaults = context.resources.snapshot(material);
        CHECK_RUNTIME(defaults.shader == &shader && defaults.parameter_size == 80);
        for (std::size_t scalar = 0; scalar < 16; ++scalar)
            CHECK_RUNTIME(packed_float(defaults, scalar * 4U) == (scalar % 5U == 0 ? 1.0f : 0.0f));
        for (std::size_t scalar = 0; scalar < 4; ++scalar)
            CHECK_RUNTIME(packed_float(defaults, 64U + scalar * 4U) == 0.0f);

        generated::ColorMatrixParams first;
        for (std::size_t scalar = 0; scalar < 16; ++scalar)
            first.matrix[scalar] = static_cast<float>(scalar + 1) / 32.0f;
        for (std::size_t scalar = 0; scalar < 4; ++scalar)
            first.bias[scalar] = static_cast<float>(scalar + 1) / 8.0f;
        material.set_parameters(*generated::ColorMatrixParams_data(), &first, sizeof(first));
        const auto queued_first = context.resources.snapshot(material);
        first.bias[0] = 0.875f;
        material.set_parameters(*generated::ColorMatrixParams_data(), &first, sizeof(first));
        const auto queued_second = context.resources.snapshot(material);
        std::fill_n(first.matrix, 16, 0.0f);
        std::fill_n(first.bias, 4, 0.0f);
        CHECK_RUNTIME(packed_float(queued_first, 64) == 0.125f);
        CHECK_RUNTIME(packed_float(queued_second, 64) == 0.875f);
        CHECK_RUNTIME(packed_float(queued_first, 4) == 2.0f / 32.0f);
        CHECK_RUNTIME(packed_float(material.snapshot(), 4) == 2.0f / 32.0f);
        CHECK_RUNTIME(std::all_of(queued_first.parameters.begin() + queued_first.parameter_size,
            queued_first.parameters.end(), [](auto value) { return value == 0; }));

        PaddedParameters native;
        native.application_state = 0x12345678;
        for (std::size_t scalar = 0; scalar < 4; ++scalar)
            native.offset[scalar] = static_cast<float>(scalar + 1) / 4.0f;
        for (std::size_t scalar = 0; scalar < 16; ++scalar)
            native.transform[scalar] = static_cast<float>(17 - scalar) / 32.0f;
        CHECK_RUNTIME(offsetof(PaddedParameters, transform) != shader.plan().block.fields[0].offset);
        material.set_parameters(*cmeta_reflected_data(PaddedParameters), &native, sizeof(native));
        const auto before_failure = material.snapshot();
        CHECK_RUNTIME(packed_float(before_failure, 0) == 17.0f / 32.0f);
        CHECK_RUNTIME(packed_float(before_failure, 64) == 0.25f);
        native.offset[2] = std::numeric_limits<float>::infinity();
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] {
            material.set_parameters(*cmeta_reflected_data(PaddedParameters), &native, sizeof(native));
        }));
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] {
            material.set_parameters(*generated::ColorMatrixParams_data(), &first, sizeof(first) - 1);
        }));
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] {
            material.set_parameters(*generated::ColorMatrixParams_data(), nullptr, sizeof(first));
        }));
        auto wrong_schema = *generated::ColorMatrixParams_data();
        wrong_schema.stable_id = "different.schema";
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] {
            material.set_parameters(wrong_schema, &first, sizeof(first));
        }));
        CHECK_RUNTIME(material.snapshot().parameters == before_failure.parameters);

        auto& default_shader = context.create_shader(model::default_image_asset());
        auto& default_material = context.create_material(default_shader);
        CHECK_RUNTIME(default_material.snapshot().parameter_size == 16);
        for (std::size_t scalar = 0; scalar < 4; ++scalar)
            CHECK_RUNTIME(packed_float(default_material.snapshot(), scalar * 4U) == 1.0f);
        CHECK_RUNTIME(context.shader_runtime_stats().shaders == 2);
        CHECK_RUNTIME(context.shader_runtime_stats().materials == 2);

        CpuContext foreign(target);
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] { foreign.create_material(shader); }));
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] { foreign.resources.snapshot(material); }));

        std::array<bool, 4> rejected{};
        std::thread worker([&] {
            rejected[0] = rejects<std::logic_error>([&] {
                material.set_parameters(*generated::ColorMatrixParams_data(), &first, sizeof(first));
            });
            rejected[1] = rejects<std::logic_error>([&] { material.snapshot(); });
            rejected[2] = rejects<std::logic_error>([&] { context.resources.snapshot(material); });
            rejected[3] = rejects<std::logic_error>([&] { context.create_shader(model::default_image_asset()); });
        });
        worker.join();
        CHECK_RUNTIME(std::all_of(rejected.begin(), rejected.end(), [](bool value) { return value; }));
        CHECK_RUNTIME(material.snapshot().parameters == before_failure.parameters);
    }
}

void check_resource_publication_and_limits()
{
    ResourceLimits limits;
    limits.max_shaders = 1;
    limits.max_materials = 1;
    limits.max_material_draws = 1;
    CpuContext context(model::Target::OpenGL410, limits);
    const auto& asset = model::color_matrix_asset();
    CHECK_RUNTIME(rejects<std::invalid_argument>([&] { context.resources.create_shader(asset, {}); }));
    CHECK_RUNTIME(rejects<std::runtime_error>([&] {
        context.resources.create_shader(asset, [](const Shader&) { throw std::runtime_error("backend failed"); });
    }));
    CHECK_RUNTIME(context.shader_runtime_stats().shaders == 0);
    CHECK_RUNTIME(rejects<std::logic_error>([&] {
        context.resources.create_shader(asset, [&](const Shader&) { context.create_shader(asset); });
    }));
    CHECK_RUNTIME(context.shader_runtime_stats().shaders == 0);
    auto& shader = context.create_shader(asset);
    auto& material = context.create_material(shader);
    CHECK_RUNTIME(rejects<std::length_error>([&] { context.create_shader(asset); }));
    CHECK_RUNTIME(rejects<std::length_error>([&] { context.create_material(shader); }));
    CHECK_RUNTIME(context.resources.snapshot(material).shader == &shader);
    CHECK_RUNTIME(context.shader_runtime_stats().shaders == 1);
    CHECK_RUNTIME(context.shader_runtime_stats().materials == 1);
    context.resources.clear();
    CHECK_RUNTIME(context.shader_runtime_stats().shaders == 0);
    CHECK_RUNTIME(context.shader_runtime_stats().materials == 0);

    for (int field = 0; field < 3; ++field)
    {
        auto invalid = limits;
        if (field == 0) invalid.max_shaders = 0;
        if (field == 1) invalid.max_materials = 0;
        if (field == 2) invalid.max_material_draws = 0;
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] { CpuContext owner(model::Target::Vulkan, invalid); }));
    }
    auto overflow = limits;
    overflow.max_material_draws = (std::numeric_limits<std::size_t>::max)();
    CHECK_RUNTIME(rejects<std::invalid_argument>([&] { CpuContext owner(model::Target::Vulkan, overflow); }));
}

void check_associated_filter_is_not_an_image_shader(std::string_view manifest_text,
                                                    const ShaderPayloads& payloads,
                                                    const ShaderAsset& builtin,
                                                    std::size_t block_size)
{
    const auto manifest = Json::parse(manifest_text);
    const auto asset = ShaderAsset::from_memory(manifest_text, payloads);
    CHECK_RUNTIME(asset.identity() == builtin.identity());
    const auto abi = block_size == 16U ? LayerFilterAbi::Gaussian5 : LayerFilterAbi::Gaussian17;
    auto altered_manifest = manifest;
    std::string altered_glsl(payloads.glsl410);
    altered_glsl += "\n// Alternate offline payload\n";
    auto& artifact = altered_manifest.at("artifacts").at("fragment.glsl410");
    artifact["bytes"] = altered_glsl.size();
    artifact["sha256"] = picosha2::hash256_hex_string(altered_glsl);
    const auto altered = ShaderAsset::from_memory(altered_manifest.dump(),
        {payloads.spirv, altered_glsl, payloads.essl300});
    CHECK_RUNTIME(altered.identity() != builtin.identity());
    const LayerEffectStage qualified{abi, &asset};
    const LayerEffectStage unqualified{abi, &altered};
    CHECK_RUNTIME(detail::admit_layer_effect(
        &qualified, 1U, model::Target::OpenGL410, {}, true).plan.pass_count == 2U);
    CHECK_RUNTIME(detail::admit_layer_effect(
        &unqualified, 1U, model::Target::OpenGL410, {}).plan.pass_count == 2U);
    CHECK_RUNTIME(rejects<std::invalid_argument>([&] {
        detail::admit_layer_effect(&unqualified, 1U, model::Target::OpenGL410, {}, true);
    }));
    for (const auto target : {model::Target::Vulkan, model::Target::OpenGL410,
                              model::Target::OpenGLES300})
    {
        CHECK_RUNTIME(asset.plan(target).profile == model::kPortableLayerFilterProfile);
        CHECK_RUNTIME(asset.plan(target).block.size == block_size);
        CHECK_RUNTIME(asset.payload(target) == builtin.payload(target));
        CHECK_RUNTIME(asset.layout_fingerprint(target) == builtin.layout_fingerprint(target));
        CpuContext context(target);
        bool realized = false;
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] {
            context.resources.create_shader(asset, [&](const Shader&) { realized = true; });
        }));
        CHECK_RUNTIME(!realized);
        CHECK_RUNTIME(context.shader_runtime_stats().shaders == 0);
    }
    for (const auto& entry : {std::pair<const char*, const char*>{"input_alpha", "straight"},
                             {"output_alpha", "straight"},
                             {"destination_write", "source-over"},
                             {"sampling", "clamp-edge"}})
    {
        auto wrong = manifest;
        wrong["contract"][entry.first] = entry.second;
        CHECK_RUNTIME(rejects<std::invalid_argument>([&] {
            ShaderAsset::from_memory(wrong.dump(), payloads);
        }));
    }
}

} // namespace

void check_shader_runtime()
{
    check_asset_input_lifetime_and_validation();
    check_material_snapshots();
    check_resource_publication_and_limits();
    CHECK_RUNTIME(model::gaussian5_asset().identity() != model::gaussian17_asset().identity());
    using namespace model::embedded;
    check_associated_filter_is_not_an_image_shader(bytes(gaussian5_manifest),
        {bytes(gaussian5_spirv), bytes(gaussian5_glsl410), bytes(gaussian5_essl300)},
        model::gaussian5_asset(), 16U);
    check_associated_filter_is_not_an_image_shader(bytes(gaussian17_manifest),
        {bytes(gaussian17_spirv), bytes(gaussian17_glsl410), bytes(gaussian17_essl300)},
        model::gaussian17_asset(), 48U);
}
