#include <gcanvas/shader_model.hpp>
#include <gcanvas/generated/color_matrix_parameters.hpp>
#include "shaders/generated/image_assets.inc"
#include "gaussian_kernel.hpp"
#include "shaders/generated/gaussian5_assets.inc"
#include "shaders/generated/gaussian5_parameters.hpp"
#include "shaders/generated/gaussian17_assets.inc"
#include "shaders/generated/gaussian17_parameters.hpp"

#include "../src/shader_json.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <sstream>
#include <string>
#include "tinytest.hpp"

const cmeta_data_desc* shader_schema_from_other_tu();
const cmeta_data_desc* shader_matrix_from_other_tu();
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
void check_shader_runtime();
#endif

namespace
{

namespace model = gcanvas::shader;
constexpr std::size_t kBufferSize = 256;
constexpr unsigned char kUntouched = 0xa5;

#define CHECK(expression) \
    do { if (!(expression)) check(false, "%s", (std::string(\
        std::string("line ") + std::to_string(__LINE__) + ": " #expression)).c_str()); } while (false)

struct ScalarParams
{
    float gain = 1.25f;
};

cmeta_reflect_data(ScalarParams, "test.scalar",
    cmeta_data_field_id(float, gain, "test.gain", &cmeta_data_float, &cmeta_type_float)
);

struct MixedParams
{
    unsigned char owner_data[13]{};
    float gain = 2.5f;
    model::Float2 pair = {3.5f, 4.5f};
    model::Float3 triplet = {5.5f, 6.5f, 7.5f};
    float tail = 7.75f;
    model::Float4 vector = {8.5f, 9.5f, 10.5f, 11.5f};
    model::Float4x4 transform{};
};

cmeta_reflect_data(MixedParams, "test.shader.mixed",
    cmeta_data_field_id(float, gain, "test.shader.gain", &cmeta_data_float, &cmeta_type_float)
    cmeta_data_field_id(model::Float2, pair, "test.shader.pair",
        &model::Float2_cmeta_data, &model::Float2_cmeta_type)
    cmeta_data_field_id(model::Float3, triplet, "test.shader.triplet",
        &model::Float3_cmeta_data, &model::Float3_cmeta_type)
    cmeta_data_field_id(float, tail, "test.shader.tail", &cmeta_data_float, &cmeta_type_float)
    cmeta_data_field_id(model::Float4, vector, "test.shader.vector",
        &model::Float4_cmeta_data, &model::Float4_cmeta_type)
    cmeta_data_field_id(model::Float4x4, transform, "test.shader.matrix",
        &model::Float4x4_cmeta_data, &model::Float4x4_cmeta_type)
);

model::Schema mixed_schema()
{
    model::Schema schema;
    schema.id = "test.shader.mixed";
    schema.cpp_name = "MixedParams";
    schema.field_count = 6;
    const char* names[] = {"gain", "pair", "triplet", "tail", "vector", "matrix"};
    const char* ids[] = {"test.shader.gain", "test.shader.pair", "test.shader.triplet",
                         "test.shader.tail", "test.shader.vector", "test.shader.matrix"};
    const model::ValueType types[] = {model::ValueType::Float, model::ValueType::Float2,
        model::ValueType::Float3, model::ValueType::Float, model::ValueType::Float4, model::ValueType::Float4x4};
    for (std::size_t i = 0; i < schema.field_count; ++i)
    {
        schema.fields[i].name = names[i];
        schema.fields[i].id = ids[i];
        schema.fields[i].type = types[i];
    }
    return schema;
}

model::BindingPlan mixed_plan(const model::Schema& schema)
{
    model::BindingPlan plan;
    plan.entry = "main";
    plan.block.name = "MaterialParameters";
    plan.block.set = 1;
    plan.block.size = 112;
    plan.block.field_count = schema.field_count;
    const std::uint32_t offsets[] = {0, 8, 16, 28, 32, 48};
    for (std::size_t i = 0; i < schema.field_count; ++i)
    {
        plan.block.fields[i].id = schema.fields[i].id;
        plan.block.fields[i].offset = offsets[i];
    }
    auto& matrix = plan.block.fields[5];
    matrix.matrix_stride = 16;
    matrix.matrix_major = model::MatrixMajor::Column;
    matrix.matrix_transposed = true;
    plan.texture.image_id = "test.shader.image";
    plan.texture.sampler_id = "test.shader.sampler";
    plan.texture.image_name = "sourceImage";
    plan.texture.sampler_name = "sourceSampler";
    plan.texture.image_set = 2;
    plan.texture.sampler_set = 2;
    plan.texture.sampler_binding = 1;
    return plan;
}

float packed_float(const unsigned char* bytes, std::size_t offset)
{
    float value = 0;
    std::memcpy(&value, bytes + offset, sizeof(value));
    return value;
}

std::string replace_once(std::string source, const std::string& from, const std::string& to)
{
    const auto offset = source.find(from);
    CHECK(offset != std::string::npos);
    source.replace(offset, from.size(), to);
    return source;
}

void check_packing_and_padding()
{
    const auto schema = mixed_schema();
    auto plan = mixed_plan(schema);
    MixedParams native;
    for (std::size_t i = 0; i < 16; ++i) native.transform[i] = static_cast<float>(i + 1);
    CHECK(offsetof(MixedParams, transform) != plan.block.fields[5].offset);
    CHECK(cmeta_data_desc_valid(cmeta_reflected_data(MixedParams)));
    std::array<unsigned char, kBufferSize> output;
    output.fill(kUntouched);
    CHECK(model::pack_parameters(schema, plan, *cmeta_reflected_data(MixedParams),
                                 &native, sizeof(native), output.data(), output.size()));
    CHECK(packed_float(output.data(), 0) == 2.5f);
    CHECK(packed_float(output.data(), 8) == 3.5f);
    CHECK(packed_float(output.data(), 12) == 4.5f);
    CHECK(packed_float(output.data(), 16) == 5.5f);
    CHECK(packed_float(output.data(), 20) == 6.5f);
    CHECK(packed_float(output.data(), 24) == 7.5f);
    CHECK(packed_float(output.data(), 28) == 7.75f);
    CHECK(packed_float(output.data(), 32) == 8.5f);
    CHECK(packed_float(output.data(), 44) == 11.5f);
    for (std::size_t row = 0; row < 4; ++row)
        for (std::size_t column = 0; column < 4; ++column)
            CHECK(packed_float(output.data(), 48 + row * 16 + column * 4) ==
                  native.transform[row * 4 + column]);
    for (std::size_t byte = 4; byte < 8; ++byte) CHECK(output[byte] == 0);
    for (std::size_t i = plan.block.size; i < output.size(); ++i) CHECK(output[i] == kUntouched);

    // Slang's M * color becomes color * physicalColumnMatrix. A nonsymmetric
    // matrix checks that this preserves meaning, beyond checking layout tags.
    const float color[4] = {0.125f, 0.25f, 0.5f, 1.0f};
    float physical_matrix[4][4]{};
    for (std::size_t row = 0; row < 4; ++row)
        for (std::size_t column = 0; column < 4; ++column)
            physical_matrix[row][column] = packed_float(output.data(), 48 + column * 16 + row * 4);
    for (std::size_t component = 0; component < 4; ++component)
    {
        float canonical = 0;
        float generated_glsl = 0;
        for (std::size_t k = 0; k < 4; ++k)
        {
            canonical += native.transform[component * 4 + k] * color[k];
            generated_glsl += color[k] * physical_matrix[k][component];
        }
        CHECK(std::fabs(canonical - generated_glsl) < 0.00001f);
    }
}

void check_atomic_failures()
{
    const auto schema = mixed_schema();
    const auto plan = mixed_plan(schema);
    MixedParams native;
    std::array<unsigned char, kBufferSize> output;
    output.fill(kUntouched);
    const auto untouched = output;
    const auto reject = [&](const model::Schema& candidate_schema, const model::BindingPlan& candidate_plan)
    {
        CHECK(!model::pack_parameters(candidate_schema, candidate_plan, *cmeta_reflected_data(MixedParams),
                                      &native, sizeof(native), output.data(), output.size()));
        CHECK(output == untouched);
    };
    auto changed = plan;
    changed.block.fields[5].matrix_stride = 8;
    reject(schema, changed);
    changed = plan;
    changed.block.fields[5].matrix_stride = 20;
    reject(schema, changed);
    changed = plan;
    changed.block.fields[5].matrix_stride = (std::numeric_limits<std::uint32_t>::max)();
    reject(schema, changed);
    changed = plan;
    changed.block.fields[5].offset = (std::numeric_limits<std::uint32_t>::max)();
    reject(schema, changed);
    changed = plan;
    changed.block.fields[1].offset = 0;
    reject(schema, changed);
    changed = plan;
    changed.block.fields[1].offset = 4;
    reject(schema, changed);
    changed = plan;
    changed.block.fields[2].offset = 4;
    reject(schema, changed);
    changed = plan;
    changed.block.fields[5].matrix_major = model::MatrixMajor::Row;
    reject(schema, changed);
    changed = plan;
    changed.block.fields[5].matrix_transposed = false;
    reject(schema, changed);
    changed = plan;
    changed.block.fields[5].offset = 64;
    changed.block.size = 128;
    reject(schema, changed);
    changed = plan;
    changed.block.size = 128;
    reject(schema, changed);
    changed = plan;
    changed.block.fields[1].id = changed.block.fields[0].id;
    reject(schema, changed);
    changed = plan;
    changed.block.fields[0].matrix_major = model::MatrixMajor::Row;
    reject(schema, changed);
    changed = plan;
    changed.block.size = static_cast<std::uint32_t>(model::kMaxBlockBytes + 4);
    reject(schema, changed);
    changed = plan;
    changed.block.size = 148;
    reject(schema, changed);
    changed = plan;
    changed.asset_abi += 1;
    reject(schema, changed);
    changed = plan;
    changed.texture.image_set = changed.block.set;
    reject(schema, changed);
    changed = plan;
    changed.target = model::Target::OpenGL410;
    reject(schema, changed);
    auto changed_schema = schema;
    changed_schema.fields[0].type = static_cast<model::ValueType>(255);
    reject(changed_schema, plan);
    changed_schema = schema;
    changed_schema.field_count = model::kMaxFields + 1;
    reject(changed_schema, plan);
    changed_schema = schema;
    changed_schema.fields[0].id = "test.shader.unknown";
    reject(changed_schema, plan);
    CHECK(model::pack_parameters(schema, plan, *cmeta_reflected_data(MixedParams),
                                 &native, sizeof(native), output.data(), plan.block.size - 1).status ==
          model::Status::BufferTooSmall);
    CHECK(output == untouched);
    CHECK(!model::pack_parameters(schema, plan, *cmeta_reflected_data(MixedParams),
                                  &native, sizeof(native) - 1, output.data(), output.size()));
    CHECK(output == untouched);
    native.transform[15] = std::numeric_limits<float>::quiet_NaN();
    CHECK(model::pack_parameters(schema, plan, *cmeta_reflected_data(MixedParams),
                                 &native, sizeof(native), output.data(), output.size()).status ==
          model::Status::InvalidArgument);
    CHECK(output == untouched);

    auto other_native = *cmeta_reflected_data(MixedParams);
    other_native.stable_id = "test.shader.other";
    CHECK(model::pack_parameters(schema, plan, other_native, &native, sizeof(native),
                                 output.data(), output.size()).status == model::Status::TypeMismatch);
    CHECK(output == untouched);
    auto shape = *static_cast<const cmeta_data_reflection_shape*>(other_native.shape);
    std::array<cmeta_data_field_desc, 6> host_fields{};
    std::copy_n(shape.structure.fields, host_fields.size(), host_fields.begin());
    host_fields[0].value = &cmeta_data_uint32;
    shape.structure.fields = host_fields.data();
    other_native = *cmeta_reflected_data(MixedParams);
    other_native.shape = &shape;
    CHECK(model::pack_parameters(schema, plan, other_native, &native, sizeof(native),
                                 output.data(), output.size()).status == model::Status::TypeMismatch);
    CHECK(output == untouched);
}

void check_schema_parser()
{
    const std::string valid = R"({"id":"test.scalar","cpp_name":"ScalarParams","fields":[{"name":"gain","id":"test.gain","type":"float","default":[1]}]})";
    model::Schema schema;
    CHECK(model::parse_schema_json(valid, schema));
    CHECK(schema.field_count == 1 && schema.fields[0].defaults[0] == 1.0f);
    auto scalar_plan = mixed_plan(mixed_schema());
    scalar_plan.block.field_count = 1;
    scalar_plan.block.fields[0].id = schema.fields[0].id;
    scalar_plan.block.size = 16;
    ScalarParams scalar;
    std::array<unsigned char, 16> scalar_output;
    scalar_output.fill(kUntouched);
    CHECK(model::pack_parameters(schema, scalar_plan, *cmeta_reflected_data(ScalarParams),
                                 &scalar, sizeof(scalar), scalar_output.data(), scalar_output.size()));
    CHECK(packed_float(scalar_output.data(), 0) == scalar.gain);
    for (std::size_t byte = sizeof(float); byte < scalar_output.size(); ++byte) CHECK(scalar_output[byte] == 0);
    const auto original_id = schema.id;
    const auto reject = [&](const std::string& json)
    {
        const auto result = model::parse_schema_json(json, schema);
        CHECK(!result);
        CHECK(result.field_id.empty());
        CHECK(schema.id == original_id);
    };
    reject(replace_once(valid, "\"float\"", "\"bool\""));
    reject(replace_once(valid, "\"float\"", "\"int\""));
    reject(replace_once(valid, "\"float\"", "\"float[2]\""));
    reject(replace_once(valid, "\"float\"", "\"float4\""));
    reject(replace_once(valid, "[1]", "1"));
    reject(replace_once(valid, "[1]", "[]"));
    reject(replace_once(valid, "[1]", "[1,2]"));
    reject(replace_once(valid, "[1]", "[true]"));
    reject(replace_once(valid, "[1]", "[1e100]"));
    reject(replace_once(valid, "\"gain\"", "\"class\""));
    reject(replace_once(valid, "\"gain\"", "\"uniform\""));
    reject(replace_once(valid, "\"gain\"", "\"NULL\""));
    reject(replace_once(valid, "\"ScalarParams\"", "\"Namespace::Params\""));
    reject(replace_once(valid, "\"ScalarParams\"", "\"std\""));
    reject(replace_once(valid, "\"ScalarParams\"", "\"cmeta_data_desc\""));
    reject(replace_once(valid, "\"test.gain\"", "\"invalid id\""));
    reject(replace_once(valid, "\"default\":[1]", "\"default\":[1],\"offset\":0"));
    reject(replace_once(valid, "\"id\":\"test.scalar\"", "\"id\":\"duplicate\",\"id\":\"test.scalar\""));
    reject(std::string(40, '[') + "0" + std::string(40, ']'));
    reject(std::string(model::kMaxManifestBytes + 1, ' '));
    reject("{");
    CHECK(model::parse_schema_json(replace_once(valid, "\"ScalarParams\"", "\"gcanvas\""), schema));
}

void check_fingerprints()
{
    const auto schema = mixed_schema();
    const auto plan = mixed_plan(schema);
    std::uint64_t semantic = 0;
    std::uint64_t layout = 0;
    CHECK(model::schema_fingerprint(schema, semantic));
    CHECK(model::binding_fingerprint(schema, plan, layout));
    CHECK(semantic != 0 && layout != 0 && semantic != layout);
    auto renamed = schema;
    renamed.cpp_name = "OtherNativeName";
    renamed.fields[5].name = "nativeMatrix";
    std::uint64_t actual = 0;
    CHECK(model::schema_fingerprint(renamed, actual));
    CHECK(actual == semantic);
    CHECK(model::binding_fingerprint(renamed, plan, actual));
    CHECK(actual == layout);
    auto reordered = plan;
    std::swap(reordered.block.fields[0], reordered.block.fields[5]);
    CHECK(model::binding_fingerprint(schema, reordered, actual));
    CHECK(actual == layout);
    auto changed = plan;
    changed.block.name = "OtherMaterialParameters";
    CHECK(model::binding_fingerprint(schema, changed, actual));
    CHECK(actual != layout);
    changed = plan;
    changed.target = model::Target::OpenGL410;
    changed.block.set = 0;
    changed.texture.image_set = 0;
    changed.texture.sampler_set = 0;
    changed.texture.sampler_binding = 0;
    changed.texture.combined_name = "gcanvasSourceImage";
    CHECK(model::binding_fingerprint(schema, changed, actual));
    CHECK(actual != layout);
    changed = plan;
    changed.entry = "anotherEntry";
    actual = layout;
    CHECK(!model::binding_fingerprint(schema, changed, actual));
    CHECK(actual == layout);
    changed = plan;
    changed.texture.image_binding = 3;
    CHECK(!model::binding_fingerprint(schema, changed, actual));
    CHECK(actual == layout);
    changed = plan;
    changed.block.fields[5].offset = 64;
    changed.block.size = 128;
    CHECK(!model::binding_fingerprint(schema, changed, actual));
    CHECK(actual == layout);
    std::cout << "ShaderModel semantic=" << std::hex << semantic << " binding=" << layout << std::dec << '\n';
}

void check_generated_asset()
{
    const auto* local = gcanvas::generated::ColorMatrixParams_data();
    const auto* other = shader_schema_from_other_tu();
    CHECK(local != other);
    CHECK(cmeta_data_desc_equal(local, other));
    CHECK(&model::Float4x4_cmeta_data != shader_matrix_from_other_tu());
    CHECK(cmeta_data_desc_equal(&model::Float4x4_cmeta_data, shader_matrix_from_other_tu()));
    gcanvas::generated::ColorMatrixParams native;
    for (std::size_t i = 0; i < 16; ++i)
    {
        CHECK(native.matrix[i] == (i % 5 == 0 ? 1.0f : 0.0f));
        native.matrix[i] = static_cast<float>(i + 1);
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
        CHECK(native.bias[i] == 0.0f);
        native.bias[i] = 0.25f * static_cast<float>(i + 1);
    }
    const std::string json = gcanvas::shader::Json::parse(model::embedded::color_matrix_manifest).dump(2);
    model::AssetModel asset;
    const auto parsed = model::parse_manifest_json(json, asset);
    if (!parsed) check(false, "%s", (std::string(parsed.message)).c_str());
    CHECK(asset.target_count == 3 && asset.schema.field_count == 2);
    CHECK(asset.schema.id == local->stable_id);
    std::array<std::uint64_t, 3> layouts{};
    for (std::size_t i = 0; i < asset.target_count; ++i)
    {
        const auto& plan = asset.targets[i];
        CHECK(model::binding_fingerprint(asset.schema, plan, layouts[i]));
        CHECK(plan.block.field_count == 2);
        CHECK(plan.block.fields[0].matrix_major == model::MatrixMajor::Column);
        CHECK(plan.block.fields[0].matrix_transposed);
        std::array<unsigned char, kBufferSize> output;
        output.fill(kUntouched);
        CHECK(model::pack_parameters(asset.schema, plan, *local, &native, sizeof(native),
                                     output.data(), output.size()));
        const auto& matrix = plan.block.fields[0];
        for (std::size_t row = 0; row < 4; ++row)
            for (std::size_t column = 0; column < 4; ++column)
                CHECK(packed_float(output.data(), matrix.offset + row * matrix.matrix_stride + column * 4) ==
                      native.matrix[row * 4 + column]);
        const auto& bias = plan.block.fields[1];
        for (std::size_t component = 0; component < 4; ++component)
            CHECK(packed_float(output.data(), bias.offset + component * 4) == native.bias[component]);
        if (plan.target == model::Target::Vulkan)
            CHECK(plan.texture.combined_name.empty());
        else
            CHECK(!plan.texture.combined_name.empty() && plan.texture.image_set == 0 &&
                  plan.texture.sampler_set == 0 && plan.texture.texture_unit == 0);
    }
    CHECK(layouts[0] != layouts[1] && layouts[0] != layouts[2] && layouts[1] != layouts[2]);
    const auto old_id = asset.schema.id;
    auto corrupted = replace_once(json, "\"matrix_transposed\": true", "\"matrix_transposed\": false");
    CHECK(!model::parse_manifest_json(corrupted, asset));
    CHECK(asset.schema.id == old_id);
    const auto hex = [](std::uint64_t value)
    {
        std::ostringstream text;
        text << std::hex << std::setw(16) << std::setfill('0') << value;
        return text.str();
    };
    for (const bool change_image : {false, true})
    {
        auto changed = asset.targets[0];
        auto& resource = change_image ? changed.texture.image_id : changed.texture.sampler_id;
        const auto old_resource = resource;
        resource += ".different";
        std::uint64_t changed_fingerprint = 0;
        CHECK(model::binding_fingerprint(asset.schema, changed, changed_fingerprint));
        auto differing = replace_once(json, "\"layout_fingerprint\": \"" + hex(layouts[0]) + "\"",
            "\"layout_fingerprint\": \"" + hex(changed_fingerprint) + "\"");
        const std::string resource_key = change_image ? "image_id" : "sampler_id";
        differing = replace_once(differing, "\"" + resource_key + "\": \"" + old_resource + "\"",
            "\"" + resource_key + "\": \"" + resource + "\"");
        const auto result = model::parse_manifest_json(differing, asset);
        CHECK(!result);
        CHECK(std::string_view(result.message) == "targets disagree on semantic image or sampler identity");
        CHECK(asset.schema.id == old_id);
    }
}

void check_generated_layer_filter()
{
    const std::string json = model::embedded::gaussian5_manifest;
    model::AssetModel asset;
    const auto parsed = model::parse_manifest_json(json, asset);
    if (!parsed) check(false, "%s", (std::string(parsed.message)).c_str());
    CHECK(asset.target_count == 3 && asset.schema.field_count == 1);
    const auto* descriptor = gcanvas::generated::Gaussian5Params_data();
    CHECK(asset.schema.id == descriptor->stable_id);
    for (std::size_t i = 0; i < asset.target_count; ++i)
    {
        const auto& plan = asset.targets[i];
        CHECK(plan.profile == model::kPortableLayerFilterProfile);
        CHECK(plan.block.size == 16 && plan.block.fields[0].offset == 0);
        CHECK(asset.schema.fields[0].type == model::ValueType::Float2);
        std::uint64_t associated = 0, ordinary = 0;
        CHECK(model::binding_fingerprint(asset.schema, plan, associated));
        auto changed = plan;
        changed.profile = model::kPortableFragmentProfile;
        CHECK(model::binding_fingerprint(asset.schema, changed, ordinary));
        CHECK(associated != ordinary);
        for (const bool horizontal : {true, false})
        {
            gcanvas::generated::Gaussian5Params params{};
            params.texel_step[0] = horizontal ? 1.0f / 64.0f : 0.0f;
            params.texel_step[1] = horizontal ? 0.0f : 1.0f / 32.0f;
            std::array<unsigned char, kBufferSize> output;
            output.fill(kUntouched);
            CHECK(model::pack_parameters(asset.schema, plan, *descriptor, &params, sizeof(params),
                                         output.data(), output.size()));
            CHECK(packed_float(output.data(), 0) == params.texel_step[0]);
            CHECK(packed_float(output.data(), 4) == params.texel_step[1]);
            for (std::size_t b = 8; b < 16; ++b) CHECK(output[b] == 0);
            CHECK(output[16] == kUntouched);
        }
    }
    auto relabeled = gcanvas::shader::Json::parse(json);
    relabeled["profile"] = model::kPortableFragmentProfile;
    CHECK(!model::parse_manifest_json(relabeled.dump(), asset));
    CHECK(asset.targets[0].profile == model::kPortableLayerFilterProfile);
}

void check_variable_gaussian()
{
    using namespace gcanvas::detail;
    Gaussian17Weights weights{};
    CHECK(make_gaussian17_weights(0, 1.0, weights));
    CHECK(weights[0] == 1.0f);
    for (std::size_t i = 1; i < weights.size(); ++i) CHECK(weights[i] == 0.0f);
    CHECK(make_gaussian17_weights(2, 1.0, weights));
    CHECK(std::abs(weights[0] - 0.4026199469f) < 1e-7f);
    CHECK(std::abs(weights[1] - 0.2442013420f) < 1e-7f);
    CHECK(std::abs(weights[2] - 0.0544886845f) < 1e-7f);
    for (std::size_t i = 3; i < weights.size(); ++i) CHECK(weights[i] == 0.0f);
    const auto narrow = weights;
    CHECK(make_gaussian17_weights(2, 2.0, weights));
    CHECK(weights[0] < narrow[0] && weights[2] > narrow[2]);

    for (const double sigma : {0.25, 1.0, 2.0, 8.0})
    {
        for (int radius = 0; radius <= kGaussian17MaxRadius; ++radius)
        {
            CHECK(make_gaussian17_weights(radius, sigma, weights));
            double sum = weights[0];
            for (std::size_t i = 1; i < weights.size(); ++i)
            {
                CHECK(weights[i] >= 0.0f && weights[i] <= weights[i-1]);
                if (i > static_cast<std::size_t>(radius)) CHECK(weights[i] == 0.0f);
                sum += 2.0 * weights[i];
            }
            CHECK(std::abs(sum - 1.0) < 1e-6);
        }
    }
    CHECK(make_gaussian17_weights(8, 2.5, weights));
    const auto prior = weights;
    CHECK(!make_gaussian17_weights(-1, 1.0, weights));
    CHECK(!make_gaussian17_weights(9, 1.0, weights));
    CHECK(!make_gaussian17_weights(2, 0.0, weights));
    CHECK(!make_gaussian17_weights(2, 0.249, weights));
    CHECK(!make_gaussian17_weights(2, 8.001, weights));
    CHECK(!make_gaussian17_weights(2, std::numeric_limits<double>::infinity(), weights));
    CHECK(!make_gaussian17_weights(2, std::numeric_limits<double>::quiet_NaN(), weights));
    CHECK(weights == prior);

    const std::string json = model::embedded::gaussian17_manifest;
    model::AssetModel asset;
    const auto parsed = model::parse_manifest_json(json, asset);
    if (!parsed) check(false, "%s", (std::string(parsed.message)).c_str());
    CHECK(asset.target_count == 3 && asset.schema.field_count == 4);
    const auto* descriptor = gcanvas::generated::Gaussian17Params_data();
    CHECK(asset.schema.id == descriptor->stable_id);
    const gcanvas::generated::Gaussian17Params defaults{};
    CHECK(asset.schema.fields[1].defaults[0] == 1.0f);
    CHECK(defaults.center_weight == 1.0f);
    CHECK(defaults.texel_step[0] == 0.0f && defaults.texel_step[1] == 0.0f);
    for (std::size_t i = 0; i < 4; ++i)
        CHECK(defaults.weights_1_4[i] == 0.0f && defaults.weights_5_8[i] == 0.0f);
    const std::array<std::uint32_t, 4> offsets{0, 8, 16, 32};
    const std::array<model::ValueType, 4> types{model::ValueType::Float2,
        model::ValueType::Float, model::ValueType::Float4, model::ValueType::Float4};
    for (std::size_t i = 0; i < asset.target_count; ++i)
    {
        const auto& plan = asset.targets[i];
        CHECK(plan.profile == model::kPortableLayerFilterProfile);
        CHECK(plan.block.size == 48 && plan.block.field_count == 4);
        for (std::size_t f = 0; f < offsets.size(); ++f)
        {
            CHECK(plan.block.fields[f].offset == offsets[f]);
            CHECK(asset.schema.fields[f].type == types[f]);
        }
        for (const bool horizontal : {true, false})
        {
            gcanvas::generated::Gaussian17Params params{};
            params.texel_step[0] = horizontal ? 1.0f / 64.0f : 0.0f;
            params.texel_step[1] = horizontal ? 0.0f : 1.0f / 32.0f;
            params.center_weight = weights[0];
            for (std::size_t w = 0; w < 4; ++w)
            {
                params.weights_1_4[w] = weights[w + 1];
                params.weights_5_8[w] = weights[w + 5];
            }
            std::array<unsigned char, kBufferSize> output;
            output.fill(kUntouched);
            CHECK(model::pack_parameters(asset.schema, plan, *descriptor, &params, sizeof(params),
                                         output.data(), output.size()));
            CHECK(packed_float(output.data(), 0) == params.texel_step[0]);
            CHECK(packed_float(output.data(), 4) == params.texel_step[1]);
            CHECK(packed_float(output.data(), 8) == weights[0]);
            for (std::size_t b = 12; b < 16; ++b) CHECK(output[b] == 0);
            for (std::size_t w = 0; w < 8; ++w)
                CHECK(packed_float(output.data(), 16 + 4*w) == weights[w+1]);
            CHECK(output[48] == kUntouched);
        }
    }
}

} // namespace

suite("gcanvas shader model") {
    it("validates shader model metadata") {

        check_schema_parser();
        check_packing_and_padding();
        check_atomic_failures();
        check_fingerprints();
        check_generated_asset();
        check_generated_layer_filter();
        check_variable_gaussian();
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
        check_shader_runtime();
#endif
    }
}
