#include <gcanvas/shader_model.hpp>

#include <cmeta/manifest.h>
#include "shader_json.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <set>

namespace gcanvas::shader
{
namespace
{

constexpr std::size_t kScalarBytes = sizeof(float);
constexpr std::size_t kMatrixWidth = 4;
constexpr std::size_t kUniformBlockAlignment = 16;
constexpr std::uint32_t kFingerprintProjection = 1;
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "portable-fragment-v1 requires IEEE 754 binary32");

Result fail(Status status, const char* message, std::string_view field = {}) noexcept
{
    return {status, message, field};
}

bool ascii_alpha(char c) noexcept
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
}

bool identifier(std::string_view value) noexcept
{
    if (value.empty() || value.size() > kMaxIdentifierBytes ||
        !(ascii_alpha(value.front()) || value.front() == '_'))
        return false;
    if (value.find("__") != std::string_view::npos ||
        (value.size() > 1 && value.front() == '_' && value[1] >= 'A' && value[1] <= 'Z'))
        return false;
    for (char c : value)
        if (!(ascii_alpha(c) || (c >= '0' && c <= '9') || c == '_'))
            return false;
    constexpr std::string_view keywords[] = {
        "alignas", "alignof", "and", "and_eq", "asm", "auto", "bitand", "bitor",
        "bool", "break", "case", "catch", "char", "char16_t", "char32_t", "class",
        "compl", "const", "constexpr", "const_cast", "continue", "decltype",
        "default", "delete", "do", "double", "dynamic_cast", "else", "enum",
        "explicit", "export", "extern", "false", "float", "for", "friend", "goto",
        "if", "inline", "int", "long", "mutable", "namespace", "new", "noexcept",
        "not", "not_eq", "nullptr", "operator", "or", "or_eq", "private",
        "protected", "public", "register", "reinterpret_cast", "return", "short",
        "signed", "sizeof", "static", "static_assert", "static_cast", "struct",
        "switch", "template", "this", "thread_local", "throw", "true", "try",
        "typedef", "typeid", "typename", "union", "unsigned", "using", "virtual",
        "void", "volatile", "wchar_t", "while", "xor", "xor_eq",
        "cbuffer", "tbuffer", "groupshared", "globallycoherent", "in", "out", "inout",
        "uniform", "varying", "shared", "row_major", "column_major", "precise", "linear",
        "centroid", "noperspective", "nointerpolation", "sample", "interface", "extension",
        "implementing", "associatedtype", "typealias", "module", "import", "let", "var", "func",
        "NULL", "INT32_MIN", "INT32_MAX", "UINT32_MAX", "INT64_MIN", "INT64_MAX", "UINT64_MAX", "SIZE_MAX"};
    return std::find(std::begin(keywords), std::end(keywords), value) == std::end(keywords);
}

bool stable_id(std::string_view value) noexcept
{
    if (value.empty() || value.size() > kMaxIdentifierBytes)
        return false;
    for (char c : value)
        if (!(ascii_alpha(c) || (c >= '0' && c <= '9') || c == '_' ||
              c == '.' || c == '-' || c == ':' || c == '/'))
            return false;
    return true;
}

const FieldLayout* find_layout(const BlockLayout& block, std::string_view id) noexcept
{
    for (std::size_t i = 0; i < block.field_count; ++i)
        if (block.fields[i].id == id)
            return &block.fields[i];
    return nullptr;
}

std::size_t field_extent(const Field& field, const FieldLayout& layout) noexcept
{
    if (field.type == ValueType::Float4x4)
        return (kMatrixWidth - 1) * static_cast<std::size_t>(layout.matrix_stride) +
               kMatrixWidth * kScalarBytes;
    return component_count(field.type) * kScalarBytes;
}

std::size_t field_alignment(ValueType type) noexcept
{
    if (type == ValueType::Float) return kScalarBytes;
    if (type == ValueType::Float2) return 2 * kScalarBytes;
    return kUniformBlockAlignment;
}

std::size_t scalar_offset(const Field& field, const FieldLayout& layout,
                          std::size_t scalar) noexcept
{
    if (field.type != ValueType::Float4x4)
        return layout.offset + scalar * kScalarBytes;
    std::size_t row = scalar / kMatrixWidth;
    std::size_t column = scalar % kMatrixWidth;
    if (layout.matrix_transposed)
        std::swap(row, column);
    const std::size_t major = layout.matrix_major == MatrixMajor::Row ? row : column;
    const std::size_t minor = layout.matrix_major == MatrixMajor::Row ? column : row;
    return layout.offset + major * layout.matrix_stride + minor * kScalarBytes;
}

void append_schema(cmeta_abi_fingerprint_builder& hash, const Schema& schema) noexcept
{
    cmeta_abi_fingerprint_string(&hash, "gcanvas.shader.semantic");
    cmeta_abi_fingerprint_u64(&hash, kFingerprintProjection);
    cmeta_abi_fingerprint_string(&hash, schema.id.c_str());
    cmeta_abi_fingerprint_u64(&hash, schema.field_count);
    for (std::size_t i = 0; i < schema.field_count; ++i)
    {
        const auto& field = schema.fields[i];
        cmeta_abi_fingerprint_string(&hash, field.id.c_str());
        cmeta_abi_fingerprint_u64(&hash, static_cast<std::uint64_t>(field.type));
        cmeta_abi_fingerprint_identity(&hash, value_descriptor(field.type)->storage_type->identity);
    }
}

bool exact_keys(const Json& object, std::initializer_list<const char*> keys)
{
    if (!object.is_object() || object.size() != keys.size())
        return false;
    for (const char* key : keys)
        if (!object.contains(key))
            return false;
    return true;
}

bool read_string(const Json& object, const char* key, std::string& output)
{
    const auto it = object.find(key);
    if (!it || !it->is_string())
        return false;
    output = it->get<std::string>();
    return output.size() <= kMaxIdentifierBytes;
}

bool read_u32(const Json& object, const char* key, std::uint32_t& output)
{
    const auto it = object.find(key);
    if (!it || !it->is_number_integer())
        return false;
    if (it->is_number_unsigned())
    {
        const auto value = it->get<std::uint64_t>();
        if (value > std::numeric_limits<std::uint32_t>::max())
            return false;
        output = static_cast<std::uint32_t>(value);
        return true;
    }
    const auto value = it->get<std::int64_t>();
    if (value < 0 || static_cast<std::uint64_t>(value) >
                         std::numeric_limits<std::uint32_t>::max())
        return false;
    output = static_cast<std::uint32_t>(value);
    return true;
}

bool parse_value_type(const std::string& text, ValueType& type) noexcept
{
    constexpr ValueType types[] = {ValueType::Float, ValueType::Float2, ValueType::Float3,
                                   ValueType::Float4, ValueType::Float4x4};
    for (auto candidate : types)
        if (text == value_type_name(candidate))
        {
            type = candidate;
            return true;
        }
    return false;
}

Result read_schema(const Json& json, Schema& schema)
{
    if (!exact_keys(json, {"id", "cpp_name", "fields"}) ||
        !read_string(json, "id", schema.id) ||
        !read_string(json, "cpp_name", schema.cpp_name) || !json.at("fields").is_array())
        return fail(Status::InvalidSchema, "schema requires exactly id, cpp_name and fields");
    const auto& fields = json.at("fields");
    if (fields.empty() || fields.size() > kMaxFields)
        return fail(Status::InvalidSchema, "portable-fragment-v1 requires 1 through 16 fields");
    schema.field_count = fields.size();
    for (std::size_t i = 0; i < fields.size(); ++i)
    {
        const auto& item = fields[i];
        auto& field = schema.fields[i];
        std::string type;
        if (!exact_keys(item, {"name", "id", "type", "default"}) ||
            !read_string(item, "name", field.name) || !read_string(item, "id", field.id) ||
            !read_string(item, "type", type))
            return fail(Status::InvalidSchema, "field requires exactly name, id, type and default");
        if (!parse_value_type(type, field.type))
            return fail(Status::UnsupportedType,
                        "portable-fragment-v1 admits only float, float2, float3, float4 and float4x4");
        const auto& values = item.at("default");
        if (!values.is_array() || values.size() != component_count(field.type))
            return fail(Status::InvalidSchema, "field default must contain the exact scalar count");
        for (std::size_t scalar = 0; scalar < values.size(); ++scalar)
        {
            if (!values[scalar].is_number())
                return fail(Status::InvalidSchema, "field defaults must be finite binary32 numbers");
            field.defaults[scalar] = values[scalar].get<float>();
        }
    }
    Result result = validate_schema(schema);
    // A parser's temporary model does not outlive an error result.
    result.field_id = {};
    return result;
}

Result read_plan(const Json& json, std::uint32_t abi, const std::string& profile,
                 BindingPlan& plan)
{
    if (!exact_keys(json, {"target", "entry", "block", "texture"}) &&
        !exact_keys(json, {"target", "entry", "block", "texture", "layout_fingerprint"}))
        return fail(Status::InvalidBindingPlan, "target requires target, entry, block and texture; only layout_fingerprint is optional");
    plan.asset_abi = abi;
    plan.profile = profile;
    std::string target;
    if (!read_string(json, "target", target) || !read_string(json, "entry", plan.entry))
        return fail(Status::InvalidBindingPlan, "target and entry must be bounded strings");
    if (target == "vulkan") plan.target = Target::Vulkan;
    else if (target == "glsl410") plan.target = Target::OpenGL410;
    else if (target == "essl300") plan.target = Target::OpenGLES300;
    else return fail(Status::UnsupportedProfile, "unsupported target; expected vulkan, glsl410 or essl300");
    const auto& block = json.at("block");
    if (!exact_keys(block, {"name", "size", "set", "binding", "fields"}) ||
        !read_string(block, "name", plan.block.name) ||
        !read_u32(block, "size", plan.block.size) || !read_u32(block, "set", plan.block.set) ||
        !read_u32(block, "binding", plan.block.binding) || !block.at("fields").is_array())
        return fail(Status::InvalidBindingPlan, "invalid material block metadata");
    const auto& fields = block.at("fields");
    if (fields.empty() || fields.size() > kMaxFields)
        return fail(Status::InvalidBindingPlan, "material block requires 1 through 16 fields");
    plan.block.field_count = fields.size();
    for (std::size_t i = 0; i < fields.size(); ++i)
    {
        const auto& item = fields[i];
        auto& field = plan.block.fields[i];
        std::string major;
        if (!exact_keys(item, {"id", "offset", "matrix_stride", "matrix_major", "matrix_transposed"}) ||
            !read_string(item, "id", field.id) || !read_u32(item, "offset", field.offset) ||
            !read_u32(item, "matrix_stride", field.matrix_stride) ||
            !read_string(item, "matrix_major", major) || !item.at("matrix_transposed").is_boolean())
            return fail(Status::InvalidBindingPlan, "invalid field packing metadata");
        field.matrix_transposed = item.at("matrix_transposed").get<bool>();
        if (major == "none") field.matrix_major = MatrixMajor::None;
        else if (major == "row") field.matrix_major = MatrixMajor::Row;
        else if (major == "column") field.matrix_major = MatrixMajor::Column;
        else return fail(Status::InvalidBindingPlan, "matrix_major must be none, row or column");
    }
    const auto& texture = json.at("texture");
    auto& binding = plan.texture;
    if (!exact_keys(texture, {"image_id", "sampler_id", "image_name", "sampler_name", "combined_name",
                              "image_set", "image_binding", "sampler_set", "sampler_binding", "texture_unit"}) ||
        !read_string(texture, "image_id", binding.image_id) ||
        !read_string(texture, "sampler_id", binding.sampler_id) ||
        !read_string(texture, "image_name", binding.image_name) ||
        !read_string(texture, "sampler_name", binding.sampler_name) ||
        !read_string(texture, "combined_name", binding.combined_name) ||
        !read_u32(texture, "image_set", binding.image_set) ||
        !read_u32(texture, "image_binding", binding.image_binding) ||
        !read_u32(texture, "sampler_set", binding.sampler_set) ||
        !read_u32(texture, "sampler_binding", binding.sampler_binding) ||
        !read_u32(texture, "texture_unit", binding.texture_unit))
        return fail(Status::InvalidBindingPlan, "invalid sampled image/sampler mapping");
    return {};
}

bool fingerprint_matches(const Json& object, const char* key, std::uint64_t expected)
{
    const auto found = object.find(key);
    if (!found) return true;
    if (!found->is_string()) return false;
    const auto text = found->get<std::string>();
    constexpr std::size_t kFingerprintDigits = 16;
    if (text.size() != kFingerprintDigits) return false;
    std::uint64_t actual = 0;
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), actual, 16);
    return parsed.ec == std::errc{} && parsed.ptr == text.data() + text.size() && actual == expected;
}

} // namespace

std::size_t component_count(ValueType type) noexcept
{
    switch (type)
    {
    case ValueType::Float: return 1;
    case ValueType::Float2: return 2;
    case ValueType::Float3: return 3;
    case ValueType::Float4: return 4;
    case ValueType::Float4x4: return 16;
    }
    return 0;
}

const char* value_type_name(ValueType type) noexcept
{
    switch (type)
    {
    case ValueType::Float: return "float";
    case ValueType::Float2: return "float2";
    case ValueType::Float3: return "float3";
    case ValueType::Float4: return "float4";
    case ValueType::Float4x4: return "float4x4";
    }
    return nullptr;
}

const cmeta_data_desc* value_descriptor(ValueType type) noexcept
{
    switch (type)
    {
    case ValueType::Float: return &cmeta_data_float;
    case ValueType::Float2: return &Float2_cmeta_data;
    case ValueType::Float3: return &Float3_cmeta_data;
    case ValueType::Float4: return &Float4_cmeta_data;
    case ValueType::Float4x4: return &Float4x4_cmeta_data;
    }
    return nullptr;
}

const char* target_name(Target target) noexcept
{
    switch (target)
    {
    case Target::Vulkan: return "vulkan";
    case Target::OpenGL410: return "glsl410";
    case Target::OpenGLES300: return "essl300";
    }
    return nullptr;
}

Result validate_schema(const Schema& schema) noexcept
{
    if (!stable_id(schema.id) || !identifier(schema.cpp_name) || schema.cpp_name == "std" ||
        schema.cpp_name.compare(0, 6, "cmeta_") == 0 || schema.cpp_name.compare(0, 6, "CMETA_") == 0)
        return fail(Status::InvalidSchema, "invalid schema stable id or C++ type name");
    if (schema.field_count == 0 || schema.field_count > kMaxFields)
        return fail(Status::InvalidSchema, "portable-fragment-v1 requires 1 through 16 fields");
    for (std::size_t i = 0; i < schema.field_count; ++i)
    {
        const auto& field = schema.fields[i];
        if (!identifier(field.name) || !stable_id(field.id))
            return fail(Status::InvalidSchema, "invalid field name or stable id", field.id);
        if (!component_count(field.type))
            return fail(Status::UnsupportedType, "unsupported portable-fragment-v1 value type", field.id);
        for (std::size_t j = 0; j < i; ++j)
            if (schema.fields[j].id == field.id || schema.fields[j].name == field.name)
                return fail(Status::InvalidSchema, "duplicate field name or stable id", field.id);
        for (std::size_t scalar = 0; scalar < component_count(field.type); ++scalar)
            if (!std::isfinite(field.defaults[scalar]))
                return fail(Status::InvalidSchema, "field default is not finite binary32", field.id);
    }
    return {};
}

Result validate_binding_plan(const Schema& schema, const BindingPlan& plan) noexcept
{
    if (auto result = validate_schema(schema); !result) return result;
    if (plan.asset_abi != kAssetAbi || !supported_fragment_profile(plan.profile) || !target_name(plan.target))
        return fail(Status::UnsupportedProfile, "unsupported shader asset ABI, profile or target");
    if (plan.entry != "main" || !identifier(plan.block.name) ||
        plan.block.size == 0 || plan.block.size > kMaxBlockBytes ||
        plan.block.size % kUniformBlockAlignment != 0 || plan.block.field_count != schema.field_count)
        return fail(Status::InvalidBindingPlan, "invalid entry, material block extent or field count");
    const auto& texture = plan.texture;
    if (!stable_id(texture.image_id) || !stable_id(texture.sampler_id) ||
        texture.image_id == texture.sampler_id || !identifier(texture.image_name) ||
        !identifier(texture.sampler_name) || texture.texture_unit != 0)
        return fail(Status::InvalidBindingPlan, "profile requires one named image and sampler at texture unit zero");
    if (plan.target == Target::Vulkan)
    {
        if (!texture.combined_name.empty() || plan.block.set != 1 || plan.block.binding != 0 ||
            texture.image_set != 2 || texture.image_binding != 0 ||
            texture.sampler_set != 2 || texture.sampler_binding != 1)
            return fail(Status::InvalidBindingPlan, "Vulkan profile requires material 1/0, image 2/0 and sampler 2/1");
    }
    else if (!identifier(texture.combined_name) || plan.block.set != 0 || plan.block.binding != 0 ||
             texture.image_set != 0 || texture.sampler_set != 0 ||
             texture.image_binding != 0 || texture.sampler_binding != 0)
        return fail(Status::InvalidBindingPlan, "GL profiles require final combined sampler and block/unit zero mapping");
    std::size_t expected_end = 0;
    for (std::size_t i = 0; i < schema.field_count; ++i)
    {
        const auto& field = schema.fields[i];
        const auto* layout = find_layout(plan.block, field.id);
        if (!layout)
            return fail(Status::InvalidBindingPlan, "missing material field binding", field.id);
        if (layout->offset % field_alignment(field.type) != 0)
            return fail(Status::InvalidBindingPlan, "field offset does not satisfy the profile std140 alignment", field.id);
        if (field.type == ValueType::Float4x4)
        {
            if (layout->matrix_major != MatrixMajor::Column || !layout->matrix_transposed ||
                layout->matrix_stride != kMatrixWidth * kScalarBytes)
                return fail(Status::InvalidBindingPlan, "profile matrix requires stride 16, column storage and transposed logical axes", field.id);
        }
        else if (layout->matrix_major != MatrixMajor::None || layout->matrix_stride != 0 || layout->matrix_transposed)
            return fail(Status::InvalidBindingPlan, "non-matrix field has matrix packing metadata", field.id);
        const auto extent = field_extent(field, *layout);
        if (layout->offset > plan.block.size || extent > plan.block.size - layout->offset)
            return fail(Status::InvalidBindingPlan, "field packing exceeds material block", field.id);
        const auto alignment = field_alignment(field.type);
        const auto expected_offset = (expected_end + alignment - 1) / alignment * alignment;
        if (layout->offset != expected_offset)
            return fail(Status::InvalidBindingPlan, "field offset differs from canonical schema-order std140 layout", field.id);
        expected_end = expected_offset + extent;
        for (std::size_t j = 0; j < i; ++j)
        {
            const auto& previous = schema.fields[j];
            const auto* previous_layout = find_layout(plan.block, previous.id);
            const auto previous_end = previous_layout->offset + field_extent(previous, *previous_layout);
            if (layout->offset < previous_end && previous_layout->offset < layout->offset + extent)
                return fail(Status::InvalidBindingPlan, "material field ranges overlap", field.id);
        }
    }
    // Equal counts plus complete one-to-one matching rejects unknown/duplicate IDs.
    for (std::size_t i = 0; i < plan.block.field_count; ++i)
        for (std::size_t j = 0; j < i; ++j)
            if (plan.block.fields[i].id == plan.block.fields[j].id)
                return fail(Status::InvalidBindingPlan, "duplicate physical field id", plan.block.fields[i].id);
    const auto expected_size = (expected_end + kUniformBlockAlignment - 1) /
                              kUniformBlockAlignment * kUniformBlockAlignment;
    if (plan.block.size != expected_size)
        return fail(Status::InvalidBindingPlan, "block extent differs from canonical rounded std140 layout");
    return {};
}

Result parse_schema_json(std::string_view text, Schema& output)
{
    if (text.empty() || text.size() > kMaxManifestBytes)
        return fail(Status::InvalidJson, "schema JSON is empty or exceeds the profile input limit");
    try
    {
        Schema candidate;
        if (auto result = read_schema(Json::parse(text), candidate); !result)
            return result;
        output = std::move(candidate);
        return {};
    }
    catch (const Json::Error&)
    {
        return fail(Status::InvalidJson, "malformed schema JSON or numeric value outside representable range");
    }
}

Result parse_manifest_json(std::string_view text, AssetModel& output)
{
    if (text.empty() || text.size() > kMaxManifestBytes)
        return fail(Status::InvalidJson, "manifest JSON is empty or exceeds the profile input limit");
    try
    {
        const auto json = Json::parse(text);
        std::uint32_t abi = 0;
        std::string profile;
        if (!json.is_object() || !read_u32(json, "asset_abi", abi) ||
            !read_string(json, "profile", profile) || !json.contains("schema") ||
            !json.contains("targets") || !json.at("targets").is_array())
            return fail(Status::InvalidJson, "manifest requires asset_abi, profile, schema and targets");
        if (abi != kAssetAbi || !supported_fragment_profile(profile))
            return fail(Status::UnsupportedProfile, "unsupported shader asset ABI or profile");
        AssetModel candidate;
        if (auto result = read_schema(json.at("schema"), candidate.schema); !result) return result;
        std::uint64_t semantic = 0;
        if (auto result = schema_fingerprint(candidate.schema, semantic); !result)
            return fail(result.status, result.message);
        if (!fingerprint_matches(json, "semantic_fingerprint", semantic))
            return fail(Status::InvalidSchema, "semantic fingerprint does not match the schema projection");
        const auto& targets = json.at("targets");
        if (targets.empty() || targets.size() > candidate.targets.size())
            return fail(Status::InvalidBindingPlan, "manifest requires 1 through 3 distinct supported targets");
        candidate.target_count = targets.size();
        for (std::size_t i = 0; i < targets.size(); ++i)
        {
            if (auto result = read_plan(targets[i], abi, profile, candidate.targets[i]); !result) return result;
            if (auto result = validate_binding_plan(candidate.schema, candidate.targets[i]); !result)
                return fail(result.status, result.message);
            std::uint64_t layout = 0;
            if (auto result = binding_fingerprint(candidate.schema, candidate.targets[i], layout); !result)
                return fail(result.status, result.message);
            if (!fingerprint_matches(targets[i], "layout_fingerprint", layout))
                return fail(Status::InvalidBindingPlan, "layout fingerprint does not match the target binding projection");
            for (std::size_t j = 0; j < i; ++j)
                if (candidate.targets[j].target == candidate.targets[i].target)
                    return fail(Status::InvalidBindingPlan, "duplicate target in shader manifest");
            if (i != 0 && (candidate.targets[i].texture.image_id != candidate.targets[0].texture.image_id ||
                           candidate.targets[i].texture.sampler_id != candidate.targets[0].texture.sampler_id))
                return fail(Status::InvalidBindingPlan, "targets disagree on semantic image or sampler identity");
        }
        output = std::move(candidate);
        return {};
    }
    catch (const Json::Error&)
    {
        return fail(Status::InvalidJson, "malformed shader manifest JSON or numeric value outside representable range");
    }
}

Result schema_fingerprint(const Schema& schema, std::uint64_t& output) noexcept
{
    if (auto result = validate_schema(schema); !result) return result;
    auto hash = cmeta_abi_fingerprint_begin();
    append_schema(hash, schema);
    output = cmeta_abi_fingerprint_finish(&hash);
    return {};
}

Result binding_fingerprint(const Schema& schema, const BindingPlan& plan,
                           std::uint64_t& output) noexcept
{
    if (auto result = validate_binding_plan(schema, plan); !result) return result;
    auto hash = cmeta_abi_fingerprint_begin();
    cmeta_abi_fingerprint_string(&hash, "gcanvas.shader.binding");
    cmeta_abi_fingerprint_u64(&hash, kFingerprintProjection);
    cmeta_abi_fingerprint_u64(&hash, CMETA_ABI_FINGERPRINT_VERSION);
    cmeta_abi_fingerprint_u64(&hash, plan.asset_abi);
    cmeta_abi_fingerprint_string(&hash, plan.profile.c_str());
    append_schema(hash, schema);
    cmeta_abi_fingerprint_string(&hash, target_name(plan.target));
    cmeta_abi_fingerprint_string(&hash, "fragment");
    cmeta_abi_fingerprint_string(&hash, plan.entry.c_str());
    cmeta_abi_fingerprint_string(&hash, plan.block.name.c_str());
    cmeta_abi_fingerprint_u64(&hash, plan.block.size);
    cmeta_abi_fingerprint_u64(&hash, plan.block.set);
    cmeta_abi_fingerprint_u64(&hash, plan.block.binding);
    for (std::size_t i = 0; i < schema.field_count; ++i)
    {
        const auto& layout = *find_layout(plan.block, schema.fields[i].id);
        cmeta_abi_fingerprint_string(&hash, layout.id.c_str());
        cmeta_abi_fingerprint_u64(&hash, layout.offset);
        cmeta_abi_fingerprint_u64(&hash, layout.matrix_stride);
        cmeta_abi_fingerprint_u64(&hash, static_cast<std::uint64_t>(layout.matrix_major));
        cmeta_abi_fingerprint_u64(&hash, layout.matrix_transposed);
    }
    const auto& texture = plan.texture;
    cmeta_abi_fingerprint_string(&hash, texture.image_id.c_str());
    cmeta_abi_fingerprint_string(&hash, texture.sampler_id.c_str());
    cmeta_abi_fingerprint_string(&hash, texture.image_name.c_str());
    cmeta_abi_fingerprint_string(&hash, texture.sampler_name.c_str());
    cmeta_abi_fingerprint_string(&hash, texture.combined_name.c_str());
    cmeta_abi_fingerprint_u64(&hash, texture.image_set);
    cmeta_abi_fingerprint_u64(&hash, texture.image_binding);
    cmeta_abi_fingerprint_u64(&hash, texture.sampler_set);
    cmeta_abi_fingerprint_u64(&hash, texture.sampler_binding);
    cmeta_abi_fingerprint_u64(&hash, texture.texture_unit);
    output = cmeta_abi_fingerprint_finish(&hash);
    return {};
}

Result pack_parameters(const Schema& schema, const BindingPlan& plan,
                       const cmeta_data_desc& native_schema,
                       const void* native_record, std::size_t native_size,
                       void* output, std::size_t output_size) noexcept
{
    if (auto result = validate_binding_plan(schema, plan); !result) return result;
    if (!native_record || !output)
        return fail(Status::InvalidArgument, "native record and output must be non-null");
    if (output_size < plan.block.size)
        return fail(Status::BufferTooSmall, "output is smaller than the reflected material block");
    if (native_schema.abi_version != CMETA_DATA_DESC_REFLECTION_ABI_VERSION ||
        !cmeta_data_desc_valid(&native_schema) || native_schema.kind != CMETA_DATA_STRUCT ||
        !native_schema.stable_id || schema.id != native_schema.stable_id ||
        !native_schema.storage_type || native_schema.storage_type->size != native_size || !native_schema.shape)
        return fail(Status::TypeMismatch, "native record does not match the semantic CMeta schema");
    const auto expected_identity = cmeta_type_identity CMETA_TYPE_ID_ATOM_INIT(schema.id.c_str());
    if (!cmeta_type_identity_equal(native_schema.storage_type->identity, &expected_identity))
        return fail(Status::TypeMismatch, "native schema has a different CMeta type identity");
    const auto& shape = *static_cast<const cmeta_data_struct_shape*>(native_schema.shape);
    if (shape.field_count != schema.field_count)
        return fail(Status::TypeMismatch, "native schema has a different field count");
    std::array<std::array<float, kMaxComponents>, kMaxFields> values{};
    const auto* native_bytes = static_cast<const unsigned char*>(native_record);
    for (std::size_t i = 0; i < schema.field_count; ++i)
    {
        const auto& field = schema.fields[i];
        const cmeta_data_field_desc* supplied = nullptr;
        for (std::size_t j = 0; j < shape.field_count; ++j)
        {
            const auto* candidate = cmeta_data_struct_field(&shape, j);
            if (candidate && candidate->stable_id && field.id == candidate->stable_id)
            {
                if (supplied)
                    return fail(Status::TypeMismatch, "native schema repeats a field identity", field.id);
                supplied = candidate;
            }
        }
        const auto* expected = value_descriptor(field.type);
        if (!supplied || !supplied->value || !cmeta_data_desc_equal(supplied->value, expected) ||
            !supplied->value->storage_type || supplied->value->kind != expected->kind ||
            supplied->value->storage_type->kind != expected->storage_type->kind ||
            supplied->value->storage_type->size != expected->storage_type->size ||
            supplied->value->storage_type->align != expected->storage_type->align)
            return fail(Status::TypeMismatch, "native field does not have the canonical shader value type", field.id);
        const auto bytes = component_count(field.type) * kScalarBytes;
        if (supplied->offset > native_size || bytes > native_size - supplied->offset)
            return fail(Status::TypeMismatch, "native field exceeds native record storage", field.id);
        for (std::size_t scalar = 0; scalar < component_count(field.type); ++scalar)
        {
            std::memcpy(&values[i][scalar], native_bytes + supplied->offset + scalar * kScalarBytes, kScalarBytes);
            if (!std::isfinite(values[i][scalar]))
                return fail(Status::InvalidArgument, "material parameter is not finite binary32", field.id);
        }
    }
    auto* output_bytes = static_cast<unsigned char*>(output);
    std::memset(output_bytes, 0, plan.block.size);
    for (std::size_t i = 0; i < schema.field_count; ++i)
    {
        const auto& field = schema.fields[i];
        const auto& layout = *find_layout(plan.block, field.id);
        for (std::size_t scalar = 0; scalar < component_count(field.type); ++scalar)
            std::memcpy(output_bytes + scalar_offset(field, layout, scalar), &values[i][scalar], kScalarBytes);
    }
    return {};
}

} // namespace gcanvas::shader
