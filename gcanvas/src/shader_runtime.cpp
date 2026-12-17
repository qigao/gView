#include "shader_runtime.hpp"

#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)

#include "shader_json.hpp"
#include <picosha2.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace gcanvas
{
namespace
{

using gcanvas::shader::Json;
constexpr std::size_t kTargetCount = 3;
constexpr std::size_t kMaxShaderPayloadBytes = 16U * 1024U * 1024U;
constexpr std::size_t kSha256Digits = 64;
constexpr std::uint32_t kSpirvMagic = 0x07230203;
constexpr std::uint32_t kSpirvVersion13 = 0x00010300;
constexpr std::size_t kSpirvHeaderWords = 5;
constexpr std::size_t kSpirvWordBytes = sizeof(std::uint32_t);

void require(bool condition, const char* message)
{
    if (!condition) throw std::invalid_argument(message);
}

void check(shader::Result result, const char* operation)
{
    if (!result)
        throw std::invalid_argument(std::string(operation) + ": " + result.message +
            (result.field_id.empty() ? "" : " (" + std::string(result.field_id) + ")"));
}

std::size_t target_index(shader::Target target)
{
    switch (target)
    {
    case shader::Target::Vulkan: return 0;
    case shader::Target::OpenGL410: return 1;
    case shader::Target::OpenGLES300: return 2;
    }
    throw std::invalid_argument("unsupported shader runtime target");
}

bool hex_digest(std::string_view value)
{
    return value.size() == kSha256Digits &&
        std::all_of(value.begin(), value.end(), [](char c) {
            return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
        });
}

std::string digest(std::string_view bytes)
{
    return picosha2::hash256_hex_string(bytes.begin(), bytes.end());
}

void exact_keys(const Json& object, std::initializer_list<const char*> keys,
                const char* message)
{
    require(object.is_object() && object.size() == keys.size(), message);
    for (const auto* key : keys) require(object.contains(key), message);
}

void require_string(const Json& object, const char* key, const char* expected,
                    const char* message)
{
    const auto found = object.find(key);
    require(found != nullptr && found->is_string() && found->get<std::string>() == expected,
            message);
}

void validate_contract(const Json& manifest)
{
    require(manifest.contains("contract") && manifest.contains("interface") &&
            manifest.contains("requirements"), "shader manifest has no complete renderer contract");
    const auto& contract = manifest.at("contract");
    const bool layer = manifest.at("profile") == shader::kPortableLayerFilterProfile;
    if (layer)
    {
        exact_keys(contract, {"uv", "input_color", "input_alpha", "output_color", "output_alpha",
                              "coverage", "sampling", "destination_write"},
                    "unsupported isolated layer filter contract fields");
        require_string(contract, "input_color", "linear-components", "layer filter requires linear input");
        require_string(contract, "output_color", "linear-components", "layer filter requires linear output");
        require_string(contract, "input_alpha", "premultiplied", "layer filter requires associated input");
        require_string(contract, "output_alpha", "premultiplied", "layer filter requires associated output");
        require_string(contract, "sampling", "transparent-zero", "layer filter requires transparent extension");
        require_string(contract, "destination_write", "replace", "layer filter requires replacement writes");
    }
    else
    {
        exact_keys(contract, {"uv", "input_color", "input_alpha", "output_color", "output_alpha", "coverage"},
                    "unsupported shader fragment contract fields");
        require_string(contract, "input_color", "sampled-components", "unsupported shader input color contract");
        require_string(contract, "output_color", "sampled-components", "unsupported shader output color contract");
        require_string(contract, "input_alpha", "straight", "shader input alpha must be straight");
        require_string(contract, "output_alpha", "straight", "shader output alpha must be straight");
    }
    require_string(contract, "uv", "normalized-image", "shader requires normalized source-image UV");
    require_string(contract, "coverage", "renderer-owned", "shader coverage must remain renderer-owned");
    const auto& interface = manifest.at("interface");
    exact_keys(interface, {"uv_location", "color_location", "gl_uv", "gl_color"},
                "unsupported shader fragment interface fields");
    require(interface.at("uv_location").is_number_integer() && interface.at("uv_location") == 0 &&
            interface.at("color_location").is_number_integer() && interface.at("color_location") == 0,
            "shader fragment interface locations must be zero");
    require_string(interface, "gl_uv", "gcanvasUV", "unsupported GL source UV name");
    require_string(interface, "gl_color", "gcanvasColor", "unsupported GL fragment output name");
    const auto& requirements = manifest.at("requirements");
    exact_keys(requirements, {"vulkan", "spirv", "opengl", "opengles"},
                "unsupported shader target requirement fields");
    require_string(requirements, "vulkan", "1.1", "shader requires unsupported Vulkan profile");
    require_string(requirements, "spirv", "1.3", "shader requires unsupported SPIR-V profile");
    require_string(requirements, "opengl", "4.1", "shader requires unsupported OpenGL profile");
    require_string(requirements, "opengles", "3.0", "shader requires unsupported OpenGLES profile");
}

std::uint32_t spirv_word(std::string_view bytes, std::size_t index)
{
    const auto* word = reinterpret_cast<const unsigned char*>(bytes.data()) + index * kSpirvWordBytes;
    return std::uint32_t(word[0]) | (std::uint32_t(word[1]) << 8U) |
           (std::uint32_t(word[2]) << 16U) | (std::uint32_t(word[3]) << 24U);
}

void validate_spirv_span(std::string_view bytes)
{
    require(bytes.size() >= kSpirvHeaderWords * kSpirvWordBytes &&
            bytes.size() % kSpirvWordBytes == 0, "SPIR-V payload has an invalid byte extent");
    require(spirv_word(bytes, 0) == kSpirvMagic && spirv_word(bytes, 1) == kSpirvVersion13 &&
            spirv_word(bytes, 3) != 0 && spirv_word(bytes, 4) == 0,
            "SPIR-V payload has an invalid or unsupported header");
    const auto words = bytes.size() / kSpirvWordBytes;
    for (std::size_t index = kSpirvHeaderWords; index < words;)
    {
        const auto count = static_cast<std::size_t>(spirv_word(bytes, index) >> 16U);
        require(count != 0 && count <= words - index, "SPIR-V instruction exceeds the payload span");
        index += count;
    }
}

void validate_payload(const Json& artifacts, const std::string& build_key,
                      const char* name, std::string_view bytes)
{
    require(!bytes.empty() && bytes.size() <= kMaxShaderPayloadBytes,
            "shader payload is empty or exceeds the runtime byte limit");
    const auto found = artifacts.find(name);
    require(found != nullptr, "shader manifest is missing a runtime payload");
    exact_keys(*found, {"path", "sha256", "bytes"}, "shader payload metadata is incomplete");
    const auto& metadata = *found;
    require(metadata.at("path").is_string() &&
            metadata.at("path").get<std::string>() == "generations/" + build_key + "/" + name,
            "shader payload does not belong to its immutable generation");
    require(metadata.at("bytes").is_number_unsigned() &&
            metadata.at("bytes").get<std::uint64_t>() == bytes.size(),
            "shader payload byte count does not match the manifest");
    require(metadata.at("sha256").is_string(), "shader payload has no SHA-256 digest");
    const auto expected = metadata.at("sha256").get<std::string>();
    require(hex_digest(expected) && digest(bytes) == expected,
            "shader payload SHA-256 does not match the manifest");
}

} // namespace

struct ShaderAsset::Impl
{
    std::string manifest;
    std::string build_key;
    std::string content_identity;
    shader::AssetModel model;
    std::array<std::string, kTargetCount> payloads;
    std::array<std::size_t, kTargetCount> plan_indices{};
    std::array<std::uint64_t, kTargetCount> fingerprints{};
    std::array<float, shader::kMaxFields * shader::kMaxComponents> defaults{};
    std::array<cmeta_field_desc, shader::kMaxFields> native_fields{};
    std::array<cmeta_data_field_desc, shader::kMaxFields> data_fields{};
    cmeta_type_identity identity{};
    cmeta_type_desc storage{};
    cmeta_struct_desc structure{};
    cmeta_data_reflection_shape shape{};
    cmeta_data_desc data{};

    void initialize_metadata()
    {
        const auto& schema = model.schema;
        std::size_t scalar_offset = 0;
        for (std::size_t i = 0; i < schema.field_count; ++i)
        {
            const auto& field = schema.fields[i];
            const auto* descriptor = shader::value_descriptor(field.type);
            const auto* native = descriptor->storage_type;
            const auto offset = scalar_offset * sizeof(float);
            native_fields[i] = {field.name.c_str(), native->name, offset, native->size,
                                 native->align, native, nullptr};
            data_fields[i] = {field.id.c_str(), field.name.c_str(), offset, descriptor};
            const auto count = shader::component_count(field.type);
            std::copy_n(field.defaults.begin(), count, defaults.begin() + scalar_offset);
            scalar_offset += count;
        }
        const auto size = scalar_offset * sizeof(float);
        identity = cmeta_type_identity CMETA_TYPE_ID_ATOM_INIT(schema.id.c_str());
        storage = {schema.cpp_name.c_str(), size, alignof(float), CMETA_T_OBJECT,
                   nullptr, nullptr, &identity};
        structure = {schema.cpp_name.c_str(), size, alignof(float), native_fields.data(), schema.field_count};
        shape = {{&structure, data_fields.data(), schema.field_count}, sizeof(cmeta_data_reflection_shape),
                 CMETA_DATA_REFLECTION_VIEW};
        data = {sizeof(cmeta_data_desc), CMETA_DATA_DESC_REFLECTION_ABI_VERSION,
                schema.id.c_str(), schema.cpp_name.c_str(), CMETA_DATA_STRUCT, &storage, &shape,
                nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
        require(cmeta_data_desc_valid(&data), "asset canonical CMeta parameter projection is invalid");
    }
};

ShaderAsset::ShaderAsset(std::shared_ptr<const Impl> impl) : impl_(std::move(impl)) {}

ShaderAsset ShaderAsset::from_memory(std::string_view manifest, ShaderPayloads payloads)
{
    require(!manifest.empty() && manifest.size() <= shader::kMaxManifestBytes,
            "shader manifest is empty or exceeds the runtime byte limit");
    require(!payloads.spirv.empty() && payloads.spirv.size() <= kMaxShaderPayloadBytes &&
            !payloads.glsl410.empty() && payloads.glsl410.size() <= kMaxShaderPayloadBytes &&
            !payloads.essl300.empty() && payloads.essl300.size() <= kMaxShaderPayloadBytes,
            "shader payload is empty or exceeds the runtime byte limit");
    auto candidate = std::make_shared<Impl>();
    candidate->manifest.assign(manifest);
    candidate->payloads = {std::string(payloads.spirv), std::string(payloads.glsl410), std::string(payloads.essl300)};
    // This checks the entire bounded document for duplicate keys/depth as well
    // as the semantic and per-target model before the artifact layer reads it.
    check(shader::parse_manifest_json(candidate->manifest, candidate->model), "shader asset model");
    require(candidate->model.target_count == kTargetCount,
            "portable runtime assets require all three target payloads");
    try
    {
        const auto json = Json::parse(candidate->manifest);
        validate_contract(json);
        require(json.contains("build_key") && json.at("build_key").is_string() &&
                json.contains("provenance") && json.at("provenance").is_object() &&
                json.contains("artifacts") && json.at("artifacts").is_object(),
                "shader manifest has no complete immutable-generation metadata");
        candidate->build_key = json.at("build_key").get<std::string>();
        require(hex_digest(candidate->build_key) && digest(json.at("provenance").dump()) == candidate->build_key,
                "shader build key does not match the canonical provenance");
        const auto& artifacts = json.at("artifacts");
        validate_payload(artifacts, candidate->build_key, "fragment.spv", candidate->payloads[0]);
        validate_payload(artifacts, candidate->build_key, "fragment.glsl410", candidate->payloads[1]);
        validate_payload(artifacts, candidate->build_key, "fragment.essl300", candidate->payloads[2]);
        validate_spirv_span(candidate->payloads[0]);
        require(candidate->payloads[1].rfind("#version 410", 0) == 0 &&
                candidate->payloads[2].rfind("#version 300 es", 0) == 0 &&
                candidate->payloads[1].find('\0') == std::string::npos &&
                candidate->payloads[2].find('\0') == std::string::npos,
                "GL payload source version or encoding does not match its target");
        // Provenance identifies a compiler invocation, not arbitrary input
        // content supplied to from_memory. Cache identity must include the
        // payload digests that were just verified and every runtime contract.
        const Json runtime_content = {
            {"asset_abi", json.at("asset_abi")}, {"profile", json.at("profile")},
            {"schema", json.at("schema")}, {"targets", json.at("targets")},
            {"contract", json.at("contract")}, {"interface", json.at("interface")},
            {"requirements", json.at("requirements")},
            {"payload_sha256", {
                {"vulkan", artifacts.at("fragment.spv").at("sha256")},
                {"glsl410", artifacts.at("fragment.glsl410").at("sha256")},
                {"essl300", artifacts.at("fragment.essl300").at("sha256")}}}};
        candidate->content_identity = digest(runtime_content.dump());
    }
    catch (const Json::Error&)
    {
        throw std::invalid_argument("shader asset has invalid artifact/contract metadata");
    }
    for (std::size_t i = 0; i < candidate->model.target_count; ++i)
    {
        const auto& plan = candidate->model.targets[i];
        require(plan.block.size <= kMaxMaterialParameterBytes,
                "material block exceeds the portable runtime scalar bound");
        const auto index = target_index(plan.target);
        candidate->plan_indices[index] = i;
        check(shader::binding_fingerprint(candidate->model.schema, plan, candidate->fingerprints[index]),
              "shader asset layout");
    }
    candidate->initialize_metadata();
    return ShaderAsset(std::move(candidate));
}

const shader::AssetModel& ShaderAsset::model() const noexcept { return impl_->model; }

const shader::BindingPlan& ShaderAsset::plan(shader::Target target) const
{
    return impl_->model.targets[impl_->plan_indices[target_index(target)]];
}

std::string_view ShaderAsset::payload(shader::Target target) const
{
    return impl_->payloads[target_index(target)];
}

std::string_view ShaderAsset::identity() const noexcept { return impl_->content_identity; }
const cmeta_data_desc& ShaderAsset::parameter_schema() const noexcept { return impl_->data; }

std::uint64_t ShaderAsset::layout_fingerprint(shader::Target target) const
{
    return impl_->fingerprints[target_index(target)];
}

Shader::Shader(Context& owner, const ShaderAsset& asset, shader::Target target)
    : owner_(&owner), asset_(asset), plan_(&asset_.plan(target)),
      fingerprint_(asset_.layout_fingerprint(target)) {}

Material::Material(Context& owner, Shader& shader, std::thread::id owner_thread)
    : owner_(&owner), shader_(&shader), owner_thread_(owner_thread)
{
    const auto& asset = shader.asset();
    check(gcanvas::shader::pack_parameters(asset.model().schema, shader.plan(), asset.impl_->data,
        asset.impl_->defaults.data(), asset.impl_->storage.size, parameters_.data(), parameters_.size()),
        "material defaults");
}

void Material::require_owner_thread() const
{
    if (std::this_thread::get_id() != owner_thread_)
        throw std::logic_error("material access must remain on its Context owner thread");
}

void Material::set_parameters(const cmeta_data_desc& native_schema,
                              const void* native_record, std::size_t native_size)
{
    require_owner_thread();
    std::array<std::uint8_t, kMaxMaterialParameterBytes> candidate{};
    check(gcanvas::shader::pack_parameters(shader_->asset().model().schema, shader_->plan(),
        native_schema, native_record, native_size, candidate.data(), candidate.size()),
        "material parameters");
    parameters_ = candidate;
}

MaterialSnapshot Material::snapshot() const
{
    require_owner_thread();
    MaterialSnapshot result;
    result.shader = shader_;
    result.parameter_size = shader_->plan().block.size;
    std::copy_n(parameters_.begin(), result.parameter_size, result.parameters.begin());
    return result;
}

namespace shader
{

RuntimeResources::RuntimeResources(Context& owner, Target target, const ResourceLimits& limits)
    : owner_(&owner), target_(target), max_shaders_(limits.max_shaders),
      max_materials_(limits.max_materials), owner_thread_(std::this_thread::get_id())
{
    require(target_name(target_) != nullptr && max_shaders_ != 0 && max_materials_ != 0 &&
            limits.max_material_draws != 0 && limits.max_material_draws <=
                std::numeric_limits<std::size_t>::max() / kMaxMaterialParameterBytes,
            "shader runtime resource limits or target are invalid");
    shaders_.reserve(max_shaders_);
    materials_.reserve(max_materials_);
}

RuntimeResources::~RuntimeResources() { clear(); }

void RuntimeResources::require_owner_thread() const
{
    if (std::this_thread::get_id() != owner_thread_)
        throw std::logic_error("shader resources must remain on their Context owner thread");
}

Shader& RuntimeResources::create_shader(const ShaderAsset& asset,
                                       const std::function<void(const Shader&)>& realize)
{
    require_owner_thread();
    require(asset.plan(target_).profile == kPortableFragmentProfile,
            "isolated layer filter cannot be an ordinary Image shader");
    require(bool(realize), "shader creation requires a backend realization callback");
    if (realizing_) throw std::logic_error("shader realization cannot reenter its resource registry");
    if (shaders_.size() >= max_shaders_) throw std::length_error("gCanvas shader resource limit reached");
    auto candidate = std::unique_ptr<Shader>(new Shader(*owner_, asset, target_));
    struct Guard
    {
        bool& value;
        explicit Guard(bool& flag) : value(flag) { value = true; }
        ~Guard() { value = false; }
    } guard(realizing_);
    realize(*candidate);
    Shader& result = *candidate;
    shaders_.push_back(std::move(candidate));
    return result;
}

Material& RuntimeResources::create_material(Shader& shader)
{
    require_owner_thread();
    require(shader.owner_ == owner_ && shader.plan().target == target_,
            "shader belongs to a different gCanvas Context");
    require(std::any_of(shaders_.begin(), shaders_.end(), [&shader](const auto& owned) {
        return owned.get() == &shader;
    }), "shader is not published in this Context resource registry");
    if (materials_.size() >= max_materials_) throw std::length_error("gCanvas material resource limit reached");
    auto candidate = std::unique_ptr<Material>(new Material(*owner_, shader, owner_thread_));
    Material& result = *candidate;
    materials_.push_back(std::move(candidate));
    return result;
}

MaterialSnapshot RuntimeResources::snapshot(const Material& material) const
{
    require_owner_thread();
    require(material.owner_ == owner_ && material.shader_->plan().target == target_,
            "material belongs to a different gCanvas Context");
    return material.snapshot();
}

ShaderRuntimeStats RuntimeResources::stats() const
{
    require_owner_thread();
    ShaderRuntimeStats result;
    result.shaders = shaders_.size();
    result.materials = materials_.size();
    return result;
}

void RuntimeResources::clear() noexcept
{
    materials_.clear();
    shaders_.clear();
}

} // namespace shader
} // namespace gcanvas

#endif // GCANVAS_ENABLE_SHADER_RUNTIME
