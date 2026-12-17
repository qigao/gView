#include "native_schema.hpp"
#include "spirv_backend.hpp"
#include "build_identity.hpp"
#include "content_hash.hpp"

#include <core/process.h>
#include <file/fs.h>
#include <gcanvas/shader_model.hpp>
#include "../../gcanvas/src/shader_json.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace
{
namespace fs = std::filesystem;
namespace model = gcanvas::shader;
using gcanvas::shader::Json;
using gcanvas::shaderc::hash_file;
using gcanvas::shaderc::sha256;
constexpr std::size_t kMaxSourceBytes = 16U * 1024U * 1024U;
constexpr std::size_t kMaxDependencies = 256;
constexpr std::size_t kMaxToolFiles = 1024;
constexpr std::uint64_t kCompileTimeoutMs = 60000;
constexpr std::size_t kMaxDiagnosticBytes = 1024U * 1024U;
constexpr const char* kGeneratedModule = "gcanvas_parameters.slang";
constexpr const char* kManifest = "manifest.json";

void require(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

void check(model::Result result, const char* context)
{
    require(bool(result), std::string(context) + ": " + result.message +
                              (result.field_id.empty() ? "" : " (" + std::string(result.field_id) + ")"));
}

std::string read_file(const fs::path& path, std::size_t limit = kMaxSourceBytes)
{
    const auto name = path.u8string();
    fs_stat_t info{};
    require(fs_stat(name.c_str(), &info) == SALTS_OK && info.is_file && info.size <= limit,
            "expected a bounded regular file: " + name);
    fs_buf_t buffer{};
    require(fs_read_file(name.c_str(), &buffer) == SALTS_OK, "cannot read: " + name);
    const auto release = [](fs_buf_t* value) { fs_buf_free(value); };
    std::unique_ptr<fs_buf_t, decltype(release)> owner(&buffer, release);
    require(buffer.len <= limit, "file grew beyond its byte limit: " + name);
    return buffer.len == 0 ? std::string{} : std::string(buffer.base, buffer.len);
}

void write_file(const fs::path& path, std::string_view bytes)
{
    fs_buf_t buffer{const_cast<char*>(bytes.data()), bytes.size()};
    require(fs_write_file(path.u8string().c_str(), &buffer) == SALTS_OK,
            "cannot write: " + path.u8string());
}

Json parse_json(std::string_view bytes, const char* context)
{
    try { return Json::parse(bytes); }
    catch (const Json::Error& e) { throw std::runtime_error(std::string(context) + ": " + e.what()); }
}

void exact_keys(const Json& value, std::initializer_list<const char*> expected, const char* context)
{
    require(value.is_object() && value.size() == expected.size(),
            std::string(context) + ": missing or unsupported keys");
    for (const auto* key : expected)
        require(value.contains(key), std::string(context) + ": missing " + key);
}

bool valid_id(const std::string& value)
{
    return !value.empty() && value.size() <= model::kMaxIdentifierBytes &&
           std::all_of(value.begin(), value.end(), [](unsigned char c) {
               return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                      (c >= '0' && c <= '9') || c == '_' || c == '.' || c == '-';
           });
}

fs::path relative_path(const std::string& text)
{
    require(!text.empty() && text.find_first_of("\\\r\n\t:$") == std::string::npos,
            "path must use ordinary relative '/' components: " + text);
    const auto path = fs::u8path(text);
    require(!path.is_absolute() && !path.has_root_name(), "absolute input path is unsupported: " + text);
    for (const auto& part : path)
        require(part != ".." && part != "." && !part.empty(), "invalid relative path: " + text);
    return path;
}

bool inside(const fs::path& path, const fs::path& root)
{
    const auto relative = path.lexically_relative(root);
    return !relative.empty() && !relative.is_absolute() && *relative.begin() != "..";
}

struct Options
{
    fs::path asset, slangc, lock, output, depfile, executable;
    bool renderer_vertex = false;
};

fs::path compiler_executable(const char* argument)
{
    auto path = fs::u8path(argument);
    if (path.has_parent_path()) return fs::canonical(path);
#ifdef _WIN32
    constexpr char separator = ';';
    if (path.extension().empty()) path += ".exe";
    // Windows command lookup checks the current directory before PATH.
    const auto current = fs::current_path() / path;
    fs_stat_t current_info{};
    if (fs_stat(current.u8string().c_str(), &current_info) == SALTS_OK && current_info.is_file)
        return fs::canonical(current);
#else
    constexpr char separator = ':';
#endif
    const char* environment = std::getenv("PATH");
    require(environment != nullptr, "PATH is required when invoking gcanvas-shaderc by name");
    std::istringstream directories(environment);
    std::string directory;
    while (std::getline(directories, directory, separator))
    {
        const auto candidate = (directory.empty() ? fs::current_path() : fs::u8path(directory)) / path;
        fs_stat_t info{};
        const auto native = candidate.u8string();
        if (fs_stat(native.c_str(), &info) == SALTS_OK && info.is_file &&
            fs_access(native.c_str(), SALTS_FS_ACCESS_EXEC) == SALTS_OK)
            return fs::canonical(candidate);
    }
    throw std::runtime_error("cannot resolve running gcanvas-shaderc through PATH");
}

Options parse_options(int argc, char** argv)
{
    require(argc == 11,
            "usage: gcanvas-shaderc (--asset FILE | --renderer-image-vertex FILE) --slangc FILE --toolchain-lock FILE --output DIR --depfile FILE");
    std::map<std::string, fs::path> values;
    for (int i = 1; i < argc; i += 2)
        require(values.emplace(argv[i], fs::u8path(argv[i + 1])).second, "duplicate command-line option");
    for (const auto* key : {"--slangc", "--toolchain-lock", "--output", "--depfile"})
        require(values.count(key) == 1, std::string("missing option: ") + key);
    const bool renderer = values.count("--renderer-image-vertex") != 0;
    require(values.count("--asset") + values.count("--renderer-image-vertex") == 1,
            "exactly one asset or renderer image vertex input is required");
    Options result{fs::canonical(values.at(renderer ? "--renderer-image-vertex" : "--asset")),
                   fs::canonical(values.at("--slangc")),
                   fs::canonical(values.at("--toolchain-lock")),
                   fs::weakly_canonical(fs::absolute(values.at("--output"))),
                   fs::weakly_canonical(fs::absolute(values.at("--depfile"))), compiler_executable(argv[0]), renderer};
    require(result.output != result.asset.parent_path() &&
                !inside(result.asset, result.output), "output must not contain the editable asset source");
    require(result.depfile.parent_path() == result.output && result.depfile.extension() == ".d",
            "depfile must be a .d file directly inside the output directory");
    for (const auto& input : {result.lock, result.slangc, result.executable})
        require(!inside(input, result.output), "output must not contain compiler or toolchain inputs");
    return result;
}

struct Asset
{
    Json input;
    model::Schema schema;
    fs::path source;
};

Asset load_asset(const Options& options)
{
    Asset asset;
    asset.input = parse_json(read_file(options.asset, model::kMaxManifestBytes), "asset");
    exact_keys(asset.input, {"asset_abi", "name", "profile", "entry", "source", "optimization", "schema", "resources", "contract"}, "asset");
    const auto profile = asset.input.at("profile").get<std::string>();
    require(asset.input.at("asset_abi") == model::kAssetAbi &&
                model::supported_fragment_profile(profile),
            "unsupported asset ABI/profile");
    require(valid_id(asset.input.at("name").get<std::string>()), "invalid asset name");
    require(asset.input.at("entry") == "fragmentMain", "portable-fragment-v1 requires fragmentMain");
    const auto optimization = asset.input.at("optimization").get<std::string>();
    require(optimization == "O0" || optimization == "O2", "optimization must be O0 or O2");
    check(model::parse_schema_json(asset.input.at("schema").dump(), asset.schema), "parameter schema");
    const auto& resources = asset.input.at("resources");
    exact_keys(resources, {"image", "sampler"}, "resources");
    std::set<std::string> identities{asset.schema.id};
    for (std::size_t i = 0; i < asset.schema.field_count; ++i) identities.insert(asset.schema.fields[i].id);
    for (const auto* kind : {"image", "sampler"})
    {
        exact_keys(resources.at(kind), {"name", "id"}, "resource");
        const auto id = resources.at(kind).at("id").get<std::string>();
        require(valid_id(id) && identities.insert(id).second, "invalid or duplicate resource identity: " + id);
    }
    require(resources.at("image").at("name") == "sourceImage" &&
                resources.at("sampler").at("name") == "sourceSampler", "profile resource names are fixed");
    const bool layer = profile == model::kPortableLayerFilterProfile;
    Json expected_contract = {{"uv", "normalized-image"},
                              {"input_color", layer ? "linear-components" : "sampled-components"},
                              {"input_alpha", layer ? "premultiplied" : "straight"},
                              {"output_color", layer ? "linear-components" : "sampled-components"},
                              {"output_alpha", layer ? "premultiplied" : "straight"},
                              {"coverage", "renderer-owned"}};
    if (layer)
    {
        expected_contract["sampling"] = "transparent-zero";
        expected_contract["destination_write"] = "replace";
    }
    require(asset.input.at("contract") == expected_contract, "unsupported color/alpha/coverage contract");
    asset.source = fs::canonical(options.asset.parent_path() / relative_path(asset.input.at("source").get<std::string>()));
    require(inside(asset.source, options.asset.parent_path()) && !inside(asset.source, options.output) &&
                asset.source.extension() == ".slang",
            "source must be a .slang file inside the asset directory");
    return asset;
}

Json validate_toolchain(const Options& options)
{
    auto lock = parse_json(read_file(options.lock, model::kMaxManifestBytes), "toolchain lock");
    exact_keys(lock, {"schema", "host_profile", "slang", "native_libraries"}, "toolchain lock");
    require(lock.at("schema") == 1 && lock.at("slang").at("version") == "2026.23",
            "unsupported compiler lock version");
    const auto& native = lock.at("native_libraries");
    const auto& baseline = native.at("vcpkg_baseline");
    require((baseline == gcanvas_shaderc_build::vcpkg_baseline ||
             baseline == "b1b19307e2d2ec1eefbdb7ea069de7d4bcd31f01") &&
                native.at("spirv_cross").at("version") == "1.4.309.0" &&
                native.at("spirv_tools").at("version") == "1.4.309.0" &&
                native.at("picosha2").at("version") == "1.0.1", "unsupported native compiler dependency lock");
    const auto native_inputs = parse_json(gcanvas_shaderc_build::native_inputs_json, "compiled native inputs");
    for (const auto* dependency : {"spirv_cross", "spirv_tools", "picosha2"})
        require(native_inputs.at(dependency).at("version") == native.at(dependency).at("version"),
                std::string("native compiler input differs from toolchain lock: ") + dependency);
    const auto& files = lock.at("slang").at("files");
    require(files.is_array() && !files.empty() && files.size() <= kMaxToolFiles, "invalid Slang bundle file list");
    const auto root = options.slangc.parent_path().parent_path();
    bool found_executable = false;
    std::set<std::string> names;
    for (const auto& file : files)
    {
        exact_keys(file, {"path", "sha256"}, "Slang bundle file");
        const auto name = file.at("path").get<std::string>();
        require(names.insert(name).second, "duplicate Slang bundle file: " + name);
        const auto path = fs::canonical(root / relative_path(name));
        require(inside(path, root), "Slang bundle file escapes SDK root: " + name);
        require(hash_file(path) == file.at("sha256").get<std::string>(), "Slang bundle hash mismatch: " + name);
        found_executable |= path == options.slangc;
    }
    require(found_executable, "selected slangc is absent from toolchain lock");
    lock["gcanvas_shaderc"] = {{"asset_abi", model::kAssetAbi}, {"sha256", hash_file(options.executable)}};
    lock["native_inputs"] = native_inputs;
    return lock;
}

std::string emit_slang(const model::Schema& schema)
{
    std::ostringstream output;
    output << "// Generated from the asset parameter schema.\nstruct GCanvasParameters\n{\n";
    for (std::size_t i = 0; i < schema.field_count; ++i)
        output << "    " << model::value_type_name(schema.fields[i].type) << ' ' << schema.fields[i].name << ";\n";
    output << "};\n[[vk::binding(0, 1)]] ConstantBuffer<GCanvasParameters> materialParams;\n"
              "[[vk::binding(0, 2)]] Texture2D<float4> sourceImage;\n"
              "[[vk::binding(1, 2)]] SamplerState sourceSampler;\n";
    return output.str();
}

class StagingDirectory
{
public:
    fs::path path;
    explicit StagingDirectory(const fs::path& parent)
    {
        std::random_device random;
        std::ostringstream suffix;
        suffix << std::hex << random() << random() << random() << random();
        path = parent / (".stage-" + suffix.str());
        require(fs::create_directory(path), "cannot exclusively create compiler staging directory");
    }
    ~StagingDirectory() { std::error_code ignored; fs::remove_all(path, ignored); }
};

std::string process_output(process_t* process, bool errors)
{
    std::string result;
    std::array<char, 4096> buffer{};
    for (;;)
    {
        std::size_t count = 0;
        const int status = errors ? process_read_stderr(process, buffer.data(), buffer.size(), &count)
                                  : process_read_stdout(process, buffer.data(), buffer.size(), &count);
        require(status == SALTS_OK || status == SALTS_EOF, "cannot read compiler diagnostics");
        result.append(buffer.data(), count);
        if (status == SALTS_EOF || count == 0) return result;
    }
}

std::vector<std::string> compiler_options(const Asset& asset)
{
    return {"-entry", "fragmentMain", "-stage", "fragment", "-target", "spirv", "-profile", "sm_5_0",
            "-capability", "spirv_1_3", "-emit-spirv-directly", "-matrix-layout-row-major",
            "-" + asset.input.at("optimization").get<std::string>(), "-g0", "-line-directive-mode", "none",
            "-restrictive-capability-check", "-warnings-as-errors", "all"};
}

void invoke_slang(const Options& options, const fs::path& stage,
                  const std::vector<std::string>& arguments)
{
    std::vector<const char*> argv;
    for (const auto& argument : arguments) argv.push_back(argument.c_str());
    argv.push_back(nullptr);
    const auto program = options.slangc.u8string();
    const auto cwd = stage.u8string();
    process_options_t invocation{};
    process_options_init(&invocation);
    invocation.program = program.c_str();
    invocation.args = argv.data();
    invocation.cwd = cwd.c_str();
    invocation.timeout_ms = kCompileTimeoutMs;
    invocation.max_output_bytes = kMaxDiagnosticBytes;
    process_t* raw = nullptr;
    const int spawned = process_spawn(&invocation, &raw);
    require(spawned == SALTS_OK, "cannot start pinned slangc; Salts error " + std::to_string(spawned));
    std::unique_ptr<process_t, decltype(&process_destroy)> owner(raw, process_destroy);
    process_result_t result{};
    const int waited = process_wait(raw, &result);
    const auto diagnostics = process_output(raw, false) + process_output(raw, true);
    require(waited == SALTS_OK && result.state == SALTS_PROCESS_EXITED && result.exit_code == 0,
            "Slang compilation failed (" + std::string(process_state_name(result.state)) + ", exit " +
                std::to_string(result.exit_code) + "):\n" + diagnostics);
    require(diagnostics.empty(), "Slang emitted diagnostics for a supposedly clean asset:\n" + diagnostics);
}

void compile_slang(const Options& options, const Asset& asset, const fs::path& stage)
{
    auto arguments = compiler_options(asset);
    const std::vector<std::string> paths = {"-I", stage.u8string(), "-I", options.asset.parent_path().u8string(),
        "-o", "fragment.spv", "-reflection-json", "slang-reflection.json", "-depfile", "slang.d", asset.source.u8string()};
    arguments.insert(arguments.end(), paths.begin(), paths.end());
    invoke_slang(options, stage, arguments);
}

std::vector<fs::path> dependencies(std::string_view depfile, const fs::path& cwd)
{
    std::size_t start = std::string_view::npos;
    for (std::size_t i = 0; i + 1 < depfile.size(); ++i)
        if (depfile[i] == ':' && (depfile[i + 1] == ' ' || depfile[i + 1] == '\n' || depfile[i + 1] == '\r'))
        { start = i + 1; break; }
    require(start != std::string_view::npos, "invalid Slang Make depfile target");
    std::vector<fs::path> paths;
    std::string token;
    const auto finish = [&]() {
        if (token.empty()) return;
        require(paths.size() < kMaxDependencies, "shader import count exceeds 256");
        auto path = fs::u8path(token);
        paths.push_back(fs::canonical(path.is_absolute() ? path : cwd / path));
        token.clear();
    };
    for (std::size_t i = start; i < depfile.size(); ++i)
    {
        char c = depfile[i];
        if (c == '\\' && i + 1 < depfile.size())
        {
            const char next = depfile[i + 1];
            if (next == '\n') { ++i; continue; }
            if (next == '\r' && i + 2 < depfile.size() && depfile[i + 2] == '\n') { i += 2; continue; }
            if (next == ' ' || next == '\t' || next == '#' || next == ':' || next == '\\' || next == '$')
            { token.push_back(next); ++i; continue; }
        }
        if (c == '$' && i + 1 < depfile.size() && depfile[i + 1] == '$') { token.push_back('$'); ++i; continue; }
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') finish();
        else if (c == '#') { finish(); while (i < depfile.size() && depfile[i] != '\n') ++i; }
        else token.push_back(c);
    }
    finish();
    std::sort(paths.begin(), paths.end());
    paths.erase(std::unique(paths.begin(), paths.end()), paths.end());
    return paths;
}

Json source_identity(const Options& options, const Asset& asset, const fs::path& stage,
                     const std::vector<fs::path>& paths)
{
    std::map<std::string, std::string> sources;
    bool found_source = false, found_generated = false;
    for (const auto& path : paths)
    {
        std::string logical;
        if (path == stage / kGeneratedModule) { logical = "generated/" + std::string(kGeneratedModule); found_generated = true; }
        else
        {
            require(inside(path, options.asset.parent_path()) && !inside(path, options.output) &&
                        path.extension() == ".slang",
                    "imports must be source .slang files inside the asset directory: " + path.u8string());
            logical = "source/" + path.lexically_relative(options.asset.parent_path()).generic_u8string();
        }
        sources.emplace(logical, sha256(read_file(path)));
        found_source |= path == asset.source;
    }
    require(found_source && found_generated, "Slang depfile must include source and generated parameter module");
    sources.emplace("source/" + options.asset.filename().generic_u8string(), sha256(read_file(options.asset)));
    Json result = Json::array();
    for (const auto& source : sources) result.push_back({{"path", source.first}, {"sha256", source.second}});
    return result;
}

std::vector<std::uint32_t> spirv_words(std::string_view bytes)
{
    require(bytes.size() >= 20 && bytes.size() % sizeof(std::uint32_t) == 0, "invalid SPIR-V byte count");
    std::vector<std::uint32_t> words(bytes.size() / sizeof(std::uint32_t));
    for (std::size_t i = 0; i < words.size(); ++i)
        for (unsigned byte = 0; byte < sizeof(std::uint32_t); ++byte)
            words[i] |= std::uint32_t(static_cast<unsigned char>(bytes[i * sizeof(std::uint32_t) + byte])) << (byte * 8);
    return words;
}

void validate_slang_reflection(const Json& reflection, const Asset& asset, const model::BindingPlan& plan)
{
    require(reflection.at("version") == "1.1", "unsupported Slang reflection JSON version");
    const auto& entries = reflection.at("entryPoints");
    require(entries.size() == 1 && entries.at(0).at("name") == "fragmentMain" && entries.at(0).at("stage") == "fragment",
            "Slang final reflection must contain the selected fragment entry");
    const auto& globals = reflection.at("globalScope").at("parameters");
    require(globals.is_array() && globals.size() == 3, "Slang final reflection must contain one block/image/sampler");
    const Json* block = nullptr;
    for (const auto& global : globals)
    {
        const auto name = global.at("name").get<std::string>();
        const auto& binding = global.at("binding");
        require(binding.at("kind") == "descriptorTableSlot", "unsupported Slang resource binding kind");
        if (name == "materialParams")
        {
            require(!block && binding.at("space") == 1 && binding.at("index") == 0, "invalid Slang parameter block slot");
            block = &global.at("type");
        }
        else require((name == "sourceImage" && binding.at("space") == 2 && binding.at("index") == 0) ||
                     (name == "sourceSampler" && binding.at("space") == 2 && binding.at("index") == 1),
                     "unexpected Slang final resource: " + name);
    }
    require(block && block->at("kind") == "constantBuffer", "missing Slang constant buffer");
    const auto& fields = block->at("elementType").at("fields");
    require(fields.size() == asset.schema.field_count, "Slang schema field count differs from source schema");
    for (std::size_t i = 0; i < asset.schema.field_count; ++i)
    {
        const auto& expected = asset.schema.fields[i];
        const auto& actual = fields.at(i);
        const auto& type = actual.at("type");
        require(actual.at("name") == expected.name && actual.at("binding").at("kind") == "uniform" &&
                    actual.at("binding").at("offset") == plan.block.fields[i].offset,
                "Slang/SPIR-V semantic field or offset mismatch: " + expected.id);
        if (expected.type == model::ValueType::Float)
            require(type.at("kind") == "scalar" && type.at("scalarType") == "float32", "Slang scalar type mismatch");
        else
        {
            require(type.at("elementType").at("kind") == "scalar" && type.at("elementType").at("scalarType") == "float32",
                    "Slang vector/matrix element type mismatch");
            if (expected.type == model::ValueType::Float4x4)
                require(type.at("kind") == "matrix" && type.at("rowCount") == 4 && type.at("columnCount") == 4,
                        "Slang matrix shape mismatch");
            else require(type.at("kind") == "vector" && type.at("elementCount") == model::component_count(expected.type),
                         "Slang vector width mismatch");
        }
    }
}

std::string fingerprint(std::uint64_t value)
{
    std::ostringstream output;
    output << std::hex << std::setfill('0') << std::setw(16) << value;
    return output.str();
}

Json plan_json(const model::Schema& schema, const model::BindingPlan& plan)
{
    Json fields = Json::array();
    for (std::size_t i = 0; i < plan.block.field_count; ++i)
    {
        const auto& field = plan.block.fields[i];
        const char* major = field.matrix_major == model::MatrixMajor::Column ? "column" :
                            field.matrix_major == model::MatrixMajor::Row ? "row" : "none";
        fields.push_back({{"id", field.id}, {"offset", field.offset}, {"matrix_stride", field.matrix_stride},
                          {"matrix_major", major}, {"matrix_transposed", field.matrix_transposed}});
    }
    const auto& texture = plan.texture;
    std::uint64_t layout = 0;
    check(model::binding_fingerprint(schema, plan, layout), "binding fingerprint");
    return {{"target", model::target_name(plan.target)}, {"entry", plan.entry},
            {"layout_fingerprint", fingerprint(layout)},
            {"block", {{"name", plan.block.name}, {"size", plan.block.size}, {"set", plan.block.set},
                       {"binding", plan.block.binding}, {"fields", fields}}},
            {"texture", {{"image_id", texture.image_id}, {"sampler_id", texture.sampler_id},
                         {"image_name", texture.image_name}, {"sampler_name", texture.sampler_name},
                         {"combined_name", texture.combined_name}, {"image_set", texture.image_set},
                         {"image_binding", texture.image_binding}, {"sampler_set", texture.sampler_set},
                         {"sampler_binding", texture.sampler_binding}, {"texture_unit", texture.texture_unit}}}};
}

std::string make_escape(const fs::path& path)
{
    std::string result;
    for (char c : path.generic_u8string())
    {
        if (c == '$') result += "$$";
        else { if (c == ' ' || c == '#' || c == ':' || c == '\\') result += '\\'; result += c; }
    }
    return result;
}

void publish_file(const fs::path& staging, const fs::path& destination)
{
    fs_replace_state_t state = SALTS_FS_REPLACE_NOT_PUBLISHED;
    const int status = fs_replace_durable(staging.u8string().c_str(), destination.u8string().c_str(), &state);
    require(status == SALTS_OK && state == SALTS_FS_REPLACE_PUBLISHED_DURABLE,
            "asset publication failed for " + destination.u8string() + "; Salts status " +
                std::to_string(status) + ", publication state " + std::to_string(state));
}

void publish_asset(const Options& options, const fs::path& stage,
                   const std::map<std::string, std::string>& artifacts, Json manifest,
                   const std::vector<fs::path>& inputs, bool parameters)
{
    const auto build_key = manifest.at("build_key").get<std::string>();
    const auto generation_relative = fs::path("generations") / build_key;
    const auto generation = options.output / generation_relative;
    Json payloads = Json::object();
    for (const auto& artifact : artifacts)
    {
        payloads[artifact.first] = {{"path", (generation_relative / artifact.first).generic_u8string()},
                                   {"sha256", sha256(artifact.second)}, {"bytes", artifact.second.size()}};
        write_file(stage / artifact.first, artifact.second);
    }
    manifest["artifacts"] = std::move(payloads);
    const auto manifest_text = manifest.dump(2) + "\n";
    if (parameters)
    {
        model::AssetModel parsed;
        check(model::parse_manifest_json(manifest_text, parsed), "generated manifest");
    }
    fs::create_directories(generation.parent_path());
    if (fs::exists(generation))
    {
        for (const auto& artifact : artifacts)
            require(read_file(generation / artifact.first) == artifact.second,
                    "existing build key has different artifact bytes: " + artifact.first);
    }
    else fs::rename(stage, generation);
    fs::create_directory(stage);
    if (parameters)
    {
        const std::string forward = "#pragma once\n#include \"" +
            (generation_relative / "parameters.hpp").generic_u8string() + "\"\n";
        write_file(stage / "parameters.hpp.pending", forward);
    }
    write_file(stage / "manifest.pending", manifest_text);
    std::set<fs::path> build_dependencies{options.asset, options.slangc, options.lock, options.executable};
    for (const auto& path : inputs) if (path != stage / kGeneratedModule) build_dependencies.insert(path);
    const auto& toolchain = manifest.at("provenance").at("toolchain");
    for (const auto& file : toolchain.at("slang").at("files"))
        build_dependencies.insert(options.slangc.parent_path().parent_path() / fs::u8path(file.at("path").get<std::string>()));
    std::string depfile = make_escape(options.output / kManifest) + ':';
    for (const auto& path : build_dependencies) depfile += " " + make_escape(path);
    depfile += '\n';
    // Only the final manifest makes a complete immutable generation visible.
    write_file(options.depfile, depfile);
    if (parameters) publish_file(stage / "parameters.hpp.pending", options.output / "parameters.hpp");
    publish_file(stage / "manifest.pending", options.output / kManifest);
    std::cout << "gcanvas-shaderc: " << manifest.at("name").get<std::string>() << " " << build_key
              << " (SPIR-V 1.3, GLSL 410, ESSL 300)\n";
}

void build(const Options& options)
{
    const auto asset = load_asset(options);
    const auto toolchain = validate_toolchain(options);
    fs::create_directories(options.output);
    StagingDirectory temporary(options.output);
    const auto stage = fs::canonical(temporary.path);
    const auto module = emit_slang(asset.schema);
    write_file(stage / kGeneratedModule, module);
    compile_slang(options, asset, stage);
    const auto inputs = dependencies(read_file(stage / "slang.d"), stage);
    const auto sources = source_identity(options, asset, stage, inputs);
    const auto spirv = read_file(stage / "fragment.spv");
    const auto compiled = gcanvas::shaderc::compile_spirv(spirv_words(spirv), asset.schema,
        asset.input.at("resources").at("image").at("id").get<std::string>(),
        asset.input.at("resources").at("sampler").at("id").get<std::string>(),
        asset.input.at("profile").get<std::string>());
    const auto reflection = parse_json(read_file(stage / "slang-reflection.json"), "Slang reflection");
    validate_slang_reflection(reflection, asset, compiled.vulkan.plan);
    const auto native_header = gcanvas::shaderc::emit_native_header(asset.schema);
    Json provenance = {{"schema", 1}, {"toolchain", toolchain}, {"sources", sources},
        {"slang_options", compiler_options(asset)}, {"source", "source/" + asset.input.at("source").get<std::string>()},
        {"include_roots", {"generated", "source"}}, {"entry", "fragmentMain"}, {"specializations", Json::array()},
        {"validation", "SPV_ENV_VULKAN_1_1"}, {"spirv_cross_options", {{"glsl_version", 410}, {"essl_version", 300},
         {"enable_420pack_extension", false}, {"fragment_precision", "highp"}}},
        {"asset", asset.input}};
    const auto build_key = sha256(provenance.dump());
    std::map<std::string, std::string> artifacts = {{"fragment.spv", spirv},
        {"fragment.glsl410", compiled.glsl410.source}, {"fragment.essl300", compiled.essl300.source},
        {"slang-reflection.json", reflection.dump(2) + "\n"}, {"parameters.hpp", native_header}, {kGeneratedModule, module}};
    std::uint64_t semantic = 0;
    check(model::schema_fingerprint(asset.schema, semantic), "semantic fingerprint");
    Json manifest = {{"asset_abi", model::kAssetAbi}, {"profile", asset.input.at("profile")},
        {"name", asset.input.at("name")}, {"schema", asset.input.at("schema")}, {"contract", asset.input.at("contract")},
        {"semantic_fingerprint", fingerprint(semantic)}, {"build_key", build_key}, {"provenance", provenance},
        {"requirements", {{"vulkan", "1.1"}, {"spirv", "1.3"}, {"opengl", "4.1"}, {"opengles", "3.0"}}},
        {"interface", {{"uv_location", 0}, {"color_location", 0}, {"gl_uv", "gcanvasUV"}, {"gl_color", "gcanvasColor"}}},
        {"targets", {plan_json(asset.schema, compiled.vulkan.plan),
            plan_json(asset.schema, compiled.glsl410.plan), plan_json(asset.schema, compiled.essl300.plan)}}};
    fs::remove(stage / "slang.d");
    publish_asset(options, stage, artifacts, std::move(manifest), inputs, true);
}

std::vector<std::string> renderer_options(bool storage)
{
    return {"-entry", "vertexMain", "-stage", "vertex", "-target", "spirv", "-profile", "sm_5_0",
            "-capability", "spirv_1_3", "-emit-spirv-directly", "-matrix-layout-row-major",
            "-O2", "-g0", "-line-directive-mode", "none", "-restrictive-capability-check",
            "-warnings-as-errors", "all", storage ? "-DGCANVAS_RENDERER_VULKAN=1" : "-DGCANVAS_RENDERER_VULKAN=0"};
}

void build_renderer_vertex(const Options& options)
{
    require(options.asset.extension() == ".slang", "renderer vertex source must be a .slang file");
    const auto toolchain = validate_toolchain(options);
    fs::create_directories(options.output);
    StagingDirectory temporary(options.output);
    const auto stage = fs::canonical(temporary.path);
    std::map<std::string, std::string> artifacts;
    std::set<fs::path> inputs;
    for (const bool storage : {true, false})
    {
        const std::string base = storage ? "vertex.vulkan" : "vertex.uniform";
        auto arguments = renderer_options(storage);
        const std::vector<std::string> paths = {"-I", options.asset.parent_path().u8string(),
            "-o", base + ".spv", "-reflection-json", base + ".reflection.json",
            "-depfile", base + ".d", options.asset.u8string()};
        arguments.insert(arguments.end(), paths.begin(), paths.end());
        invoke_slang(options, stage, arguments);
        const auto dependencies_found = dependencies(read_file(stage / (base + ".d")), stage);
        inputs.insert(dependencies_found.begin(), dependencies_found.end());
        artifacts[base + ".spv"] = read_file(stage / (base + ".spv"));
        const auto reflection = parse_json(read_file(stage / (base + ".reflection.json")), "renderer reflection");
        const auto& entries = reflection.at("entryPoints");
        require(reflection.at("version") == "1.1" && entries.size() == 1U &&
                    entries[0].at("name") == "vertexMain" && entries[0].at("stage") == "vertex",
                "renderer Slang reflection has an invalid entry point");
        artifacts[base + ".reflection.json"] = reflection.dump(2) + "\n";
        fs::remove(stage / (base + ".d"));
    }
    require(inputs.count(options.asset) == 1U, "renderer depfile omitted the source");
    Json sources = Json::array();
    for (const auto& input : inputs)
    {
        require(inside(input, options.asset.parent_path()) && !inside(input, options.output) &&
                    input.extension() == ".slang", "renderer imports must stay inside the source directory");
        sources.push_back({{"path", "source/" + input.lexically_relative(options.asset.parent_path()).generic_u8string()},
                           {"sha256", sha256(read_file(input))}});
    }
    const auto compiled = gcanvas::shaderc::compile_renderer_vertex(
        spirv_words(artifacts.at("vertex.vulkan.spv")), spirv_words(artifacts.at("vertex.uniform.spv")));
    artifacts["vertex.glsl410"] = compiled.glsl410;
    artifacts["vertex.essl300"] = compiled.essl300;
    const Json provenance = {{"schema", 1}, {"toolchain", toolchain}, {"sources", sources},
        {"slang_options", {{"vulkan", renderer_options(true)}, {"uniform", renderer_options(false)}}},
        {"validation", "SPV_ENV_VULKAN_1_1"}, {"spirv_cross_options", {{"glsl_version", 410},
            {"essl_version", 300}, {"enable_420pack_extension", false}}}};
    Json manifest = {{"asset_abi", 1}, {"profile", "renderer-image-vertex-v1"},
        {"name", "gcanvas.image.vertex"}, {"build_key", sha256(provenance.dump())}, {"provenance", provenance},
        {"interface", {{"uv_location", 0}, {"gl_uv", "gcanvasUV"}, {"record_bytes", 128},
            {"vulkan_set", 0}, {"vulkan_binding", 0}, {"gl_block", "gcanvasRenderer"}, {"gl_binding", 1},
            {"vertex_index", "raw"}, {"instance_index", "raw"}}}};
    publish_asset(options, stage, artifacts, std::move(manifest), {inputs.begin(), inputs.end()}, false);
}
} // namespace

int main(int argc, char** argv)
{
    try
    {
        const auto options = parse_options(argc, argv);
        if (options.renderer_vertex) build_renderer_vertex(options);
        else build(options);
        return 0;
    }
    catch (const std::exception& error) { std::cerr << "gcanvas-shaderc: " << error.what() << '\n'; return 1; }
}
