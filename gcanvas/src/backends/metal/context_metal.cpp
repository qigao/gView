#include "metal_device.hpp"
#include "resources.hpp"
#include <limits>
#include <stb_image.h>
#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
#include "gcanvas/shader.hpp"
#endif

namespace gcanvas::metal
{
namespace
{
using namespace frontend::quad;

class MetalImage final : public Image
{
  public:
    Binding binding;

    MetalImage(const std::string &path, ImageConfig config)
    {
        _imageConfig = config;
        const bool coverage = config.channel_mapping == ImageChannelMapping::CoverageR8;
        _components = coverage ? 1 : 4;
        int channels = 0;
        std::unique_ptr<stbi_uc, decltype(&stbi_image_free)> data(
            stbi_load(path.c_str(), &_width, &_height, &channels, _components), stbi_image_free);
        if (!data || (coverage && channels != 1))
            throw std::invalid_argument("Unable to load Metal image: " + path);
        assign_pixels(data.get(), required_pixel_bytes());
        set_name(path);
    }

    MetalImage(int w, int h, int channels, const unsigned char *data, std::size_t size,
               ImageConfig config)
    {
        _width = w;
        _height = h;
        _components = channels;
        _imageConfig = config;
        assign_pixels(data, size);
    }

    void upload(Device &device)
    {
        const auto count = std::size_t(_width) * _height;
        const auto *data = _pixels.data();
        std::vector<std::uint8_t> rgba;
        if (_components != 4)
        {
            const bool mask = _imageConfig.channel_mapping == ImageChannelMapping::CoverageR8;
            rgba.resize(count * 4);
            for (std::size_t i = 0; i < count; ++i)
            {
                const auto *p = data + i * _components;
                rgba[4 * i] = mask ? 255 : p[0];
                rgba[4 * i + 1] = mask ? 255 : _components >= 2 ? p[1] : 0;
                rgba[4 * i + 2] = mask ? 255 : _components >= 3 ? p[2] : 0;
                rgba[4 * i + 3] = mask ? p[0] : 255;
            }
            data = rgba.data();
        }
        // Already recorded batches retain the old immutable texture version.
        binding = device.upload(_width, _height, data, _imageConfig);
    }
};

class MetalFont final : public Font
{
  public:
    explicit MetalFont(const std::string &path)
    {
        load_from_file(path);
    }
    MetalFont(const unsigned char *data, std::size_t size)
    {
        load_from_memory(data, size);
    }
    void uploaded()
    {
        release_atlas_pixels();
    }

  private:
    std::unique_ptr<Image> create_atlas(int w, int h, int channels,
                                        const unsigned char *data) override
    {
        ImageConfig config;
        if (channels == 1)
            config.channel_mapping = ImageChannelMapping::CoverageR8;
        return std::make_unique<MetalImage>(w, h, channels, data, std::size_t(w) * h * channels,
                                            config);
    }
};

class MetalContext final : public QuadContext
{
    Device device_;
    std::vector<Quad> quads_;
    std::vector<Binding> images_;

    bool frame_pending() const noexcept override
    {
        return device_.pending();
    }
    std::size_t retained_layers() const noexcept override
    {
        return device_.retained_layers();
    }

    void ensure_quad_capacity(std::size_t count) const override
    {
        constexpr auto max = std::numeric_limits<std::uint32_t>::max() / sizeof(Quad);
        if (count > max - quads_.size())
            throw std::length_error("Metal vertex buffer limit");
    }

    void record(Quad quad, Pipeline pipeline, std::uint32_t ref, const Image *image) override
    {
        if (scissor_.empty())
            return;
        ensure_quad_capacity(1);
        rhi::UnpackedPipelineKey key;
        key.shader.index = static_cast<std::uint16_t>(pipeline);
        rhi::DrawBatch draw;
        draw.pipeline = rhi::PipelineKey::pack(key);
        draw.stencil_reference = ref;
        draw.first_instance = static_cast<std::uint32_t>(quads_.size());
        draw.scissor = {scissor_.x0, scissor_.y0, scissor_.x1 - scissor_.x0,
                        scissor_.y1 - scissor_.y0};
        const auto previous = images_.size();
        try
        {
            if (image)
            {
                const auto &texture = static_cast<const MetalImage *>(image)->binding;
                if (images_.empty() || images_.back() != texture)
                    images_.push_back(texture);
                draw.texture_binding = static_cast<std::uint32_t>(images_.size());
            }
            quads_.push_back(quad);
            auto *last = graph_.last_batch();
            if (last && last->pipeline == draw.pipeline && last->stencil_reference == ref &&
                last->texture_binding == draw.texture_binding && last->scissor == draw.scissor)
                ++last->instance_count;
            else
                graph_.append(draw);
        }
        catch (...)
        {
            images_.resize(previous);
            quads_.resize(draw.first_instance);
            throw;
        }
    }

    void reset()
    {
        quads_.clear();
        graph_.reset();
        images_.clear();
        layer_depth_ = layer_count_ = layer_peak_ = 0;
        remove_rect_mask();
        reset_transient_path_resources();
    }

    void register_image(Image *image) override
    {
        static_cast<MetalImage *>(image)->upload(device_);
    }
    void update_image(Image *image) override
    {
        register_image(image);
    }
    void register_font(Font *font) override
    {
        register_image(&font->get_image());
        static_cast<MetalFont *>(font)->uploaded();
    }
    void prepare() override
    {
        _default_font = &create_font(default_font.data(), default_font.size());
        use_default_font();
    }

  public:
    explicit MetalContext(const CreateInfo &info)
        : QuadContext(info.metrics, info.resource_limits), device_(info)
    {
        resize_context(std::max(1, int(std::lround(_width * _metrics.dpi_scale))),
                       std::max(1, int(std::lround(_height * _metrics.dpi_scale))));
        prepare();
    }
    ~MetalContext() override
    {
        release_owned_resources();
    }
    Backend backend() const noexcept override
    {
        return Backend::Metal;
    }
    void set_vsync(bool enabled) override
    {
        device_.set_vsync(enabled);
    }
    void resize_context(int width, int height) override
    {
        if (width <= 0 || height <= 0)
            throw std::invalid_argument("Invalid Metal extent");
        if (layer_count_ || frame_pending() || !quads_.empty())
            throw std::logic_error("Resize Metal between frames");
        device_.resize(width, height);
        _width = width;
        _height = height;
        reset();
    }
    void draw_frame() override
    {
        if (layer_depth_)
            throw std::logic_error("Unbalanced Metal layer");
        if (frame_pending())
            throw std::logic_error("Present the previous Metal frame first");
        auto packet = graph_.finish({});
        packet.vertex_bytes = {reinterpret_cast<const std::uint8_t *>(quads_.data()),
                               quads_.size() * sizeof(Quad)};
        try
        {
            device_.encode(packet, images_, layer_peak_, _clear_color);
        }
        catch (...)
        {
            reset();
            throw;
        }
        reset();
    }
    void present_frame() override
    {
        device_.present();
    }
    std::vector<std::uint8_t> read_pixels() override
    {
        return device_.read_pixels();
    }
    bool take_gpu_time_ms(double &ms) noexcept override
    {
        return device_.take_gpu_time_ms(ms);
    }

    Image &create_image(const std::string &path, ImageConfig config) override
    {
        auto image = std::make_unique<MetalImage>(path, config);
        register_image(image.get());
        return own_image(std::move(image));
    }
    Image &create_image(int w, int h, int channels, const unsigned char *data, std::size_t size,
                        ImageConfig config) override
    {
        auto image = std::make_unique<MetalImage>(w, h, channels, data, size, config);
        register_image(image.get());
        return own_image(std::move(image));
    }
    Font &create_font(const std::string &path) override
    {
        auto font = std::make_unique<MetalFont>(path);
        register_font(font.get());
        return own_font(std::move(font));
    }
    Font &create_font(const unsigned char *data, std::size_t size) override
    {
        auto font = std::make_unique<MetalFont>(data, size);
        register_font(font.get());
        return own_font(std::move(font));
    }

#if defined(GCANVAS_ENABLE_SHADER_RUNTIME)
    // Vulkan/GL material assets have no MSL slice.
    void draw_image(float, float, float, float, Image &, Material &, const Transform &) override
    {
        throw std::logic_error("Metal requires an MSL material");
    }
    void draw_image(float, float, float, float, Image &, Material &, float, float, float, float,
                    const Transform &) override
    {
        throw std::logic_error("Metal requires an MSL material");
    }
    Shader &create_shader(const ShaderAsset &) override
    {
        throw std::logic_error("Metal shader assets are unsupported");
    }
    Material &create_material(Shader &) override
    {
        throw std::logic_error("Metal custom materials are unsupported");
    }
    ShaderRuntimeStats shader_runtime_stats() const override
    {
        return {};
    }
#endif
};
} // namespace

std::unique_ptr<Context> create_context(const CreateInfo &info)
{
    if (!info.layer)
        throw std::invalid_argument("Metal requires a CAMetalLayer");
    return std::make_unique<MetalContext>(info);
}
} // namespace gcanvas::metal
