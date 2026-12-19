#pragma once

namespace gcanvas::webgpu
{
    inline constexpr char canvas_shader[] = R"wgsl(
struct Quad {
    @location(0) top: vec4f,
    @location(1) bottom: vec4f,
    @location(2) uv: vec4f,
    @location(3) color: vec4f,
    @location(4) radii: vec4f,
    @location(5) shape: vec4f,
    @location(6) effect: vec4f,
}

struct Fragment {
    @builtin(position) position: vec4f,
    @location(0) unit: vec2f,
    @location(1) uv: vec2f,
    @location(2) @interpolate(flat) color: vec4f,
    @location(3) @interpolate(flat) radii: vec4f,
    @location(4) @interpolate(flat) shape: vec4f,
    @location(5) @interpolate(flat) effect: vec4f,
}

@group(0) @binding(0) var image: texture_2d<f32>;
@group(0) @binding(1) var image_sampler: sampler;

@vertex fn vertex_main(quad: Quad, @builtin(vertex_index) index: u32) -> Fragment {
    let corner = array<u32, 6>(0, 1, 2, 2, 1, 3)[index];
    let unit = vec2f(f32(corner & 1u), f32(corner >> 1u));
    let top = mix(quad.top.xy, quad.top.zw, unit.x);
    let bottom = mix(quad.bottom.xy, quad.bottom.zw, unit.x);
    let position = mix(top, bottom, unit.y);
    return Fragment(vec4f(position.x, -position.y, 0.0, 1.0), unit,
                    mix(quad.uv.xy, quad.uv.zw, unit), quad.color, quad.radii,
                    quad.shape, quad.effect);
}

fn distance_to_shape(point: vec2f, half_size: vec2f, radii: vec4f, ellipse: bool) -> f32 {
    if ellipse {
        let unit = point / half_size;
        let gradient = max(length(unit / half_size), 1.0 / max(half_size.x, half_size.y));
        return (dot(unit, unit) - 1.0) / (2.0 * gradient);
    }
    let west = select(radii.x, radii.w, point.y > 0.0);
    let east = select(radii.y, radii.z, point.y > 0.0);
    let radius = select(west, east, point.x > 0.0);
    let edge = abs(point) - half_size + radius;
    return length(max(edge, vec2f(0.0))) + min(max(edge.x, edge.y), 0.0) - radius;
}

@fragment fn fragment_main(input: Fragment) -> @location(0) vec4f {
    let pixel = textureSample(image, image_sampler, input.uv);
    // Derivatives require uniform control flow across the fragment quad.
    let uv_width = fwidth(input.uv);
    let kind = input.shape.w;
    let inset = kind >= 3.0;
    let ellipse = kind == 2.0 || kind == 4.0;
    let blur = input.effect.y;
    let half_size = max(input.shape.xy * 0.5, vec2f(0.000001));
    let padding = select(vec2f(blur), vec2f(0.0), inset);
    let point = (input.unit * 2.0 - 1.0) * (half_size + padding);
    let distance = distance_to_shape(point, half_size, input.radii, ellipse);
    let aa = max(fwidth(distance) * 0.5, 0.001);
    if kind == 0.0 {
        if input.effect.x == 3.0 {
            let sd = max(min(pixel.r, pixel.g), min(max(pixel.r, pixel.g), pixel.b));
            let tex_size = vec2f(textureDimensions(image, 0));
            let unit_range = vec2f(input.effect.y) / max(tex_size, vec2f(1.0));
            let screen_tex_size = vec2f(1.0) / max(uv_width, vec2f(1e-6));
            let screen_px_range = max(0.5 * dot(unit_range, screen_tex_size), 1.0);
            let cov = clamp(screen_px_range * (sd - 0.5) + 0.5, 0.0, 1.0);
            return vec4f(input.color.rgb, cov * input.color.a);
        }
        let tint = select(input.color.rgb, vec3f(1.0), input.effect.x == 1.0);
        let source = select(pixel.rgb, vec3f(1.0), input.effect.x == 2.0);
        return vec4f(source * tint, pixel.a * input.color.a);
    }
    let edge = max(aa, blur);
    var coverage = 1.0 - smoothstep(-edge, edge, distance);
    if inset {
        let shifted = distance_to_shape(point - input.effect.zw, half_size, input.radii,
                                        ellipse);
        coverage = (1.0 - smoothstep(-aa, aa, distance)) *
                   smoothstep(-edge, edge, shifted + input.effect.x);
    } else if input.shape.z > 0.0 {
        coverage *= smoothstep(-aa, aa, distance + input.shape.z);
    }
    let tint = select(input.color.rgb, vec3f(1.0), input.effect.x == 1.0 && !inset);
    return vec4f(pixel.rgb * tint, coverage * pixel.a * input.color.a);
}

@fragment fn composite_main(input: Fragment) -> @location(0) vec4f {
    return textureLoad(image, vec2i(input.position.xy), 0) * input.color.a;
}

// Provide a color output for render-pass compatibility. Stencil pipelines disable color writes.
@fragment fn stencil_main() -> @location(0) vec4f {
    return vec4f(0.0);
}
)wgsl";
}
