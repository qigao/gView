#pragma once

namespace gcanvas::metal
{
inline constexpr char quad_shader[] = R"msl(
#include <metal_stdlib>
using namespace metal;

struct Quad {
    float4 top, bottom, uv, color, radii, shape, effect;
};
struct Varyings {
    float4 position [[position]];
    float2 unit, uv;
    float4 color, radii, shape, effect;
};

vertex Varyings quad_vertex(const device Quad *quads [[buffer(0)]],
                            uint vertexID [[vertex_id]], uint instance [[instance_id]]) {
    const uint corner[6] = {0, 1, 2, 2, 1, 3};
    uint c = corner[vertexID];
    float2 uv = float2(c & 1u, c >> 1u);
    Quad q = quads[instance];
    float2 pos = mix(mix(q.top.xy, q.top.zw, uv.x), mix(q.bottom.xy, q.bottom.zw, uv.x), uv.y);
    return {float4(pos.x, -pos.y, 0, 1), uv, mix(q.uv.xy, q.uv.zw, uv),
            q.color, q.radii, q.shape, q.effect};
}

float shape_distance(float2 p, float2 extent, float4 r, bool ellipse) {
    if (ellipse) {
        float2 v = p / extent;
        return (dot(v, v) - 1.0f) /
               (2.0f * max(length(v / extent), 1.0f / max(extent.x, extent.y)));
    }
    float radius = p.x > 0 ? (p.y > 0 ? r.z : r.y) : (p.y > 0 ? r.w : r.x);
    float2 edge = abs(p) - extent + radius;
    return length(max(edge, float2(0))) + min(max(edge.x, edge.y), 0.0f) - radius;
}

fragment float4 paint(Varyings v [[stage_in]], texture2d<float> tex [[texture(0)]],
                      sampler s [[sampler(0)]]) {
    float4 pixel = tex.sample(s, v.uv);
    float kind = v.shape.w;
    float mode = v.effect.x;
    float blur = v.effect.y;
    bool inset = kind >= 3.0f;
    bool ellipse = kind == 2.0f || kind == 4.0f;
    float2 extent = max(v.shape.xy * 0.5f, float2(1e-6f));
    float2 point = (v.unit * 2.0f - 1.0f) * (extent + (inset ? 0.0f : blur));
    float d = shape_distance(point, extent, v.radii, ellipse);
    float aa = max(fwidth(d) * 0.5f, 0.001f);
    float2 uvWidth = max(fwidth(v.uv), float2(1e-6f));
    if (kind == 0 && mode == 3) {
        float sd = max(min(pixel.r, pixel.g), min(max(pixel.r, pixel.g), pixel.b));
        float2 size = float2(tex.get_width(), tex.get_height());
        float range = max(0.5f * dot(float2(blur) / size, 1.0f / uvWidth), 1.0f);
        return float4(v.color.rgb, saturate(range * (sd - 0.5f) + 0.5f) * v.color.a);
    }
    float coverage = 1.0f;
    if (kind != 0) {
        float edge = max(aa, blur);
        coverage = 1.0f - smoothstep(-edge, edge, d);
        if (inset) {
            float shifted = shape_distance(point - v.effect.zw, extent, v.radii, ellipse);
            coverage = (1.0f - smoothstep(-aa, aa, d)) * smoothstep(-edge, edge, shifted + mode);
        } else if (v.shape.z > 0) {
            coverage *= smoothstep(-aa, aa, d + v.shape.z);
        }
    }
    float3 tint = mode == 1 && !inset ? float3(1) : v.color.rgb;
    float3 rgb = kind == 0 && mode == 2 ? float3(1) : pixel.rgb;
    return float4(rgb * tint, coverage * pixel.a * v.color.a);
}

fragment float4 composite(Varyings v [[stage_in]], texture2d<float, access::read> tex [[texture(0)]]) {
    return tex.read(uint2(v.position.xy)) * v.color.a;
}
)msl";
} // namespace gcanvas::metal
