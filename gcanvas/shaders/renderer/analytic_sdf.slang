import gcanvas_abi;

struct AnalyticBatchParams {
    // x: AA feather scale (default 1.0), y: soft mask enabled (0 or 1), zw: reserved
    float4 aa_and_flags;
    // Maps physical screen pixels to Slot 3 mask UV: (sx, sy, ox, oy)
    float4 mask_uv_scale_bias;
};

[[vk::binding(1, 0)]] ConstantBuffer<AnalyticBatchParams> u_batch;
[[vk::binding(3, 0)]] Texture2D<float4> u_mask_tex;
[[vk::binding(5, 0)]] SamplerState      u_mask_samp;

struct VsInput {
    [[vk::location(0)]] float4 local_rect        : ATTR0; // (cx, cy, half_w, half_h)
    [[vk::location(1)]] float4 corner_radii      : ATTR1; // (nw, ne, se, sw)
    [[vk::location(2)]] float4 xform_linear      : ATTR2; // (m00, m01, m10, m11)
    [[vk::location(3)]] float4 xform_trans_style : ATTR3; // (tx, ty, stroke_width, blur_sigma)
    [[vk::location(4)]] float4 fill_rgba         : ATTR4; // Straight RGBA (per context.hpp fragment ABI)
    [[vk::location(5)]] float4 stroke_rgba       : ATTR5; // Straight RGBA
    uint vertex_id : SV_VulkanVertexID;
};

struct VsOutput {
    float4 sv_pos            : SV_Position;
    float2 local_p           : TEXCOORD0;
    float2 screen_px         : TEXCOORD1;
    nointerpolation float2 half_extents : TEXCOORD2;
    nointerpolation float4 radii        : TEXCOORD3;
    nointerpolation float2 stroke_blur  : TEXCOORD4;
    nointerpolation float4 fill_color   : COLOR0;
    nointerpolation float4 stroke_color : COLOR1;
};

float sdRoundBox(float2 p, float2 b, float4 r_nw_ne_se_sw) {
    float2 r_x = (p.x > 0.0) ? r_nw_ne_se_sw.yz : r_nw_ne_se_sw.xw;
    float  r   = (p.y > 0.0) ? r_x.y : r_x.x;
    float2 q   = abs(p) - b + r;
    return min(max(q.x, q.y), 0.0) + length(max(q, 0.0)) - r;
}

[shader("vertex")]
VsOutput vsMain(VsInput input) {
    const float2 kQuadCorners[4] = {
        float2(-1.0, -1.0), float2(1.0, -1.0),
        float2(-1.0,  1.0), float2(1.0,  1.0)
    };
    float2 corner = kQuadCorners[input.vertex_id & 3u];
    float2 pad = input.xform_trans_style.z * 0.5 + input.xform_trans_style.w * 3.0;
    float2 local_offset = corner * (input.local_rect.zw + pad);
    float2 local_pos    = input.local_rect.xy + local_offset;

    float2 px_pos = float2(
        dot(input.xform_linear.xy, local_pos) + input.xform_trans_style.x,
        dot(input.xform_linear.zw, local_pos) + input.xform_trans_style.y
    );

    VsOutput out_v;
    out_v.sv_pos       = pixelToNdc(px_pos);
    out_v.local_p      = local_offset;
    out_v.screen_px    = px_pos;
    out_v.half_extents = input.local_rect.zw;
    out_v.radii        = input.corner_radii;
    out_v.stroke_blur  = input.xform_trans_style.zw;
    out_v.fill_color   = input.fill_rgba;
    out_v.stroke_color = input.stroke_rgba;
    return out_v;
}

[shader("fragment")]
float4 fsMain(VsOutput input) : SV_Target {
    float dist = sdRoundBox(input.local_p, input.half_extents, input.radii);
    float aa_width = max(fwidth(dist), 1e-4) * u_batch.aa_and_flags.x;
    float sigma    = input.stroke_blur.y;

    float denom      = (sigma > 0.0) ? (sigma * 1.6 + aa_width) : aa_width;
    // A square fill gets its edge coverage from the rasterizer, including MSAA.
    float fill_cov = any(input.radii > 0.0) || sigma > 0.0 ? saturate(0.5 - dist / denom) : 1.0;
    float fill_a     = input.fill_color.a * fill_cov;
    float3 out_rgb   = input.fill_color.rgb;
    float  out_a     = fill_a;

    float half_stroke = input.stroke_blur.x * 0.5;
    if (half_stroke > 0.0) {
        float stroke_dist = abs(dist) - half_stroke;
        float stroke_cov  = saturate(0.5 - stroke_dist / aa_width);
        float stroke_a    = input.stroke_color.a * stroke_cov;
        float comb_a      = stroke_a + fill_a * (1.0 - stroke_a);
        if (comb_a > 1e-5) {
            out_rgb = (input.stroke_color.rgb * stroke_a + out_rgb * fill_a * (1.0 - stroke_a)) / comb_a;
        }
        out_a = comb_a;
    }

    if (u_batch.aa_and_flags.y > 0.5) {
        float2 mask_uv = input.screen_px * u_batch.mask_uv_scale_bias.xy + u_batch.mask_uv_scale_bias.zw;
        out_a *= u_mask_tex.SampleLevel(u_mask_samp, mask_uv, 0.0).a;
    }
    return float4(out_rgb, out_a); // Straight RGBA output
}
