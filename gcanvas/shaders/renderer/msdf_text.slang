import gcanvas_abi;

[[vk::binding(2, 0)]] Texture2D<float4> u_msdf_atlas;
[[vk::binding(4, 0)]] SamplerState      u_msdf_samp;

struct VsInput {
    [[vk::location(0)]] float4 pos_uv         : ATTR0; // (px, py, u, v)
    [[vk::location(1)]] float4 straight_rgba  : ATTR1;
    [[vk::location(2)]] float4 msdf_params    : ATTR2; // (px_range, spread_px_bias, inset_mode, 0)
    [[vk::location(3)]] float4 inset_uv_shift : ATTR3; // (du, dv, 0, 0)
    [[vk::location(4)]] float4 uv_cell_bounds : ATTR4; // (u_min, v_min, u_max, v_max) half-texel inset
};

struct FsInput {
    float4 sv_pos                          : SV_Position;
    float2 uv                              : TEXCOORD0;
    float4 straight_rgba                   : COLOR0;
    nointerpolation float4 msdf_params     : TEXCOORD1;
    nointerpolation float4 inset_uv_shift  : TEXCOORD2;
    nointerpolation float4 uv_cell_bounds  : TEXCOORD3;
};

float median3(float3 v) {
    return max(min(v.r, v.g), min(max(v.r, v.g), v.b));
}

float evalMsdfCoverage(float2 sample_uv, float px_range, float px_bias) {
    float3 msdf = u_msdf_atlas.SampleLevel(u_msdf_samp, sample_uv, 0.0).rgb;
    float sd_px = px_range * (median3(msdf) - 0.5) + px_bias;
    return saturate(sd_px + 0.5);
}

[shader("vertex")]
FsInput vsMain(VsInput input) {
    FsInput o;
    o.sv_pos         = pixelToNdc(input.pos_uv.xy);
    o.uv             = input.pos_uv.zw;
    o.straight_rgba  = input.straight_rgba;
    o.msdf_params    = input.msdf_params;
    o.inset_uv_shift = input.inset_uv_shift;
    o.uv_cell_bounds = input.uv_cell_bounds;
    return o;
}

[shader("fragment")]
float4 fsMain(FsInput input) : SV_Target {
    uint width, height;
    u_msdf_atlas.GetDimensions(width, height);
    float2 texel_range = input.msdf_params.x / max(float2(width, height), 1.0);
    float2 screen_size = 1.0 / max(fwidth(input.uv), 1e-6);
    float px_range = max(0.5 * dot(texel_range, screen_size), 1.0);
    float px_bias  = input.msdf_params.y;

    if (input.msdf_params.z < 0.5) {
        float cov = evalMsdfCoverage(input.uv, px_range, px_bias);
        return float4(input.straight_rgba.rgb, input.straight_rgba.a * cov);
    }

    // Analytic glyph-clipped inset shadow with atlas cell clamping to prevent neighbor bleed
    float src_cov = evalMsdfCoverage(input.uv, px_range, 0.0);
    if (src_cov <= 1e-4) discard;

    float2 shifted_uv = input.uv - input.inset_uv_shift.xy;
    bool inside_cell  = all(shifted_uv >= input.uv_cell_bounds.xy) &&
                        all(shifted_uv <= input.uv_cell_bounds.zw);

    float shifted_cov = inside_cell ? evalMsdfCoverage(shifted_uv, px_range, px_bias) : 0.0;
    float inset_alpha = input.straight_rgba.a * src_cov * (1.0 - shifted_cov);
    return float4(input.straight_rgba.rgb, inset_alpha);
}
