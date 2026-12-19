module gcanvas_abi;

public struct PassGlobals {
    // xy: physical target size (W, H), zw: inverse size (1/W, 1/H)
    public float4 viewport_and_inv;
    // xy: (2/W, -2/H * y_sign), zw: (-1.0, 1.0 * y_sign)
    // OpenGL default framebuffer 0 sets y_sign = -1; offscreen FBOs and Vulkan/WebGPU set y_sign = +1.
    // origin_shift_px allows local effect layers to shift (-capture_x, -capture_y) without CPU vertex rewrites.
    public float4 ndc_scale_bias;
    public float4 origin_shift_px;
};

[[vk::binding(0, 0)]]
public ConstantBuffer<PassGlobals> g_pass;

public float4 pixelToNdc(float2 pixel_pos) {
    float2 shifted = pixel_pos + g_pass.origin_shift_px.xy;
    return float4(shifted * g_pass.ndc_scale_bias.xy + g_pass.ndc_scale_bias.zw, 0.0, 1.0);
}
