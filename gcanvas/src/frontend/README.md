# Renderer recording

`draw_list_builder.hpp` schedules path masks, covers, erosion, blur and inset
shadow samples in paint order. Desktop GL and GLES stream batches over
expanded instance ranges. Vulkan shares a mask across samples and applies
the per-batch viewport offset. Both resolve stencil state through
`../rhi/stencil_config.hpp`.

All backends use `FrameGraph2D` for pass and batch storage. Finish
recording before reading the packet. Its spans borrow the graph and the
caller's vertex or uniform storage. Reset or further recording invalidates
them. A child pass clears its target. Resuming the parent loads its color
and restores the stencil plane if the parent clip was active.

Image updates preserve previously queued samples by retaining the original
texture or binding. GL releases versions when its draw queue clears. Vulkan
retains them in the submitted frame slot until its fence or host completion.
Each simultaneously sampled legacy Vulkan version needs one free sampler
array slot. Material draws use separate descriptor sets. WebGPU retains a
bind group for each recorded binding change.

[QuadContext](quad_context.hpp) records shapes, path masks, text, textured
quads and nested opacity passes for WebGPU and Metal. WebGPU can lower
selected draws into the shared primitive stream. Metal snapshots texture
bindings and uploads the quad instances directly into a command buffer.
The Metal encoder retains those resources through completion.

## Packet submission

The GL, GLES, Vulkan and WebGPU contexts implement `BackendDevice` through
`PacketDevice`. The public factories and presentation API are unchanged.
`ContextSurface` adapts the current context for submission. The device
checks the surface size, shader generation, vertex layout and primitive
ranges before calling the backend encoder. Generation zero identifies
backend-specific pipelines. Their command indices and texture bindings
are local to the recorded frame.

`PrimitiveStream` packs ordinary axis-aligned rectangle fills (including
rounded corners) as 96-byte instances. Each ordinary MSDF glyph uses six
80-byte vertices. The stream keeps these runs in paint order with images,
path masks, strokes, shadow effects and custom materials, which use their
existing backend layouts. Pass globals occupy 48 bytes. The analytic
parameter block occupies 32 bytes. The vertex stages map top-left device
pixels to each target's clip coordinates.

The device owns sampled R8 and RGBA8 texture slots. Public images, font
atlases and render targets retain their backend lifetimes. Destroying a
slot invalidates its handle. Context loss also invalidates shader handles.
If the host cannot make the GL context current during teardown, the
renderer abandons driver names without issuing GL deletions. After an
Android EGL context loss, recreate both the context and AndroidEglHost.
Ordinary window suspension keeps the EGL context alive.
See the [mobile presentation proposal](../platform/README.md) for Android
surface replacement and the planned iOS SDK adapter.

## Built-in shaders

The production primitive pipelines use SPIR-V on Vulkan, GLSL 410 on
desktop GL, ESSL 300 on GLES and WGSL on WebGPU. The Slate target
`gcanvas_packet_shaders` verifies stage reflection and compares the
compiler output against `src/shaders/generated/packet_shaders.hpp`.
See `gcanvas-shaders/packet/manifest.json` in the shader compiler build
tree for reflection data.

After editing the renderer Slang sources, regenerate the embedded header
from the repository root with the same Slang and SPIRV-Cross executables
used by the shader compiler preset.

```text
python tools/gcanvas-shaderc/compile_renderer.py SLANGC SPIRV_CROSS gcanvas/shaders/renderer OUTPUT_DIR --update-embedded
```
