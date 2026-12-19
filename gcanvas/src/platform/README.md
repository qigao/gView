# Mobile presentation for gUIkits

Android has a public EGL host. The iOS adapter currently lives in the
shared gUIKits mobile module. In the matching gUIKits checkout, start with
`gUIkits/docs/MOBILE_PORTING.md` for builds and host callbacks and
`gUIkits/docs/MOBILE_FEATURES.md` for fonts, input and background work.
The proposed host and system event APIs are documented separately in
`gUIkits/docs/MOBILE_APP_DESIGN.md` and `gUIkits/docs/MOBILE_SYSTEM_EVENTS.md`.

## One UI surface per screen

The native shell owns the view and display clock. It tells the screen session
when a surface becomes usable, changes size or disappears. Push delivery,
notification actions and power or lock changes can run with no screen.
Their handlers never create a canvas or call a graphics backend. A sleeping
screen reads the latest model and privacy decision on activation.

1. Create the presentation host, [Context](../../include/gcanvas/context.hpp),
   renderer and gUIkits application on the same owner thread, in that order.
   Destroy them in reverse order. Keep borrowed callback data alive until
   context destruction finishes.
2. Publish one viewport revision containing logical bounds, framebuffer
   pixels and scale. Skip drawing at zero extent. Use pixels for
   `resize_context` and logical dimensions plus scale for `set_metrics`.
   The Box uses the same logical dimensions. Apply the scale only once.
3. On a dirty frame the gUIkits renderer calls `draw_frame()` during
   `end_frame()`. The session calls `present_frame()` once after a successful
   submission. Complete the frame before changing surfaces. Invalidate
   queued callbacks for the old surface before releasing it.
4. Stop the clock while hidden. On return, refresh metrics, invalidate
   the Box and draw with zero elapsed time. The shell owns any privacy
   cover and keeps it in place until safe content is visible.

## Proposed video presentation boundary

The companion NanoGUI designs are `gUIkits/docs/MOBILE_SDK_DESIGN.md`
and `gUIkits/docs/CAMERA_SESSION_DESIGN.md`. The working P010 presenters
still live in gUIkits Mobile. The following is an extraction plan.

Keep one UI context per screen. An optional video layer owns its own
target and presentation queue. This permits a normal SDR interface next
to a 10-bit stream. Start with an opaque rectangular video slot beside
the UI. The native host applies geometry, clipping policy, visibility and
z-order. Keep camera selection, permission, audio, codecs, navigation and
asset ownership upstream. A decoder and a generated chart use the same
presenter without camera dependencies.

| Proposed operation | Caller supplies | Presenter guarantees |
| --- | --- | --- |
| Inspect | Backend and native display snapshot | Supported target formats, transfer functions and conversion paths. No device activation |
| Attach | Target lease and revision, pixel extent, source profile and output policy | Actual output format and transfer or a typed failure. Explicit permission is required for SDR fallback |
| Submit | Matching revision, immutable frame view, orientation, mirror and destination rectangle | Validates bounds and format before reading. Reports submitted, dropped, stale, unavailable or lost. A submission does not establish physical display time |
| Detach | Retiring target revision | Closes admission and acknowledges after all window access ends. Later submissions for this revision cannot touch the target |

Use a renderer-owned frame descriptor independent of TurboMedia and
gUIkits. Include plane lengths and byte strides, storage layout, extent,
primaries, matrix, range, transfer and a timestamp with clock identity.
Copy borrowed bytes before returning or take a documented release lease
until GPU completion. Enforce bounded in-flight storage. Never encode a
native pointer into a service payload. Reject unsupported color metadata.
The first HDR profile is video-range BT.2020 non-constant luminance P010
with HLG or PQ. Preserve source precision through sampling. For SDR
fallback, convert in linear light and report the mapped output explicitly.

Revoke the old revision before resize or layer replacement. Drain only
window access on the video owner. Do not clear or swap a revoked window.
Android must observe the detach acknowledgement before returning from
surface destruction. Never make this barrier depend on camera shutdown,
a queued UI task or a codec flush. On Apple platforms keep submitted
resources alive until command buffer completion. A video target failure
must leave the UI context usable for recovery controls.

Export a separate optional SDK target after both providers pass the
following checks. Keep the existing `Context` ABI and SDR image path.

* Build a relocated consumer with no camera, RTC or gUIkits headers.
* Compare padded and split-plane P010, adjacent 10-bit codes, BT.2020
  patches, rotation, mirroring, HLG and PQ against the gUIkits fixtures.
  Check both HDR negotiation and forced SDR on a real display.
* Replace a target during submission and inject context loss. Reject
  late work, observe no use after detach and keep the UI responsive.
* Migrate one camera and one camera-free consumer. Remove the old
  presenter only after both pass on the corresponding backend.

## Android EGL and GLES

Use [AndroidEglHost](../../include/gcanvas/platform/android_egl.hpp) with
[opengles::create_context](../../include/gcanvas/backends/opengles.hpp).
Prefer 4x MSAA. If EGL reports no matching config, retry without a sample
minimum while retaining GLES3, RGBA8, stencil8 and both surface types.
On the Android SwiftShader translator, rectangle fills use the uniform
draw path because instanced analytic fills disappear on that renderer.
For a full-resolution SurfaceView, derive each logical extent by rounding
the measured framebuffer extent divided by the view density.

On [surfaceDestroyed](https://developer.android.com/reference/android/view/SurfaceHolder.Callback#surfaceDestroyed(android.view.SurfaceHolder)),
stop all use of the window before the callback returns. Between frames,
call `suspend(context)`. The [host](android/egl_host.cpp) keeps the GLES
context current on its fallback pbuffer. Attach the replacement window
with `resume(context, window)` and remeasure. This path preserves textures
and fonts. Genuine EGL context loss requires a new host, context, renderer
and screen generation. Reconstruct content from app state. Expose a typed
failure for this case before automating retries.

## Apple presentation

The default desktop Vulkan and iOS MoltenVK builds remain available. Select a
backend when building and creating the context. Switching requires a new
context and new GPU resources.

### Native Metal on macOS

On Apple Silicon restore the desktop dependencies (including GLFW), then run

```sh
slate run --preset metal --target gcanvas_showcase -- metal
slate test --preset metal --label gcanvas
```

The Metal-only preset needs no Vulkan loader. Set
`WindowConfig::backend` to `Backend::Metal`. Set `vsync = true` for
display synchronization on macOS. The window default is false.
`Window::refresh_rate_hz()` returns the active mode of the monitor with the
largest overlap or zero when unavailable. A mode is a scheduling hint.
The compositor can present at another rate.

For the gUIkits desktop host, use `sdk-metal` with the normal `sdk`
dependencies to export both Vulkan and Metal in `gcanvas_window`. Rebuild the
SDK and consumers together after changes to the virtual `Context` interface.

### UIKit

Use [metal::create_context](../../include/gcanvas/backends/metal.hpp) on
the main thread with `CreateInfo::layer` set to `(__bridge void *)layer`.
The native view owns the `CAMetalLayer`. Use UIKit points for the viewport.
Set `contentsScale` from the view and round bounds multiplied by scale for
`drawableSize`. Submit only while active and recreate the context if the
layer changes. UIKit owns display timing. The alternative
[vulkan::Host](../../include/gcanvas/backends/vulkan.hpp) uses the same
layer with `VK_EXT_metal_surface` through MoltenVK.

Metal supports the shared quad drawing operations, stencil clips, opacity
layers, texture updates and RGBA readback. Read pixels between draw and present.
This diagnostic path waits for the GPU. Vulkan and GL custom material assets,
Gaussian layer filters, eroded shadows and inset text, image or path shadows
are outside the current Metal implementation.

### GPU samples

Poll `context.take_gpu_time_ms(ms)` after presenting. A true result consumes
one available duration in milliseconds. Metal uses the completed command
buffer. Vulkan starts tracking after the first poll and collects timestamps
when a swapchain frame slot is reused. Vulkan external targets are excluded.
No sample is returned when timing is unsupported or still pending. Neither
measurement reports physical display time.

## Validation

Extend the [Android lifecycle harness](../../tests/android/app/src/main/cpp/lifecycle_jni.cpp)
to check repeated detach and resume, stale frame callbacks and forced context
loss. On iOS exercise scale changes, backgrounding and layer replacement.
On both platforms deliver a notification action with no surface, then
activate the screen. Expect zero submissions during suspension and a fresh
frame at the current extent before revealing private content.
