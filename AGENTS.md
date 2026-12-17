# Repository Guidelines

## Project Structure

- `gcanvas/` implements OpenGL, OpenGL ES, and Vulkan, with MoltenVK on macOS. Public headers are in `include/gcanvas/`, implementations and shaders are in `src/` and `shaders/`, and tests and examples have their own directories.
- `layout/` provides renderer-independent graph placement, routing, and optimization. Its public headers are in `include/graphlayout/`, with implementations in `src/`, tests in `tests/`, and benchmarks in `benchmarks/`.
- `tango/` provides the C11 terminal renderer, input, widgets, and event loop. Its public headers are in `include/`, implementation is in `src/`, and the native tests are in `tests/`.
- `tools/gcanvas-shaderc/` contains the offline shader compiler and the `gcanvas_shader_assets` generation target. Slate registers it through `moduleFiles`.

## Build and Development

Register the canvas, layout, and Tango modules in the root `slate.json`. Define targets in each module's `module.json` and use module-local `include` entries for tests and examples. Use the `$slate` skill for manifest changes.

Use Slate 0.1.28 or newer and Ninja. For canvas builds, set the toolchain and vcpkg paths in `.env`. The standard restore command is `slate exec restore-dependencies -- --triplet TRIPLET --host-triplet HOST_TRIPLET`. It uses `GCANVAS_VCPKG_INSTALLED_DIR`. [Environment example](.env.example)

Keep a separate vcpkg install root for each ABI. The LLVM-MinGW overlay triplets require `LLVM_MINGW_DEPENDENCY_TOOLCHAIN_FILE` for the target and `LLVM_MINGW_HOST_DEPENDENCY_TOOLCHAIN_FILE` for the host. Export both before restoring. These examples use an x64 build host. Desktop release and SDK presets use Vulkan by default. Restore `--x-feature=vulkan` for desktop release, adding `--x-feature=shader --x-feature=svg` for SDK builds. The separate `opengl` preset requires `--x-feature=opengl`. Supply the full feature set on each restore because vcpkg prunes packages outside the requested dependency set.

| Target triplet | Install root | Restore command |
|---|---|---|
| `x64-windows` | `GCANVAS_VCPKG_INSTALLED_DIR` | `slate exec restore-dependencies -- --triplet x64-windows --host-triplet x64-windows` |
| `qigao-x64-windows-llvm-mingw` | `GCANVAS_VCPKG_MINGW_INSTALLED_DIR` | `slate exec restore-mingw-dependencies -- --triplet qigao-x64-windows-llvm-mingw --host-triplet qigao-x64-windows-llvm-mingw --overlay-triplets PATH/TO/vcpkg-cache/triplets` |
| `qigao-arm64-windows-llvm-mingw` | `GCANVAS_VCPKG_MINGW_ARM64_INSTALLED_DIR` | `slate exec restore-mingw-arm64-dependencies -- --host-triplet qigao-x64-windows-llvm-mingw --overlay-triplets PATH/TO/vcpkg-cache/triplets` |

Build for Windows ARM64 with `slate build --preset release --platform windows-arm64`.

Run these from the root. Replace `PRESET` with a name from `slate.json`.

A preset's `config` names the product being built. Optional capabilities belong in the preset's `features`, which accumulate along `inherits`. Targets gate on `when.config` for the product and on `when.features` for every capability they need. For example, `"features": ["vulkan", "shader"]` requires both. `slate doctor` prints the resolved features.

- `slate build --preset PRESET` builds the selected configuration with Ninja.
- `slate run --preset release --target gcanvas_showcase` runs the Vulkan showcase.
- `slate test --preset PRESET --list` lists registered tests. Drop `--list` to run them.

Build the standalone layout libraries with `slate build --preset layout`. The native SDK workflow runs `slate install` to export the desktop libraries and tests the relocated SDK with Slate. Download the release archive for your platform and import each required `share/slate/<target>/pkg.json` in the consumer. The shader runtime also needs the matching SaltsBase and CMeta SDK packages. [Native SDK workflow](.github/workflows/native-sdk.yml)

Build and test Tango with `slate test --preset tango --label tango`. Use `tango-mingw` on Windows with LLVM-MinGW. Set `SALTS_BASE_ROOT` to a matching SaltsBase SDK for `salts` and `unicode`. The [Tango build guide](tango/README.md) covers SDK export.

Before a desktop shader build, run `slate exec restore-shader-sdk`. The default selects the native host profile and uses LLVM-MinGW on Windows. Pass `-- --target PROFILE` for a different target, such as `windows-msvc-x64` or `windows-llvm-mingw-arm64`. Offline shader builds also require the vcpkg `shader-compiler` feature and `slate exec restore-slang`, which selects the Slang bundle for the host.

For the Android lifecycle app, set `ANDROID_NDK_TOOLCHAIN_DIR` and `ANDROID_NDK_HOME`. Run `slate exec restore-dependencies -- --triplet x64-android --host-triplet HOST_TRIPLET --x-feature=shader` with your native host triplet, then run `slate exec restore-shader-sdk -- --target android-x64`. Gradle uses the `android-lifecycle` Slate preset to install the JNI libraries before building the APK.

## Coding Style

Use C++17, four-space indentation, and snake_case for functions and filenames. Format canvas C++ with `gcanvas/.clang-format` (Microsoft style, 100 columns). Follow the same-line brace style in `layout/`.

## Testing

Native gCanvas and GraphLayout tests import TinyTest from the SaltsBase SDK. On the first test run for a build directory, Slate uses `curl` to download the pinned SDK for the target platform and ABI, checks its SHA-256 digest, and caches it in the build directory.

Extend the standalone test executables, following names such as `layered_test.cpp`. Cover deterministic geometry and invalid inputs for layout. Restore `--x-feature=vulkan` for renderer tests. Run `slate test --preset vulkan --label gcanvas` to include the public API contract and the GPU pixel suites registered for the platform. On macOS, install MoltenVK and set `VK_DRIVER_FILES` to its driver manifest if needed. macOS registers the Vulkan pixel suite.

## Commits and Pull Requests

Follow the short, imperative subjects in the NanoGUI history, such as `fix(graphlayout): retain small root discriminants` and `feat(gcanvas): connect native Cocoa marked-text sessions to Window`. In pull requests, identify affected modules, link related issues, and include test commands and results. Attach screenshots for visible rendering changes.
