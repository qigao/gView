# Tango terminal UI

Tango is a C11 terminal UI library with a cell buffer, native terminal input, widgets, and an owner-thread event loop. It builds from the gCanvas root with Slate and uses SaltsBase for Unicode and threads.

Register a mouse handler with `tui_app_set_mouse_update(app, handler)` before
`tui_app_run` to receive press, release, motion and wheel events on the UI
thread. Coordinates are zero-based terminal cells. The wheel is reported as
a press with `TUI_KEY_MOUSE_WHEEL_UP` or `TUI_KEY_MOUSE_WHEEL_DOWN`.
Without a handler, mouse events continue through the original event mapper.

Restore the SaltsBase SDK if you need a fresh copy. Use `linux-clang-x64`, `linux-clang-arm64`, or `macos-clang-arm64` on the respective hosts.

```powershell
python -B gcanvas/sdk/restore_desktop_shader.py build/tango-inputs --profile windows-llvm-mingw-x64 --packages salts-base
$env:SALTS_BASE_ROOT = (Resolve-Path build/tango-inputs/salts-base).Path
slate test --preset tango-mingw --label tango
slate install --preset tango-mingw --targets tango tango_test_headers --components runtime,dev --prefix build/tango-sdk
```

Use `tango` on Linux and macOS. Linux also has `tango-asan` and `tango-tsan` presets.

Consumers import `share/slate/tango/pkg.json` and the matching SaltsBase packages `salts` and `unicode`. Tango ships in the desktop gCanvas SDK as well. `tango_test_headers` supplies internal test fixtures for the FlexUI integration suite.
