"""Check the Slate module and public dependency boundaries."""

import json
from pathlib import Path
import re


ROOT = Path(__file__).resolve().parents[1]
RENDER_HEADERS = re.compile(
    r'^\s*#\s*include\s*[<"](?:gcanvas/|GL/|GLFW/|glad/|EGL/|GLES\d*/|vulkan/)',
    re.MULTILINE | re.IGNORECASE,
)


def read_manifest(path):
    return json.loads(path.read_text(encoding="utf-8"))


def module_targets(path):
    manifest = read_manifest(path)
    yield from manifest.get("targets", {}).items()
    for child in manifest.get("include", []):
        yield from module_targets(path.parent / child)
    for child in manifest.get("modules", []):
        yield from module_targets(path.parent / child / "module.json")


def dependencies(target):
    for settings in (target, *target.get("variants", [])):
        for scope in ("public", "private"):
            yield from settings.get(scope, {}).get("deps", [])
        yield from settings.get("runtimeDeps", [])


def reachable(targets, name):
    pending = list(dependencies(targets[name]))
    visited = set()
    while pending:
        dep = pending.pop()
        if dep not in visited:
            visited.add(dep)
            pending.extend(dependencies(targets.get(dep, {})))
    return visited


def check(root):
    slate = read_manifest(root / "slate.json")
    vcpkg = read_manifest(root / "vcpkg.json")
    if not {"gcanvas", "layout"}.issubset(slate["modules"]):
        yield "slate.json must register the gcanvas and layout modules"
    if slate["version"] != vcpkg["version-semver"]:
        yield "The Slate and vcpkg project versions differ"
    optimized = slate["presets"]["optimized"]
    if (optimized["cStd"], optimized["cxxStd"]) != ("c11", "c++17"):
        yield "The shared Slate preset must compile C11 and C++17"

    canvas = dict(module_targets(root / "gcanvas/module.json"))
    layout = dict(module_targets(root / "layout/module.json"))
    compiler = dict(module_targets(root / "tools/gcanvas-shaderc/module.json"))
    for name, target in layout.items():
        test = target.get("test")
        outside = set(dependencies(target)) - layout.keys()
        if test and target.get("testOnly", True):
            outside.discard("tinytest")
        if outside:
            yield f"gLayout target {name} depends on {', '.join(sorted(outside))}"
        if test and "layout" not in test.get("labels", []):
            yield f"gLayout test {name} is missing the layout label"

    targets = canvas | compiler
    backends = {"gcanvas_opengl", "gcanvas_opengles", "gcanvas_vulkan"}
    for name in sorted(backends | {"gcanvas_core"}):
        forbidden = {"gcanvas_window", *compiler}
        if name == "gcanvas_core":
            forbidden.update(backends)
        if name in targets and (invalid := reachable(targets, name) & forbidden):
            yield f"{name} crosses the renderer boundary via {', '.join(sorted(invalid))}"

    runtime = "gcanvas_shader_runtime"
    if runtime in targets and reachable(targets, runtime) & compiler.keys():
        yield "The shader runtime depends on the host compiler"
    for directory in ("include", "src"):
        for path in sorted((root / "layout" / directory).rglob("*")):
            if path.suffix in {".h", ".hpp", ".c", ".cpp"}:
                if RENDER_HEADERS.search(path.read_text(encoding="utf-8")):
                    yield f"{path.relative_to(root)} includes a renderer header"


if __name__ == "__main__":
    errors = list(check(ROOT))
    if errors:
        raise SystemExit("\n".join(errors))
    print("Repository boundaries verified")
