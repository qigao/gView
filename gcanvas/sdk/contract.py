"""Canonical native desktop SDK identity shared by packaging and publication."""

import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]

PROFILES = {
    "windows-llvm-mingw-x64": "qigao-x64-windows-llvm-mingw",
    "linux-clang-x64": "x64-linux",
    "linux-clang-arm64": "arm64-linux",
    "macos-clang-arm64": "arm64-osx",
}
CANVAS_TARGETS = (
    "gcanvas", "gcanvas_core", "gcanvas_vulkan",
    "gcanvas_svg", "gcanvas_window", "gcanvas_font_discovery",
    "gcanvas_shader_runtime", "gcanvas_shader_model",
)
TANGO_TARGETS = ("tango", "tango_test_headers")
HEADER_ONLY_TARGETS = {"gcanvas", "tango_test_headers"}


def sdk_targets(profile):
    if profile not in PROFILES:
        raise SystemExit(f"Unsupported native SDK profile: {profile}")
    layout = json.loads((ROOT / "layout/module.json").read_text(encoding="utf-8"))
    return [*CANVAS_TARGETS, *TANGO_TARGETS,
            *(name for name, target in layout["targets"].items() if "install" in target)]


def sdk_archive(version, profile, commit):
    return f"gView-{version}-slate-{profile}-{commit[:12]}.tar"


def sdk_package_path(target):
    return f"share/slate/{target}/pkg.json"


def verify_package_identity(package, target, version, profile):
    os_name, *_, arch = profile.split("-")
    abi = "mingw" if os_name == "windows" else os_name
    actual = tuple(package.get(key) for key in ("name", "version", "os", "arch", "abi", "config"))
    if actual != (target, version, os_name, arch, abi, "sdk"):
        raise SystemExit(f"Wrong Slate package identity for {target} on {profile}: {actual}")
    if target == "gcanvas_window":
        libs = [lib.lower() for lib in package.get("public", {}).get("libs", [])]
        if not any("gcanvas_vulkan" in lib for lib in libs) or any(
                "gcanvas_opengl" in lib or "glad" in lib for lib in libs):
            raise SystemExit("Desktop window SDK requires a Vulkan-only backend")


def manifest():
    return json.loads((ROOT / "vcpkg.json").read_text(encoding="utf-8"))


def project_version():
    version = json.loads((ROOT / "slate.json").read_text(encoding="utf-8"))["version"]
    if manifest()["version-semver"] != version:
        raise SystemExit("The Slate and vcpkg project versions differ")
    return version


def freetype_identity(status, triplet):
    """Read the producer's installed core package identity, not a version guess."""
    expected = next(p for p in manifest()["overrides"] if p["name"] == "freetype")
    cores = []
    for paragraph in status.replace("\r\n", "\n").split("\n\n"):
        fields = dict(
            line.split(": ", 1) for line in paragraph.splitlines()
            if line and not line[0].isspace() and ": " in line
        )
        if (fields.get("Package") == "freetype"
                and fields.get("Architecture") == triplet
                and "Feature" not in fields
                and fields.get("Status") == "install ok installed"):
            cores.append(fields)
    if len(cores) != 1:
        raise SystemExit(f"Expected one installed FreeType core package for {triplet}")
    core = cores[0]
    actual = {"version": core["Version"],
              "port_version": int(core.get("Port-Version", "0")),
              "abi": core["Abi"]}
    if (actual["version"] != expected["version"]
            or actual["port_version"] != expected["port-version"]
            or not actual["abi"]):
        raise SystemExit(f"FreeType dependency identity mismatch: {actual}")
    return actual
