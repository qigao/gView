import unittest

from gcanvas.sdk import contract


FREETYPE = next(port for port in contract.manifest()["overrides"] if port["name"] == "freetype")


def status(triplet, **changes):
    fields = {
        "Package": "freetype",
        "Architecture": triplet,
        "Version": FREETYPE["version"],
        "Status": "install ok installed",
        "Abi": "test-abi",
    }
    if FREETYPE["port-version"]:
        fields["Port-Version"] = str(FREETYPE["port-version"])
    fields.update(changes)
    return "\n".join(f"{name}: {value}" for name, value in fields.items())


class SdkContractTests(unittest.TestCase):
    def test_manifest_version_and_profile_components(self):
        self.assertTrue(contract.project_version())
        for profile in contract.PROFILES:
            with self.subTest(profile=profile):
                targets = set(contract.sdk_targets(profile))
                self.assertTrue(targets.isdisjoint({"gcanvas_opengl", "gcanvas_glad"}))
                self.assertTrue({
                    "gcanvas", "gcanvas_core", "gcanvas_vulkan",
                    "gcanvas_svg", "gcanvas_window", "gcanvas_font_discovery",
                    "graphlayout", "tango", "tango_test_headers",
                }.issubset(targets))
        with self.assertRaises(SystemExit):
            contract.sdk_targets("unsupported-host")

    def test_package_identity_is_bound_to_target_version_and_profile(self):
        profile = "windows-llvm-mingw-x64"
        package = dict(name="gcanvas_core", version="0.0.4", os="windows",
                       arch="x64", abi="mingw", config="sdk")
        contract.verify_package_identity(package, "gcanvas_core", "0.0.4", profile)
        for field, wrong in (("name", "gcanvas_window"), ("version", "0.0.3"),
                             ("os", "linux"), ("arch", "arm64"), ("abi", "msvc"),
                             ("config", "release")):
            with self.subTest(field=field), self.assertRaises(SystemExit):
                contract.verify_package_identity(
                    {**package, field: wrong}, "gcanvas_core", "0.0.4", profile)

    def test_window_rejects_missing_vulkan_and_transitive_opengl(self):
        package = dict(name="gcanvas_window", version=contract.project_version(), os="windows",
                       arch="x64", abi="mingw", config="sdk")
        def verify(*libs):
            contract.verify_package_identity(
                {**package, "public": {"libs": list(libs)}}, package["name"],
                package["version"], "windows-llvm-mingw-x64")

        verify("libgcanvas_vulkan.a", "glfw3dll")
        for libs in [(), ("libgcanvas_vulkan.a", "libglad.a"),
                     ("libgcanvas_vulkan.a", "libgcanvas_opengl.a")]:
            with self.subTest(libs=libs), self.assertRaises(SystemExit):
                verify(*libs)

    def test_package_identity_in_lf_and_crlf_records(self):
        triplet = "qigao-x64-windows-llvm-mingw"
        records = "\n\n".join((
            status("arm64-linux"),
            status(triplet, Feature="png", Abi="feature-abi"),
            status(triplet),
        ))
        expected = {"version": FREETYPE["version"], "port_version": FREETYPE["port-version"], "abi": "test-abi"}
        self.assertEqual(contract.freetype_identity(records, triplet), expected)
        self.assertEqual(contract.freetype_identity(records.replace("\n", "\r\n"), triplet), expected)

    def test_rejects_missing_duplicate_and_mismatched_core(self):
        triplet = "arm64-linux"
        core = status(triplet)
        invalid = (
            status("x64-linux"), core + "\n\n" + core,
            status(triplet, Version="unexpected"),
            status(triplet, **{"Port-Version": str(FREETYPE["port-version"] + 1)}),
            status(triplet, Status="install ok unpacked"),
        )
        for index, record in enumerate(invalid):
            with self.subTest(index=index), self.assertRaises(SystemExit):
                contract.freetype_identity(record, triplet)
