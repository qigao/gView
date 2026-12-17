"""Prepare the published SaltsBase and CMeta inputs for the desktop shader SDK."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile
from tempfile import TemporaryDirectory

# Match the SaltsBase and CMeta pair used by the Toad 0.1.6 SDK.
INPUTS = {
    "salts-base": (
        "0.1.17",
        {
            "windows-llvm-mingw-x64": "7caeef823397cbf673e811c51a4730246fc535dea6984e22fa0fa5187076fc89",
            "windows-llvm-mingw-arm64": "996f39271613c354ffa0744c22eca77491083c675f0b6fb7551ea558ca51a483",
            "windows-msvc-x64": "b130f334a78db78cd008e483413169d93cbe418b94d0f6bd1e8779694e41e023",
            "linux-clang-x64": "748dbec6d83ac5dbe9d693527232d865a2c297f7ad6f6925f31c955820ca280e",
            "linux-clang-arm64": "8f9dd2c9455c512b749c1d9c9e4ef44445b254bf1987f8afea0d046f81175d82",
            "macos-clang-arm64": "f704d82967a52072437a4370ecc8ed2942dd65f11bc26af7dd88d660435e7764",
        },
    ),
    "cmeta": (
        "0.1.15",
        {
            "windows-llvm-mingw-x64": "8f69a6c676e1baaf7cc1aece17f0b377bb0f1a0e90a505905613f1b2da47fb3c",
            "windows-llvm-mingw-arm64": "c48ecd84a83b36059dd85ee4c19476ba6d1042f5f4b0d0927f9dfe4efb26b89d",
            "windows-msvc-x64": "39b49f5c517faea0f81f58bb10966a93200217524bdd8310a932521749cb73ed",
            "linux-clang-x64": "44bd9a82d5fe4b06ff7d2bc03585641ae9c40c24f29889653ad4eb6219a2dc36",
            "linux-clang-arm64": "0141bed5c861aaa8bf0a7d4f0a89851fe8505b3463bba244544dbd2d5381a014",
            "macos-clang-arm64": "4d9215b696d8d020bc45e5ff4bc1a30759001de0a8347212707716f99f1096df",
        },
    ),
}

PROFILES = tuple(INPUTS["salts-base"][1])


def dependency_identity(profile):
    return {
        name: {"version": version, "sha256": digests[profile]}
        for name, (version, digests) in INPUTS.items()
    }


def extract_sdk(directory, destination, name, profile, identity):
    version = identity["version"]
    archive = directory / f"{name}-{version}-{profile}.tar"
    url = f"https://github.com/qigao/{name}/releases/download/v{version}/{archive.name}"
    subprocess.run(["curl", "--fail", "--location", "--silent", "--show-error",
                    "--retry", "2", "--output", str(archive), url], check=True)
    with archive.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != identity["sha256"]:
            raise SystemExit(f"Published {name} SDK checksum mismatch")
    with tarfile.open(archive) as stream:
        stream.extractall(destination, filter="data")


def restore(output, profile, packages=tuple(INPUTS)):
    identity = dependency_identity(profile)
    identity = {name: identity[name] for name in packages}
    receipt = output / "shader-sdk-inputs.json"
    if output.exists():
        if json.loads(receipt.read_text(encoding="utf-8")) != identity:
            raise SystemExit(f"Unexpected shader dependencies at {output}")
        return

    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temporary:
        directory = Path(temporary)
        prefix = directory / "prefix"
        for name, package in identity.items():
            extract_sdk(directory, prefix / name, name, profile, package)
        (prefix / receipt.name).write_text(json.dumps(identity, indent=2) + "\n", encoding="utf-8")
        prefix.rename(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--profile", required=True, choices=PROFILES)
    parser.add_argument("--packages", nargs="+", choices=INPUTS, default=tuple(INPUTS))
    args = parser.parse_args()
    restore(args.output.resolve(), args.profile, args.packages)
