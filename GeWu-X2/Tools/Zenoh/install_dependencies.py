"""Install pinned native libraries and bridges with the publisher QoS patch."""
import argparse
import hashlib
import json
import pathlib
import shutil
import urllib.request
import uuid
import zipfile

VERSION = "1.10.1"
ROOT = pathlib.Path(__file__).resolve().parents[2]
ASSETS = (
    ("zenoh-c", "x86_64-pc-windows-msvc",
     "91c7a7ae6a047e7052dde15d780205b105c0ccc3a760134be68986423468f849",
     {"bin/zenohc.dll": "Assets/Plugins/Zenoh/Windows/x86_64/zenohc.dll"}),
    ("zenoh-c", "x86_64-unknown-linux-gnu",
     "9ee0f2d732b0f3042a7e1cd3076042a2bc3ac0415587c40bc3ed7b8b62fbde11",
     {"lib/libzenohc.so": "Assets/Plugins/Zenoh/Linux/x86_64/libzenohc.so"}),
)
SOURCE_SHA256 = "2c66aec0ab999d346c17497f2a6e84600478e57a197bb8c1dc5e6dd5bbbe5c03"


def write_meta(path: pathlib.Path) -> None:
    meta = pathlib.Path(str(path) + ".meta")
    if meta.exists():
        return
    guid = uuid.uuid5(uuid.NAMESPACE_URL, "x02/" + path.relative_to(ROOT).as_posix()).hex
    content = f"fileFormatVersion: 2\nguid: {guid}\n"
    if path.is_dir():
        content += "folderAsset: yes\nDefaultImporter:\n  externalObjects: {}\n"
    elif path.suffix in (".dll", ".so"):
        windows = path.suffix == ".dll"
        editor_os, platform = ("Windows", "Win64") if windows else ("Linux", "Linux64")
        content += f"""PluginImporter:
  externalObjects: {{}}
  serializedVersion: 2
  iconMap: {{}}
  executionOrder: {{}}
  defineConstraints: []
  isPreloaded: 0
  isOverridable: 0
  isExplicitlyReferenced: 0
  validateReferences: 1
  platformData:
  - first:
      Any:
    second:
      enabled: 0
      settings: {{}}
  - first:
      Editor: Editor
    second:
      enabled: 1
      settings:
        CPU: x86_64
        OS: {editor_os}
  - first:
      Standalone: {platform}
    second:
      enabled: 1
      settings:
        CPU: x86_64
"""
    elif path.suffix == ".cs":
        content += "MonoImporter:\n  externalObjects: {}\n  serializedVersion: 2\n  defaultReferences: []\n  executionOrder: 0\n  icon: {instanceID: 0}\n"
    else:
        content += "DefaultImporter:\n  externalObjects: {}\n"
    meta.write_text(content, encoding="utf-8")


def bridge_provenance(binary: pathlib.Path, platform: str) -> dict:
    provenance = json.loads(pathlib.Path(str(binary) + ".json").read_text(encoding="utf-8"))
    patch = pathlib.Path(__file__).with_name("preserve_writer_qos.patch")
    platform_matches = (provenance.get("ubuntu") == "22.04" if platform == "linux-x86_64"
                        else provenance.get("target") == "x86_64-pc-windows-msvc")
    if (provenance.get("source_sha256") != SOURCE_SHA256 or not platform_matches
            or provenance.get("patch_sha256") != hashlib.sha256(patch.read_bytes()).hexdigest()
            or provenance.get("sha256") != hashlib.sha256(binary.read_bytes()).hexdigest()):
        raise ValueError(f"Rebuild {platform} bridge with the pinned source and QoS patch.")
    return provenance


def install(cache: pathlib.Path, linux_bridge: pathlib.Path, windows_bridge: pathlib.Path) -> None:
    bridges = [(linux_bridge, "linux-x86_64"), (windows_bridge, "windows-x86_64")]
    records = [(binary, platform, bridge_provenance(binary, platform)) for binary, platform in bridges]
    cache.mkdir(parents=True, exist_ok=True)
    manifest = {"version": VERSION, "artifacts": []}
    for project, target, digest, members in ASSETS:
        name = f"{project}-{VERSION}-{target}-standalone.zip"
        archive = cache / name
        url = f"https://github.com/eclipse-zenoh/{project}/releases/download/{VERSION}/{name}"
        if not archive.exists():
            urllib.request.urlretrieve(url, archive)
        if hashlib.sha256(archive.read_bytes()).hexdigest() != digest:
            raise ValueError(f"Official SHA256 mismatch: {archive}")
        with zipfile.ZipFile(archive) as bundle:
            for member, relative in members.items():
                destination = ROOT / relative
                destination.parent.mkdir(parents=True, exist_ok=True)
                data = bundle.read(member)
                destination.write_bytes(data)
                if destination.name == "zenoh-bridge-ros2dds":
                    destination.chmod(0o755)
                manifest["artifacts"].append({
                    "path": relative, "sha256": hashlib.sha256(data).hexdigest(),
                    "source": url, "archive_sha256": digest,
                })
    for binary, platform, provenance in records:
        name = "zenoh-bridge-ros2dds.exe" if platform == "windows-x86_64" else "zenoh-bridge-ros2dds"
        relative = f"Assets/StreamingAssets/ZenohBridge/{platform}/{name}"
        destination = ROOT / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(binary, destination)
        destination.chmod(0o755)
        manifest["artifacts"].append(dict(provenance, path=relative))
    for relative in ("Assets/Plugins/Zenoh/dependencies.json",
                     "Assets/StreamingAssets/ZenohBridge/dependencies.json"):
        (ROOT / relative).write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    for base in (ROOT / "Assets/Plugins/Zenoh", ROOT / "Assets/StreamingAssets/ZenohBridge",
                 ROOT / "Packages/com.x02.robotics.ros2-zenoh-connector/Runtime/Zenoh"):
        write_meta(base)
        for path in base.rglob("*"):
            if path.suffix != ".meta":
                write_meta(path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=pathlib.Path, required=True)
    parser.add_argument("--linux-bridge", type=pathlib.Path, required=True,
                        help="Ubuntu 22.04 build_bridge_linux.sh output (including its .json record)")
    parser.add_argument("--windows-bridge", type=pathlib.Path, required=True,
                        help="Native build_bridge_windows.ps1 output (including its .json record)")
    args = parser.parse_args()
    install(args.cache, args.linux_bridge, args.windows_bridge)
