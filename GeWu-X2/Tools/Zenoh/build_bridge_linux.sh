#!/usr/bin/env bash
# Build the fixed upstream bridge against Ubuntu 22.04's libc.
set -euo pipefail
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 22.04 && "$(uname -m)" == x86_64 ]] ||
    { echo 'Requires Ubuntu 22.04 x86_64.' >&2; exit 2; }
[[ $# == 2 ]] || { echo 'Usage: build_bridge_linux.sh CACHE_DIRECTORY OUTPUT_BINARY' >&2; exit 2; }
cache_directory=$(realpath -m -- "$1")
output_binary=$(realpath -m -- "$2")
version=1.10.1
source_sha256=2c66aec0ab999d346c17497f2a6e84600478e57a197bb8c1dc5e6dd5bbbe5c03
source_url="https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/archive/refs/tags/$version.tar.gz"
qos_patch="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/preserve_writer_qos.patch"
mkdir -p -- "$cache_directory" "$(dirname -- "$output_binary")"
source_archive="$cache_directory/zenoh-plugin-ros2dds-$version-source.tar.gz"
if [[ ! -f "$source_archive" ]]; then
    curl --fail --location --retry 2 "$source_url" --output "$source_archive"
fi
printf '%s  %s\n' "$source_sha256" "$source_archive" | sha256sum --check
tar -xzf "$source_archive" -C "$cache_directory"
cd "$cache_directory/zenoh-plugin-ros2dds-$version"
git init -q
git apply --check "$qos_patch"
git apply "$qos_patch"
cargo build --locked --release -p zenoh-bridge-ros2dds
install -m 755 target/release/zenoh-bridge-ros2dds "$output_binary"
"$output_binary" --version
python3 - "$output_binary" "$source_url" "$source_sha256" "$qos_patch" <<'PY'
import hashlib
import json
import pathlib
import subprocess
import sys

binary = pathlib.Path(sys.argv[1])
record = {
    "source": sys.argv[2],
    "source_sha256": sys.argv[3],
    "patch_sha256": hashlib.sha256(pathlib.Path(sys.argv[4]).read_bytes()).hexdigest(),
    "ubuntu": "22.04",
    "sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
    "rustc": subprocess.check_output(["rustc", "--version"], text=True).strip(),
    "build": "cargo build --locked --release -p zenoh-bridge-ros2dds",
}
pathlib.Path(str(binary) + ".json").write_text(json.dumps(record, indent=2) + "\n")
PY
