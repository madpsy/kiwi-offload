#!/usr/bin/env bash
# Make this folder's gzipped ONNX Runtime libraries from Microsoft's NuGet package (checked by its SHA-256), and print
# the libraries' SHA-256s for README.md and ../../build.rs.
set -euo pipefail
VER=1.31.1
SHA=6871ccbc97f3d5bdb4095a1dcec33aa78d56f6ed8de5980ef5fa1d9f2e7c679a
here=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
curl -fsSL -o "$tmp/ort.nupkg" "https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime/$VER/microsoft.ml.onnxruntime.$VER.nupkg"
got=$( (sha256sum "$tmp/ort.nupkg" 2>/dev/null || shasum -a 256 "$tmp/ort.nupkg") | cut -c1-64)
[ "$got" = "$SHA" ] || { echo "make.sh: the NuGet package's SHA-256 is $got, not $SHA" >&2; exit 1; }
(cd "$tmp" && unzip -q ort.nupkg 'runtimes/*/native/*onnxruntime.*' LICENSE ThirdPartyNotices.txt)
for rt in osx-arm64 linux-x64 linux-arm64 win-x64; do
  for f in "$tmp/runtimes/$rt/native/"*; do
    case "$(basename "$f")" in libonnxruntime.dylib|libonnxruntime.so|onnxruntime.dll) ;; *) continue ;; esac
    gzip -9 -n -c "$f" > "$here/onnxruntime-$VER-$rt-$(basename "$f").gz"
    echo "$rt $( (sha256sum "$f" 2>/dev/null || shasum -a 256 "$f") | cut -c1-64) $(basename "$f")"
  done
done
cp "$tmp/LICENSE" "$tmp/ThirdPartyNotices.txt" "$here/"
