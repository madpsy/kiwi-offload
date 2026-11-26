# ONNX Runtime 1.31.1

Microsoft's ONNX Runtime library (MIT licence: LICENSE, ThirdPartyNotices.txt), which the decoders' neural networks
(FT8's and CW's) run through. These are the libraries from Microsoft's official NuGet package
`microsoft.ml.onnxruntime` 1.31.1 (nuget.org, SHA-256
`6871ccbc97f3d5bdb4095a1dcec33aa78d56f6ed8de5980ef5fa1d9f2e7c679a`), unchanged, each gzipped, so krec builds with
them from this repository alone. ko-decode's build script picks the target's, checks its SHA-256 once unpacked, and
puts it beside the program built (`cargo build`, `cargo run`, `cargo test` alike); `build.sh` puts it in each package.

| File | Unpacked | SHA-256 of the library |
|---|---|---|
| `onnxruntime-1.31.1-osx-arm64-libonnxruntime.dylib.gz` | `libonnxruntime.dylib` (macOS, Apple Silicon) | `2685dc296147c47b0dbd8e0615547b12fc0c445d158d1f374cbd0705d9626fdc` |
| `onnxruntime-1.31.1-linux-x64-libonnxruntime.so.gz` | `libonnxruntime.so.1` (Linux x86-64) | `a96f132e5eb5ca04e23a7d2fc1078fb95aa591e8d71d0f237702ece3a1e0f4ea` |
| `onnxruntime-1.31.1-linux-arm64-libonnxruntime.so.gz` | `libonnxruntime.so.1` (Linux arm64) | `7e17c55d675be73f67a218dbecb55522395f61dafb3da03ebc7ade56a4c2f813` |
| `onnxruntime-1.31.1-win-x64-onnxruntime.dll.gz` | `onnxruntime.dll` (Windows x86-64) | `cb2fa518b18356617f6f9f460c012501da2819ec7e5c1d80bd8f5de20492db0c` |

`vcruntime/`: the Visual C++ runtime the Windows library needs (Microsoft's, app-local: see its README).

`make.sh` makes these files again from the NuGet package (for another version: set it there, then update the
SHA-256s here and in ko-decode's build.rs).
