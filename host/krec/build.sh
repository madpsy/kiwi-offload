#!/usr/bin/env bash
# build.sh: build krec's and kdiversity's releases. Pick what to build; by default, whatever this machine can build.
#
#   ./build.sh [TARGET ...] [options]
#
# Targets:
#   mac        macOS: krec.app and kdiversity.app (Apple Silicon), signed with your Developer ID, each in a .dmg
#                                                                                                         (on macOS)
#   linux      Linux: a .tar.gz each: the binary and its README (krec's with the service examples)   (on Linux)
#   deb        Linux: a .deb each (/usr/bin/krec, /usr/bin/kdiversity, menu entries, icons)             (on Linux)
#   appimage   Linux: an AppImage each (one file, runs on most distributions)                         (on Linux)
#   windows    Windows: krec.exe in a .zip and an NSIS installer; kdiversity.exe in a .zip    (cross-built on Linux)
#   hpsdr      the HPSDR bridge for this Linux PC (the repository's ./build.sh hpsdr)                  (on Linux)
#   all        everything this machine can build (macOS: mac; Linux: linux deb appimage windows hpsdr)
#
# Options:
#   --notarise        mac: also notarise with Apple and staple the ticket (credentials below)
#   --remote HOST     build the Linux / Windows targets on HOST over ssh (a Linux machine with the tools: see --check
#                     there) and bring the results back here, so one machine can make the whole release
#   --publish TAG     upload everything in dist/ to the GitHub release TAG of madpsy/kiwi-offload (made if needed),
#                     with SHA256SUMS
#   --check           report which tools each target needs and which are missing, and stop
#   --version V       the version in the file names (default: krec's Cargo.toml)
#
# Results go to dist/: krec-VERSION-macos-arm64.dmg, krec-VERSION-linux-ARCH.tar.gz, krec_VERSION_ARCH.deb,
# krec-VERSION-linux-ARCH.AppImage, krec-VERSION-windows-x86_64.zip, krec-VERSION-windows-x86_64-setup.exe, the same
# for kdiversity (no installer: its .zip), and kiwi-hpsdr-bridge_ARCH (and its client).
#
# macOS signing: the first "Developer ID Application" identity in the keychain (or KREC_SIGN_ID); without one the
# app is signed ad hoc (it runs here, but Gatekeeper warns elsewhere). Notarising needs either a notarytool
# keychain profile (KREC_NOTARY_PROFILE, default "krec"; make it once, interactively, on the Mac:
#   xcrun notarytool store-credentials krec --apple-id YOU@EXAMPLE --team-id TEAMID
# ) or APPLE_ID with an app-specific password in APPLE_APP_PASSWORD_FILE (default ~/keys/app.password) and
# APPLE_TEAM_ID (default: the certificate's team).
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
cd "$here"
export PATH="$HOME/.cargo/bin:$PATH"

REPO_GH="${KREC_GH_REPO:-madpsy/kiwi-offload}"
APPIMAGETOOL_VER=1.9.1
# The decoders' neural networks (FT8's, CW's) run through Microsoft's ONNX Runtime: ko-decode/third_party/onnxruntime
# (Microsoft's libraries, gzipped, checked by their SHA-256). The build puts the target's beside krec; each package
# carries it from there, where krec looks for it (decode.rs: ort_library).
ORT_DIR="$here/ko-decode/third_party/onnxruntime"
targets=() notarise=0 remote="" publish="" check=0 version=""
while [ $# -gt 0 ]; do
  case "$1" in
    mac|linux|deb|appimage|windows|hpsdr|all) targets+=("$1") ;;
    --notarise|--notarize) notarise=1 ;;
    --remote) remote="$2"; shift ;;
    --publish) publish="$2"; shift ;;
    --check) check=1 ;;
    --version) version="$2"; shift ;;
    -h|--help) sed -n '2,36p' "$0"; exit 0 ;;
    *) echo "build.sh: unknown '$1' (see --help)" >&2; exit 2 ;;
  esac
  shift
done
os=$(uname -s)
[ -n "$version" ] || version=$(sed -n 's/^version *= *"\(.*\)"/\1/p' Cargo.toml | head -1)
[ ${#targets[@]} -gt 0 ] || targets=(all)
if [[ " ${targets[*]} " == *" all "* ]]; then
  if [ "$os" = Darwin ]; then targets=(mac); [ -n "$remote" ] && targets+=(linux deb appimage windows hpsdr)
  else targets=(linux deb appimage windows hpsdr); fi
fi
dist="$here/dist"
work="$here/target/package"
mkdir -p "$dist" "$work"

say() { printf '\n== %s\n' "$*"; }
die() { echo "build.sh: $*" >&2; exit 1; }
have() { command -v "$1" >/dev/null 2>&1; }
linux_arch() { case "$(uname -m)" in x86_64) echo x86_64 ;; aarch64|arm64) echo aarch64 ;; *) uname -m ;; esac; }

# ---- what each target needs
needs() {
  case "$1" in
    mac) echo "cargo rustup codesign iconutil sips hdiutil ditto make" ;;
    linux) echo "cargo tar gzip pkg-config make" ;;
    deb) echo "cargo dpkg-deb make" ;;
    appimage) echo "cargo curl make" ;;
    windows) echo "cargo rustup x86_64-w64-mingw32-g++ makensis zip make" ;;
    hpsdr) echo "make gcc" ;;
  esac
}
hint() {
  case "$1" in
    makensis) echo "apt install nsis" ;; x86_64-w64-mingw32-g++) echo "apt install mingw-w64" ;;
    dpkg-deb) echo "apt install dpkg" ;; zip) echo "apt install zip" ;; pkg-config) echo "apt install pkg-config libasound2-dev" ;;
    cargo|rustup) echo "https://rustup.rs" ;; codesign|iconutil|sips|hdiutil|ditto) echo "Xcode command line tools" ;;
    *) echo "your package manager" ;;
  esac
}
sha256_of() { if have sha256sum; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi; }
# ort_notices DIR: ONNX Runtime's licence and notices, with the package
ort_notices() { cp "$ORT_DIR/LICENSE" "$1/onnxruntime-LICENSE.txt"; cp "$ORT_DIR/ThirdPartyNotices.txt" "$1/onnxruntime-ThirdPartyNotices.txt"; }
# built_ort DIR NAME: the library the build put beside krec in DIR (target/.../release)
built_ort() { [ -f "$1/$2" ] || die "no $1/$2: ko-decode's build should have put ONNX Runtime there"; echo "$1/$2"; }

report() {
  local t="$1" miss=()
  for c in $(needs "$t"); do have "$c" || miss+=("$c"); done
  if [ ${#miss[@]} -eq 0 ]; then printf '  %-9s ready\n' "$t"
  else printf '  %-9s missing: %s\n' "$t" "$(for m in "${miss[@]}"; do printf '%s (%s)  ' "$m" "$(hint "$m")"; done)"; return 1; fi
}

# ---- macOS: Apple Silicon .app, signed, in a .dmg; notarised and stapled with --notarise
build_mac() {
  [ "$os" = Darwin ] || die "mac: needs macOS"
  rustup target add aarch64-apple-darwin >/dev/null
  MACOSX_DEPLOYMENT_TARGET=11.0 cargo build --release -p krec -p kdiversity --target aarch64-apple-darwin
  mac_app krec "$here/README.md"
  mac_app kdiversity "$here/kdiversity/README.md"
}
mac_app() {   # $1: the program (krec, kdiversity); $2: its README
  local p="$1" readme="$2"
  say "macOS: $p.app $version (Apple Silicon)"
  local app="$work/mac-$p/$p.app"
  rm -rf "$work/mac-$p"; mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
  cp "target/aarch64-apple-darwin/release/$p" "$app/Contents/MacOS/$p"
  mkdir -p "$app/Contents/Frameworks"
  cp "$(built_ort target/aarch64-apple-darwin/release libonnxruntime.dylib)" "$app/Contents/Frameworks/libonnxruntime.dylib"
  ort_notices "$app/Contents/Resources"
  # (krec's Info.plist, its names made the program's)
  sed -e "s/@VERSION@/$version/g" -e "s/<string>krec<\/string>/<string>$p<\/string>/g" -e "s/org\.kiwioffload\.krec/org.kiwioffload.$p/" packaging/Info.plist > "$app/Contents/Info.plist"
  local set="$work/mac-$p/$p.iconset"; mkdir -p "$set"
  for s in 16 32 128 256 512; do
    sips -z $s $s packaging/icon.png --out "$set/icon_${s}x${s}.png" >/dev/null
    sips -z $((s*2)) $((s*2)) packaging/icon.png --out "$set/icon_${s}x${s}@2x.png" >/dev/null 2>&1 || cp packaging/icon.png "$set/icon_${s}x${s}@2x.png"
  done
  iconutil -c icns "$set" -o "$app/Contents/Resources/$p.icns"
  local id="${KREC_SIGN_ID:-$(security find-identity -v -p codesigning 2>/dev/null | grep -m1 'Developer ID Application' | sed 's/.*"\(.*\)".*/\1/' || true)}"
  if [ -n "$id" ]; then
    echo "signing with: $id"
    codesign --force --timestamp --options runtime --sign "$id" "$app/Contents/Frameworks/libonnxruntime.dylib"
    codesign --force --timestamp --options runtime --sign "$id" "$app/Contents/MacOS/$p"
    codesign --force --timestamp --options runtime --sign "$id" "$app"
    codesign --verify --strict --deep "$app"
  else
    echo "no Developer ID Application identity: signing ad hoc (runs here; Gatekeeper will warn on other Macs)"
    codesign --force --sign - "$app/Contents/Frameworks/libonnxruntime.dylib"
    codesign --force --sign - "$app"
    [ $notarise = 1 ] && die "mac: --notarise needs a Developer ID Application certificate"
  fi
  if [ $notarise = 1 ]; then
    local z="$work/mac-$p/$p-notarise.zip"
    ditto -c -k --keepParent "$app" "$z"
    notary_submit "$z"
    xcrun stapler staple "$app"
  fi
  local stage="$work/mac-$p/dmg" dmg="$dist/$p-$version-macos-arm64.dmg"
  rm -rf "$stage" "$dmg"; mkdir -p "$stage"
  cp -R "$app" "$stage/"; ln -s /Applications "$stage/Applications"
  cp "$readme" "$stage/README.md"
  hdiutil create -quiet -volname "$p $version" -srcfolder "$stage" -format UDZO -fs HFS+ "$dmg"
  if [ -n "$id" ]; then codesign --force --timestamp --sign "$id" "$dmg"; fi
  if [ $notarise = 1 ]; then notary_submit "$dmg"; xcrun stapler staple "$dmg"; fi
  echo "→ $dmg"
}
notary_submit() {   # $1: a .zip or .dmg; waits for Apple's verdict and fails unless Accepted
  local f="$1" out profile="${KREC_NOTARY_PROFILE:-krec}"
  echo "notarising $(basename "$f") (this takes a few minutes)"
  if xcrun notarytool history --keychain-profile "$profile" >/dev/null 2>&1; then
    out=$(xcrun notarytool submit "$f" --keychain-profile "$profile" --wait 2>&1) || true
  else
    local pwf="${APPLE_APP_PASSWORD_FILE:-$HOME/keys/app.password}"
    [ -n "${APPLE_ID:-}" ] && [ -s "$pwf" ] || die "notarise: no keychain profile '$profile' and no APPLE_ID + $pwf (see build.sh --help)"
    local team="${APPLE_TEAM_ID:-$(security find-identity -v -p codesigning | grep -m1 'Developer ID Application' | sed 's/.*(\([A-Z0-9]*\))".*/\1/')}"
    out=$(xcrun notarytool submit "$f" --apple-id "$APPLE_ID" --team-id "$team" --password "$(cat "$pwf")" --wait 2>&1) || true
  fi
  echo "$out" | grep -E '^\s*(id|status):' || true
  echo "$out" | grep -q 'status: Accepted' || { echo "$out" >&2; die "notarise: Apple did not accept $(basename "$f")"; }
}

# ---- Linux
build_linux_bin() {
  [ "$os" = Linux ] || die "$1: needs Linux (or --remote HOST from here)"
  # (rebuilt each time: cargo knows what changed; inside || a failure would not stop the script, so checked here)
  cargo build --release -p krec -p kdiversity || die "$1: the build failed"
}
build_linux() {
  build_linux_bin linux; local a; a=$(linux_arch)
  say "Linux tarball ($a)"
  local d="$work/krec-$version-linux-$a"; rm -rf "$d"; mkdir -p "$d"
  cp target/release/krec README.md packaging/icon.png "$d/"; cp -r contrib "$d/"
  cp "$(built_ort target/release libonnxruntime.so.1)" "$d/libonnxruntime.so.1"; ort_notices "$d"
  tar -C "$work" -czf "$dist/krec-$version-linux-$a.tar.gz" "$(basename "$d")"
  echo "→ $dist/krec-$version-linux-$a.tar.gz"
  say "Linux tarball: kdiversity ($a)"
  d="$work/kdiversity-$version-linux-$a"; rm -rf "$d"; mkdir -p "$d"
  cp target/release/kdiversity kdiversity/README.md packaging/icon.png "$d/"
  cp "$(built_ort target/release libonnxruntime.so.1)" "$d/libonnxruntime.so.1"; ort_notices "$d"
  tar -C "$work" -czf "$dist/kdiversity-$version-linux-$a.tar.gz" "$(basename "$d")"
  echo "→ $dist/kdiversity-$version-linux-$a.tar.gz"
}
build_deb() {
  build_linux_bin deb; local da; da=$(dpkg --print-architecture)
  say "Debian package ($da)"
  local r="$work/deb"; rm -rf "$r"
  mkdir -p "$r/DEBIAN" "$r/usr/bin" "$r/usr/share/applications" "$r/usr/share/icons/hicolor/512x512/apps" "$r/usr/share/doc/krec/examples"
  install -m 0755 target/release/krec "$r/usr/bin/krec"
  mkdir -p "$r/usr/lib/krec"; install -m 0644 "$(built_ort target/release libonnxruntime.so.1)" "$r/usr/lib/krec/libonnxruntime.so.1"
  ort_notices "$r/usr/share/doc/krec"
  install -m 0644 packaging/krec.desktop "$r/usr/share/applications/krec.desktop"
  install -m 0644 packaging/icon.png "$r/usr/share/icons/hicolor/512x512/apps/krec.png"
  install -m 0644 README.md "$r/usr/share/doc/krec/README.md"
  install -m 0644 contrib/* "$r/usr/share/doc/krec/examples/"
  printf 'krec is part of kiwi-offload (https://github.com/%s).\nLicence: GPL-3.0-or-later.\n' "$REPO_GH" > "$r/usr/share/doc/krec/copyright"
  cat > "$r/DEBIAN/control" <<EOF
Package: krec
Version: $version
Architecture: $da
Maintainer: kiwi-offload <noreply@github.com>
Depends: libc6, libgcc-s1, libstdc++6, libasound2t64 | libasound2
Recommends: libxkbcommon0, libwayland-client0 | libx11-6, libvulkan1 | libgl1
Section: hamradio
Priority: optional
Homepage: https://github.com/$REPO_GH
Description: KiwiSDR band recorder (kiwi-offload)
 Records amateur bands from a KiwiSDR running kiwi-offload as I/Q files (KIQ or
 WAV), and plays them live or later through kweb's demodulators. A GUI, or
 headless (krec record --config NAME) as a service.
EOF
  dpkg-deb --root-owner-group --build "$r" "$dist/krec_${version}_$da.deb" >/dev/null
  echo "→ $dist/krec_${version}_$da.deb"
  say "Debian package: kdiversity ($da)"
  r="$work/deb-kdiversity"; rm -rf "$r"
  mkdir -p "$r/DEBIAN" "$r/usr/bin" "$r/usr/share/applications" "$r/usr/share/icons/hicolor/512x512/apps" "$r/usr/share/doc/kdiversity"
  install -m 0755 target/release/kdiversity "$r/usr/bin/kdiversity"
  # (its own lib folder: krec's .deb has /usr/lib/krec's)
  mkdir -p "$r/usr/lib/kdiversity"; install -m 0644 "$(built_ort target/release libonnxruntime.so.1)" "$r/usr/lib/kdiversity/libonnxruntime.so.1"
  ort_notices "$r/usr/share/doc/kdiversity"
  install -m 0644 packaging/kdiversity.desktop "$r/usr/share/applications/kdiversity.desktop"
  install -m 0644 packaging/icon.png "$r/usr/share/icons/hicolor/512x512/apps/kdiversity.png"
  install -m 0644 kdiversity/README.md "$r/usr/share/doc/kdiversity/README.md"
  printf 'kdiversity is part of kiwi-offload (https://github.com/%s).\nLicence: GPL-3.0-or-later.\n' "$REPO_GH" > "$r/usr/share/doc/kdiversity/copyright"
  cat > "$r/DEBIAN/control" <<CONTROL
Package: kdiversity
Version: $version
Architecture: $da
Maintainer: kiwi-offload <noreply@github.com>
Depends: libc6, libgcc-s1, libstdc++6, libasound2t64 | libasound2
Recommends: libxkbcommon0, libwayland-client0 | libx11-6, libvulkan1 | libgl1
Section: hamradio
Priority: optional
Homepage: https://github.com/$REPO_GH
Description: two-receiver diversity for KiwiSDRs and UberSDRs (kiwi-offload)
 Two receivers (KiwiSDRs running kiwi-offload, or UberSDRs) lined up as one:
 null an interferer, peak a station, listen to both, and decode FT8, FT4 and
 WSPR from both receivers combined signal by signal.
CONTROL
  dpkg-deb --root-owner-group --build "$r" "$dist/kdiversity_${version}_$da.deb" >/dev/null
  echo "→ $dist/kdiversity_${version}_$da.deb"
}
build_appimage() {
  build_linux_bin appimage; local a; a=$(linux_arch)
  say "AppImage ($a)"
  local tool="$HOME/.cache/krec-build/appimagetool-$APPIMAGETOOL_VER-$a.AppImage"
  if [ ! -x "$tool" ]; then
    mkdir -p "$(dirname "$tool")"
    curl -fsSL -o "$tool" "https://github.com/AppImage/appimagetool/releases/download/$APPIMAGETOOL_VER/appimagetool-$a.AppImage"
    chmod +x "$tool"
    echo "appimagetool $APPIMAGETOOL_VER: sha256 $(sha256sum "$tool" | cut -d' ' -f1)"
  fi
  local ad="$work/krec.AppDir"; rm -rf "$ad"
  mkdir -p "$ad/usr/bin" "$ad/usr/share/applications" "$ad/usr/share/icons/hicolor/512x512/apps"
  install -m 0755 target/release/krec "$ad/usr/bin/krec"
  mkdir -p "$ad/usr/lib"; install -m 0644 "$(built_ort target/release libonnxruntime.so.1)" "$ad/usr/lib/libonnxruntime.so.1"; ort_notices "$ad/usr/share"
  cp packaging/krec.desktop "$ad/krec.desktop"; cp packaging/krec.desktop "$ad/usr/share/applications/"
  cp packaging/icon.png "$ad/krec.png"; cp packaging/icon.png "$ad/.DirIcon"; cp packaging/icon.png "$ad/usr/share/icons/hicolor/512x512/apps/krec.png"
  ln -s usr/bin/krec "$ad/AppRun"
  ARCH=$a APPIMAGE_EXTRACT_AND_RUN=1 "$tool" --no-appstream "$ad" "$dist/krec-$version-linux-$a.AppImage" >/dev/null
  echo "→ $dist/krec-$version-linux-$a.AppImage"
  say "AppImage: kdiversity ($a)"
  ad="$work/kdiversity.AppDir"; rm -rf "$ad"
  mkdir -p "$ad/usr/bin" "$ad/usr/share/applications" "$ad/usr/share/icons/hicolor/512x512/apps"
  install -m 0755 target/release/kdiversity "$ad/usr/bin/kdiversity"
  mkdir -p "$ad/usr/lib"; install -m 0644 "$(built_ort target/release libonnxruntime.so.1)" "$ad/usr/lib/libonnxruntime.so.1"; ort_notices "$ad/usr/share"
  cp packaging/kdiversity.desktop "$ad/kdiversity.desktop"; cp packaging/kdiversity.desktop "$ad/usr/share/applications/"
  cp packaging/icon.png "$ad/kdiversity.png"; cp packaging/icon.png "$ad/.DirIcon"; cp packaging/icon.png "$ad/usr/share/icons/hicolor/512x512/apps/kdiversity.png"
  ln -s usr/bin/kdiversity "$ad/AppRun"
  ARCH=$a APPIMAGE_EXTRACT_AND_RUN=1 "$tool" --no-appstream "$ad" "$dist/kdiversity-$version-linux-$a.AppImage" >/dev/null
  echo "→ $dist/kdiversity-$version-linux-$a.AppImage"
}
build_windows() {
  [ "$os" = Linux ] || die "windows: cross-built on Linux (or --remote HOST from here)"
  say "Windows (x86_64)"
  rustup target add x86_64-pc-windows-gnu >/dev/null
  cargo build --release -p krec -p kdiversity --target x86_64-pc-windows-gnu
  local exe=target/x86_64-pc-windows-gnu/release/krec.exe
  if x86_64-w64-mingw32-objdump -p "$exe" | grep -qiE 'DLL Name: (libstdc|libgcc|libwinpthread)'; then die "windows: krec.exe still needs MinGW DLLs"; fi
  local d="$work/krec-$version-windows-x86_64"; rm -rf "$d"; mkdir -p "$d"
  cp "$exe" README.md packaging/icon.ico "$d/"; cp -r contrib "$d/"
  local ort; ort=$(built_ort target/x86_64-pc-windows-gnu/release onnxruntime.dll)
  cp "$ort" "$ORT_DIR"/vcruntime/*.dll "$d/"; ort_notices "$d"
  (cd "$work" && rm -f "$dist/krec-$version-windows-x86_64.zip" && zip -qr "$dist/krec-$version-windows-x86_64.zip" "$(basename "$d")")
  (cd packaging && makensis -V2 -DVERSION="$version" -DEXE="$here/$exe" -DOUT="$dist/krec-$version-windows-x86_64-setup.exe" -DORT="$here/$ort" krec.nsi)
  echo "→ $dist/krec-$version-windows-x86_64.zip"
  echo "→ $dist/krec-$version-windows-x86_64-setup.exe"
  say "Windows: kdiversity (x86_64)"
  exe=target/x86_64-pc-windows-gnu/release/kdiversity.exe
  if x86_64-w64-mingw32-objdump -p "$exe" | grep -qiE 'DLL Name: (libstdc|libgcc|libwinpthread)'; then die "windows: kdiversity.exe still needs MinGW DLLs"; fi
  d="$work/kdiversity-$version-windows-x86_64"; rm -rf "$d"; mkdir -p "$d"
  cp "$exe" kdiversity/README.md packaging/icon.ico "$d/"
  cp "$ort" "$ORT_DIR"/vcruntime/*.dll "$d/"; ort_notices "$d"
  (cd "$work" && rm -f "$dist/kdiversity-$version-windows-x86_64.zip" && zip -qr "$dist/kdiversity-$version-windows-x86_64.zip" "$(basename "$d")")
  echo "→ $dist/kdiversity-$version-windows-x86_64.zip"
}
build_hpsdr() {
  [ "$os" = Linux ] || die "hpsdr: needs Linux (or --remote HOST from here)"
  say "HPSDR bridge (repository ./build.sh hpsdr)"
  (cd "$repo" && ./build.sh hpsdr)
  cp "$repo"/build/host/kiwi-hpsdr-bridge_* "$repo"/build/host/kiwi-hpsdr-client_* "$dist/"
  ls "$dist"/kiwi-hpsdr-* | sed 's/^/→ /'
}

# ---- Linux / Windows targets on another machine
run_remote() {
  local host="$1"; shift
  say "on $host: $*"
  (cd "$repo" && { git ls-files; git ls-files --others --exclude-standard; } | grep -v '^host/krec/dist/' \
     | COPYFILE_DISABLE=1 tar --no-xattrs -czf - -T - 2>/dev/null) \
    | ssh "$host" 'rm -rf ~/krec-release && mkdir -p ~/krec-release && tar -xzf - -C ~/krec-release 2>/dev/null'
  ssh "$host" "cd ~/krec-release/host/krec && ./build.sh $* --version '$version'"
  ssh "$host" 'cd ~/krec-release/host/krec/dist && tar -czf - .' | tar -xzf - -C "$dist"
}

if [ $check = 1 ]; then
  say "what the targets need ($os)"
  rc=0; for t in "${targets[@]}"; do report "$t" || rc=1; done
  if [ "$os" = Darwin ]; then
    if security find-identity -v -p codesigning 2>/dev/null | grep -q 'Developer ID Application'; then echo "  signing   Developer ID Application certificate found"
    else echo "  signing   no Developer ID Application certificate (ad-hoc signing only)"; fi
    if xcrun notarytool history --keychain-profile "${KREC_NOTARY_PROFILE:-krec}" >/dev/null 2>&1; then echo "  notarise  keychain profile '${KREC_NOTARY_PROFILE:-krec}' works"
    elif [ -n "${APPLE_ID:-}" ] && [ -s "${APPLE_APP_PASSWORD_FILE:-$HOME/keys/app.password}" ]; then echo "  notarise  APPLE_ID and an app-specific password file"
    else echo "  notarise  no credentials (see --help)"; fi
  fi
  exit $rc
fi

remote_targets=()
for t in "${targets[@]}"; do
  case "$t" in
    mac) build_mac ;;
    linux|deb|appimage|windows|hpsdr)
      if [ "$os" != Linux ] && [ -n "$remote" ]; then remote_targets+=("$t")
      else "build_$t"; fi ;;
  esac
done
[ ${#remote_targets[@]} -gt 0 ] && run_remote "$remote" "${remote_targets[@]}"

say "dist/"
(cd "$dist" && rm -f SHA256SUMS && { sha256sum * 2>/dev/null || shasum -a 256 *; } > ../SHA256SUMS.tmp \
   && mv ../SHA256SUMS.tmp SHA256SUMS && ls -la | grep -v '^total')   # (written outside dist/: not a sum of itself)

if [ -n "$publish" ]; then
  have gh || die "publish: needs the GitHub CLI (gh)"
  say "publishing to $REPO_GH release $publish"
  gh release view "$publish" -R "$REPO_GH" >/dev/null 2>&1 \
    || gh release create "$publish" -R "$REPO_GH" --title "kiwi-offload $publish" --notes "krec $version, kdiversity $version and the HPSDR bridge."
  gh release upload "$publish" -R "$REPO_GH" --clobber "$dist"/*
fi
