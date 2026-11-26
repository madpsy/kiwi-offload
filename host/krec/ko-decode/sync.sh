#!/usr/bin/env bash
# Copy the decoders krec builds in from their upstream repositories, at their current commits, and record which:
#
#   ubersdr_wsprd (public)   FT8, FT4, FT2, FST4W (jt9's decoders), WSPR (wsprd), FT8's neural network and its model,
#                            ONNX Runtime's C API headers                 -> vendor/wsprd, vendor/onnxruntime, models/
#   ubersdr-skimmer          the CW decoder of UberSDR's morse panel (its cw-decoder): the CW neural network reading
#                            audio as it comes, and its wide model (400-1200 Hz)       -> vendor/skimmer, models/
#
# Usage: ./sync.sh [WSPRD_REPO [SKIMMER_REPO]]   (defaults ~/repos/ubersdr_wsprd, ~/repos/ubersdr-skimmer)
# Each is pulled first. ubersdr_wsprd must have no local changes; from the skimmer only its last commit is taken (git
# show), so work not committed there is never copied.
# Then build and test (cargo test -p ko-decode), and commit vendor/ and UPSTREAM together.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
wsprd=${1:-$HOME/repos/ubersdr_wsprd}
skimmer=${2:-$HOME/repos/ubersdr-skimmer}

pull() { # a clean checkout, fast-forwarded to its remote
  local r=$1
  [ -d "$r/.git" ] || { echo "sync: $r is not a git checkout" >&2; exit 1; }
  if [ -n "$(git -C "$r" status --porcelain)" ]; then
    echo "sync: $r has local changes: commit or stash them first (only committed code is copied)" >&2; exit 1
  fi
  git -C "$r" pull --ff-only -q
}
pull "$wsprd"
[ -d "$skimmer/.git" ] || { echo "sync: $skimmer is not a git checkout" >&2; exit 1; }
git -C "$skimmer" pull --ff-only -q || echo "sync: couldn't fast-forward $skimmer: using its last commit as it is" >&2

# --- ubersdr_wsprd: every decoder source but the two programs' main()s, WSJT-X's shared memory and MSK144
rm -rf "$here/vendor/wsprd" "$here/vendor/skimmer" "$here/vendor/onnxruntime" "$here/models"
mkdir -p "$here/vendor/wsprd" "$here/vendor/skimmer" "$here/vendor/onnxruntime" "$here/models"
skip='^(jt9_main\.cpp|wsprd_main\.cpp|jt9_cli\.(cpp|h)|jt9_shm\.(cpp|h)|qt_shm\.h|msk.*)$'
for f in "$wsprd"/src/*; do
  b=$(basename "$f")
  [[ $b =~ $skip ]] && continue
  cp "$f" "$here/vendor/wsprd/"
done
cp "$wsprd"/vendor/onnxruntime/* "$here/vendor/onnxruntime/"
cp "$wsprd"/models/ft8nn-jt9.onnx "$here/models/"
cp "$wsprd"/LICENSE "$here/vendor/wsprd/LICENSE"

# --- ubersdr-skimmer (its last commit): the CW network and its stream reader. They share ft8_nn (ONNX Runtime's
# loader) with ubersdr_wsprd's copy: checked to be the same file, so one loader serves both networks.
for f in cw_nn.h cw_nn.cpp cw_nn_net.h cw_nn_net.cpp cw_nn_stream.h cw_nn_stream.cpp; do
  git -C "$skimmer" show "HEAD:src/$f" > "$here/vendor/skimmer/$f"
done
git -C "$skimmer" show HEAD:data/cw-nn-wide.onnx > "$here/models/cw-nn-wide.onnx"
git -C "$skimmer" show HEAD:LICENSE > "$here/vendor/skimmer/LICENSE"
for f in ft8_nn.h ft8_nn.cpp; do
  if ! git -C "$skimmer" show "HEAD:src/$f" | cmp -s - "$here/vendor/wsprd/$f"; then
    echo "sync: $f differs between ubersdr_wsprd and ubersdr-skimmer: the CW network needs the skimmer's; reconcile them first" >&2
    exit 1
  fi
done

{
  echo "# Where vendor/ and models/ came from (written by sync.sh: do not edit by hand)"
  echo "ubersdr_wsprd $(git -C "$wsprd" remote get-url origin) $(git -C "$wsprd" rev-parse HEAD) $(git -C "$wsprd" log -1 --format=%cs)"
  echo "ubersdr-skimmer $(git -C "$skimmer" remote get-url origin) $(git -C "$skimmer" rev-parse HEAD) $(git -C "$skimmer" log -1 --format=%cs)"
} > "$here/UPSTREAM"
echo "sync: copied $(ls "$here/vendor/wsprd" | wc -l | tr -d ' ') files from ubersdr_wsprd $(git -C "$wsprd" rev-parse --short HEAD), $(ls "$here/vendor/skimmer" | wc -l | tr -d ' ') from ubersdr-skimmer $(git -C "$skimmer" rev-parse --short HEAD)"
cat "$here/UPSTREAM"
