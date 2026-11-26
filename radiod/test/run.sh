#!/bin/sh
# Build and run kiwi_test against a ka9q-radio source tree whose radiod is built (make radiod in its src/).
#   radiod/test/run.sh <ka9q-radio tree> [seconds] [clean|loss|reconnect]   (no mode: all three, against a fake kbridge)
#   radiod/test/run.sh <ka9q-radio tree> <seconds> real <kiwi address> "<bands>" [key=value ...]   (a real one)
set -eu
here=$(cd "$(dirname "$0")" && pwd)
src=${1:?usage: run.sh <ka9q-radio tree> [seconds]}/src
[ -f "$src/filter.o" ] || { echo "build radiod first: make -C $src radiod" >&2; exit 1; }
"$here/../build.sh" "${src%/src}" >/dev/null
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
CFLAGS="-O2 -std=gnu11 -pthread -D_GNU_SOURCE=1 -isystem /usr/include/x86_64-linux-gnu/bsd -DLIBBSD_OVERLAY -iquote $src"
cc $CFLAGS -c -o "$out/kiwi_test.o" "$here/kiwi_test.c"
cc -pthread -o "$out/kiwi_test" "$out/kiwi_test.o" "$src/kiwi.o" "$src/filter.o" "$src/misc.o" "$src/config.o" \
    "$src/parse.o" "$src/sched.o" "$src/window.o" "$src/sincospif.o" -lfftw3f_threads -lfftw3f -liniparser -lbsd -lm
secs=${2:-8}
shift; [ $# -gt 0 ] && shift
if [ $# -gt 0 ]; then "$out/kiwi_test" "$secs" "$@"; exit; fi
fail=0
for mode in clean loss reconnect; do
    "$out/kiwi_test" "$secs" $mode >"$out/log" 2>&1 || fail=1
    grep -v -i "wisdom\|fftw\|mirror_alloc\|sched_set\|setpriority\|efficient blocksize\|fft.log\|^kiwi: slice [0-9]" "$out/log"
done
[ $fail = 0 ] && echo "ALL PASS" || { echo "SOME FAILED"; exit 1; }
