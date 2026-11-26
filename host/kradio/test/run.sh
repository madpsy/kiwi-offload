#!/usr/bin/env bash
# kradio's group framing on its own (kr_framing.c), then kradio end to end against a fake kbridge (kr_test.c), twice:
# under the sanitizers (every length comes off the wire), then the optimised build as it ships.
set -uo pipefail

cd "$(dirname "$0")"
BUILD="${TMPDIR:-/tmp}/kradio-test"
mkdir -p "$BUILD"
CC=${CC:-cc}
pass=0; fail=0

run() {     # name, kradio build flags
    local name=$1; shift
    if ! $CC -std=gnu11 -Wall -Wextra "$@" -o "$BUILD/kradio-$name" ../kradio.c -lm -lrt -latomic 2>"$BUILD/build-$name.log" ||
       ! $CC -std=gnu11 -Wall -Wextra -Wno-missing-field-initializers -O2 -o "$BUILD/kr_test" kr_test.c -lm -lrt -latomic \
            2>>"$BUILD/build-$name.log"; then
        echo "FAIL $name build"; sed 's/^/    /' "$BUILD/build-$name.log" | head -20; fail=$((fail+1)); return
    fi
    if "$BUILD/kr_test" "$BUILD/kradio-$name" 8 >"$BUILD/$name.log" 2>&1; then
        echo "PASS $name ($(grep -c '^PASS ' "$BUILD/$name.log") checks)"; pass=$((pass+1))
    else
        echo "FAIL $name"; grep -E '^FAIL |ERROR|runtime error' "$BUILD/$name.log" | sed 's/^/    /' | head -10; fail=$((fail+1))
    fi
    grep -E '^(PASS|FAIL) ' "$BUILD/$name.log" | sed 's/^/    /'
}

# radiod's sharedmem driver carries its own copy of the interface: it must be this one
KA9Q=${KA9Q_RADIO:-$HOME/repos/ka9q-radio}
if [ -f "$KA9Q/src/sharedmem.h" ]; then
    if cmp -s ../sharedmem.h "$KA9Q/src/sharedmem.h"; then echo "PASS sharedmem.h matches $KA9Q/src/sharedmem.h"; pass=$((pass+1))
    else echo "FAIL sharedmem.h differs from $KA9Q/src/sharedmem.h (copy it across)"; fail=$((fail+1)); fi
fi

if ! $CC -std=gnu11 -Wall -Wextra -Wno-missing-field-initializers -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined \
        -o "$BUILD/kr_framing" kr_framing.c -lm -lrt -latomic 2>"$BUILD/build-framing.log"; then
    echo "FAIL framing build"; sed 's/^/    /' "$BUILD/build-framing.log" | head -20; fail=$((fail+1))
elif "$BUILD/kr_framing" >"$BUILD/framing.log" 2>&1; then
    echo "PASS framing ($(grep -c '^PASS ' "$BUILD/framing.log") checks)"; pass=$((pass+1))
else
    echo "FAIL framing"; grep -E '^FAIL |ERROR|runtime error' "$BUILD/framing.log" | sed 's/^/    /' | head -10; fail=$((fail+1))
fi

run sanitizers -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined
run optimised -O3

echo
echo "passed $pass, failed $fail"
[ "$fail" -eq 0 ]
