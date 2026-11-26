#!/bin/sh
# Build kiwi.so and web888.so (a Web-888's whole band), the radiod front end drivers, inside a ka9q-radio source tree (the
# radiod they are loaded into), and optionally install them next to radiod's other drivers.
#
#   radiod/build.sh /path/to/ka9q-radio            # builds ka9q-radio/src/{kiwi,web888}.so
#   radiod/build.sh /path/to/ka9q-radio install [dir]
#       ...and installs them where radiod looks for drivers: dir, default /usr/local/lib/ka9q-radio (a packaged radiod's
#       may be /usr/lib/ka9q-radio; or name the file with `library =` in the [kiwi] or [web888] section)
set -eu
here=$(cd "$(dirname "$0")" && pwd)
ka9q=${1:?usage: build.sh <ka9q-radio source tree> [install]}
src=$ka9q/src
[ -f "$src/radio.h" ] && [ -f "$src/filter.h" ] || { echo "$ka9q is not a ka9q-radio source tree" >&2; exit 1; }
cp "$here/kiwi.c" "$here/web888.c" "$here/../bridge/klanes_dec.h" "$src/"
make -C "$src" kiwi.so web888.so
if [ "${2:-}" = install ]; then
    dest=${3:-/usr/local/lib/ka9q-radio}
    sudo install -d -m 755 "$dest"
    sudo install -m 755 "$src/kiwi.so" "$src/web888.so" "$dest/"
    echo "installed $dest/kiwi.so and web888.so"
fi
