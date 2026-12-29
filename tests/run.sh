#!/bin/sh
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -f "$tmp/bridge" "$tmp/motion" "$tmp/callbacks.inc"; rmdir "$tmp"' EXIT
cmp ../hexapod-pico/protocol.h ../esp32_bridge/protocol.h
if [ -f ../index.html ]; then cmp ../controller/index.html ../index.html; fi
sed -n '/^#define LINK /,/^void setup()/p' ../esp32_bridge/esp32_bridge.ino | sed '$d' > "$tmp/callbacks.inc"
cxx=${CXX:-c++}
"$cxx" -std=c++17 -O2 motion.cpp -o "$tmp/motion"
"$tmp/motion"
"$cxx" -std=c++17 -O2 -include ../hexapod-pico/motion.h -I"$tmp" bridge.cpp -o "$tmp/bridge"
"$tmp/bridge"
node controller.js
