#!/usr/bin/env bash
# Builds the finished program without the folders of this computer in it, and packs it into dist/.
set -e
cd "$(dirname "$0")/.."
. tools/env.sh
here=$(cygpath -w "$PWD"); crates=$(cygpath -w "$HOME/.cargo"); home=$(cygpath -w "$HOME"); mark=$(printf '\037')
export CARGO_ENCODED_RUSTFLAGS="--remap-path-prefix=$home=home${mark}--remap-path-prefix=$crates=cargo${mark}--remap-path-prefix=$here=keeperwright"
cargo build -j 6 --release -p keeperwright-app 2>&1 | tail -3
exe=$CARGO_TARGET_DIR/release/keeperwright.exe
if grep -aqi "users.$(basename "$HOME")" "$exe"; then echo "the program names a folder of this computer"; exit 1; fi
out=dist/keeperwright-windows-x64
mkdir -p "$out"
cp "$exe" LICENSE README.md THIRD-PARTY.md docs/safety.md "$out/"
powershell -NoProfile -Command "Compress-Archive -Force -Path '$out' -DestinationPath '$out.zip'"
ls -la "$out" dist
