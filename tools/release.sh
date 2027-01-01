#!/usr/bin/env bash
# Builds the finished program and packs it into dist/: no folders of this computer in it, and the
# Visual C++ runtime inside, so that it also starts on a PC that does not have it.
set -eo pipefail
cd "$(dirname "$0")/.."
. tools/env.sh
here=$(cygpath -w "$PWD"); crates=$(cygpath -w "$HOME/.cargo"); home=$(cygpath -w "$HOME"); mark=$(printf '\037')
export CARGO_ENCODED_RUSTFLAGS="-Ctarget-feature=+crt-static${mark}--remap-path-prefix=$home=home${mark}--remap-path-prefix=$crates=cargo${mark}--remap-path-prefix=$here=keeperwright"
# A named target keeps these flags away from the usual build
target=x86_64-pc-windows-msvc
cargo build -j 6 --release --locked -p keeperwright-app --target $target 2>&1 | tail -3
exe=$CARGO_TARGET_DIR/$target/release/keeperwright.exe
if grep -aqi "users.$(basename "$HOME")" "$exe"; then echo "the program names a folder of this computer"; exit 1; fi
if grep -aqiE "vcruntime[0-9_]+\.dll|msvcp[0-9_]+\.dll" "$exe"; then echo "the program still needs the Visual C++ runtime"; exit 1; fi
name=keeperwright-windows-x64
mkdir -p "dist/$name"
cp "$exe" LICENSE README.md THIRD-PARTY.md docs/safety.md "dist/$name/"
# Compress-Archive writes backslashes into the names, which other systems do not understand
rm -f "dist/$name.zip"
"$SYSTEMROOT/System32/tar.exe" -a -c -f "dist/$name.zip" -C dist "$name"
(cd dist && sha256sum "$name.zip" > SHA256SUMS.txt && cat SHA256SUMS.txt)
ls -la "dist/$name" dist
