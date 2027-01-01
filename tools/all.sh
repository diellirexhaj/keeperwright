#!/usr/bin/env bash
# Lint, tests, release build and the measured numbers, in one turn.
cd "$(dirname "$0")/.."
. tools/env.sh
quiet() { grep -v -E '^ +(Compiling|Checking|Finished|Running)|\.\.\. ok$|^$'; }
cargo clippy -j 6 --workspace --all-targets 2>&1 | quiet
cargo test -j 6 --workspace --no-fail-fast 2>&1 | quiet
cargo build -j 6 --release -p keeperwright-app -p keeperwright-engine --examples --bins 2>&1 | quiet
"$CARGO_TARGET_DIR/release/examples/measure.exe" 6000 > docs/measured.txt
"$CARGO_TARGET_DIR/release/examples/prediction.exe" > docs/prediction.txt
"$CARGO_TARGET_DIR/release/keeperwright.exe" --script tools/pictures.txt
