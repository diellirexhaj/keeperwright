#!/usr/bin/env bash
# Tests, clippy, release build and the measured save rates.
cd "$(dirname "$0")/.."
bash tools/build.sh clippy -j 6 --workspace --all-targets
bash tools/build.sh test -j 6 --workspace --no-fail-fast
bash tools/build.sh build -j 6 --release -p keeperwright-app -p keeperwright-engine --example measure --bin keeperwright
