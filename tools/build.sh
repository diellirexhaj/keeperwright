#!/usr/bin/env bash
# Builds in the shared folder, one heavy job at a time. Shows only what is wrong.
cd "$(dirname "$0")/.."
. tools/env.sh
$TURN cargo "$@" 2>&1 | grep -v -E '^ +(Compiling|Adding|Downloaded|Downloading|Locking|Updating)|\.\.\. ok$'
exit ${PIPESTATUS[0]}
