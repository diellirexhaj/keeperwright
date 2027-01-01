# Where the build goes. A shared build folder beside the project is used when there is one.
if [ -z "${CARGO_TARGET_DIR:-}" ]; then
  if [ -d ../lab/target ]; then CARGO_TARGET_DIR=$(cd ../lab/target && (pwd -W 2>/dev/null || pwd)); else CARGO_TARGET_DIR=$PWD/target; fi
fi
export CARGO_TARGET_DIR
TURN=""; [ -f ../lab/turn.sh ] && TURN="bash ../lab/turn.sh keeperwright"
