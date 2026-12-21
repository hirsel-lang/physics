#!/bin/sh
# Run the character-step bench in release mode: bench/run.sh [HIRSEL] [WORKSPACE_DIR]
# The package and the bench are copied into a scratch workspace, which is removed afterwards.
set -eu
HIRSEL=${1:-hirsel}
HERE=$(cd "$(dirname "$0")" && pwd)
WS=${2:-$(mktemp -d)}
rm -rf "$WS"
mkdir -p "$WS/physics" "$WS/bench"
cp "$HERE"/../*.hirsel "$HERE/../hirsel.hdata" "$HERE/../hirsel.lock" "$WS/physics/"
cp "$HERE/physics_bench.hirsel" "$HERE/hirsel.hdata" "$WS/bench/"
sed -i.bak 's#path: "\.\."#path: "../physics"#' "$WS/bench/hirsel.hdata"
echo 'pkg_v1.Workspace(members: ["physics", "bench"])' > "$WS/hirsel.hdata"
(cd "$WS/bench" && "$HIRSEL" lock . >/dev/null && "$HIRSEL" run . --release --grant Clock --grant Stdout)
rm -rf "$WS"
