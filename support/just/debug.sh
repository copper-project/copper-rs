# Sourced by examples that record a short simulation before serving a replay.
set -euo pipefail
export CARGO_PROFILE_DEV_DEBUG="${CARGO_PROFILE_DEV_DEBUG:-0}"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$PWD/../../target}"
bin="$CARGO_TARGET_DIR/debug"

prepare_recording() {
    local simulator=$1
    root=$2
    if [[ -z "$root" ]]; then
        local run
        run=$(mktemp -d "$CARGO_TARGET_DIR/debug-recording.XXXXXXXX")
        root="$run/logs"
        echo "Recording the simulated system in $root…"
        "$bin/$simulator" --record-system "$root" >"$run/simulation.log" || {
            echo "Recording failed. See $run/simulation.log" >&2
            exit 1
        }
    fi
    root=$(realpath -e "$root")
    echo "Serving $root. Open Connect in TimeTraveler. Ctrl+C stops the debugger."
}
