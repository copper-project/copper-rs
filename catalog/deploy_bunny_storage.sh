#!/usr/bin/env bash
set -euo pipefail

if [[ $# -gt 2 ]]; then
    echo "usage: $0 [generated-root] [remote-prefix]" >&2
    exit 1
fi

ROOT="$(git rev-parse --show-toplevel)"
LOCAL_DIR="${1:-$ROOT/catalog/generated}"
REMOTE_PREFIX="${2:-catalog}"
if [[ "$LOCAL_DIR" != /* ]]; then
    LOCAL_DIR="$ROOT/$LOCAL_DIR"
fi

REMOTE_PREFIX="${REMOTE_PREFIX#/}"
REMOTE_PREFIX="${REMOTE_PREFIX%/}"

exec "$ROOT/support/deploy_bunny_storage.sh" "$LOCAL_DIR/$REMOTE_PREFIX" "$REMOTE_PREFIX"
