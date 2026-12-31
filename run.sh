#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")" && pwd)
if [[ ! -x "$root/bin/mapping_gs" ]]; then
    "$root/build.sh"
fi
exec "$root/bin/mapping_gs" "$@"

