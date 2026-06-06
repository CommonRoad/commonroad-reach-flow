#!/bin/bash
set -e

CONFIG_INTERNAL="/app/src/irl/utils/config.py"
CONFIG_EXTERNAL="${EXTERNAL_CONFIG:-}"  # optional env var override

# If an external config is bind-mounted or passed via env, copy it into place
if [ -n "$CONFIG_EXTERNAL" ] && [ -f "$CONFIG_EXTERNAL" ]; then
    echo "[entrypoint] Using external config: $CONFIG_EXTERNAL"
    cp "$CONFIG_EXTERNAL" "$CONFIG_INTERNAL"
else
    echo "[entrypoint] Using bundled config: $CONFIG_INTERNAL"
fi

# Default script if none provided
SCRIPT="${1:-otf_extraction.py}"
shift || true  # remaining args passed through

exec python3 "$SCRIPT" "$@"
