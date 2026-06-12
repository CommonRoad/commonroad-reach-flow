#!/bin/bash
set -e

# ── Fix missing passwd entry for dynamic host UID ────────────────────────────
# torch/getpass call getpwuid() which requires the running UID to exist in
# /etc/passwd. When running as a host UID it won't be there, so we add it.
if ! whoami &>/dev/null; then
    echo "appuser:x:$(id -u):$(id -g):App User:/tmp/home:/bin/bash" >> /etc/passwd
    echo "[entrypoint] Registered UID $(id -u) in /etc/passwd"
fi

# ── Config swap ───────────────────────────────────────────────────────────────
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

# ── cd to the script's directory so relative paths resolve correctly ──────────
SCRIPT_DIR="$(cd "$(dirname "/app/$SCRIPT")" && pwd)"
echo "[entrypoint] Working directory: $SCRIPT_DIR"
cd "$SCRIPT_DIR"

exec python3 "/app/$SCRIPT" "$@"
