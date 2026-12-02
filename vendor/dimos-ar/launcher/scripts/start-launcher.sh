#!/usr/bin/env bash
# Launch the Dimensional OS ARModule web UI (localhost).
#
# Usage:
#   ./launcher/scripts/start-launcher.sh   # from repo root
#   Double-click "Start Launcher.command" in Finder

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
# Use the integration checkout's dimOS runtime when launched from its vendored fork.
if [[ -f "${ROOT}/../../integration/ar-upstream.json" ]]; then
  export XDG_DATA_HOME="${XDG_DATA_HOME:-$(cd "${ROOT}/../.." && pwd)/.cache/data}"
  echo "dimOS data directory: ${XDG_DATA_HOME}/dimos"
fi
LAUNCHER_DIR="${ROOT}/launcher/app"
VENV_DIR="${LAUNCHER_DIR}/.venv"
VENV_PYTHON="${VENV_DIR}/bin/python"
HOST="127.0.0.1"
PORT="8790"
URL="http://${HOST}:${PORT}"

find_python() {
  local candidate=""
  for candidate in python3.13 python3.12 python3; do
    if command -v "${candidate}" >/dev/null 2>&1; then
      command -v "${candidate}"
      return 0
    fi
  done
  echo "Could not find python3 on PATH." >&2
  echo "Install Python 3.12+ from https://www.python.org/downloads/ or via Homebrew: brew install python" >&2
  exit 1
}

if [[ ! -x "${VENV_PYTHON}" ]]; then
  PY="$(find_python)"
  echo "Creating launcher venv at ${VENV_DIR}"
  "${PY}" -m venv "${VENV_DIR}"
fi

"${VENV_PYTHON}" -m pip install --upgrade pip >/dev/null
"${VENV_PYTHON}" -m pip install -r "${LAUNCHER_DIR}/requirements.txt"

echo "Starting ARModule launcher at ${URL}"
echo "Leave this window open. Press Ctrl+C to stop."
cd "${LAUNCHER_DIR}"

exec "${VENV_PYTHON}" "${LAUNCHER_DIR}/serve_launcher.py"
