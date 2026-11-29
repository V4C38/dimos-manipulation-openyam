#!/usr/bin/env bash
set -euo pipefail
INTEGRATION_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export INTEGRATION_ROOT
export CI_CLIENT_SCOPE=webxr
export DIMOS_ALLOW_MISSING_COCKPIT=1
export CI_VENV="${CI_VENV:-${INTEGRATION_ROOT}/.venv-integration}"
export CI_PLANNING_VENV="${CI_PLANNING_VENV:-${CI_VENV}}"
export LAUNCHER_VENV="${LAUNCHER_VENV:-${INTEGRATION_ROOT}/.venv-launcher}"
JOB="${1:-all}"
case "$JOB" in
  launcher|core) ;;
  *) export CI_PYTHON="${CI_PYTHON:-${CI_VENV}/bin/python}" ;;
esac
export UV_CACHE_DIR="${UV_CACHE_DIR:-${INTEGRATION_ROOT}/.cache/uv}"
export XDG_CACHE_HOME="${XDG_CACHE_HOME:-${INTEGRATION_ROOT}/.cache}"
export XDG_DATA_HOME="${XDG_DATA_HOME:-${INTEGRATION_ROOT}/.cache/data}"
export XDG_STATE_HOME="${XDG_STATE_HOME:-${INTEGRATION_ROOT}/.cache/state}"
export VIRTUAL_ENV="${CI_VENV}"
export DIMOS_PYTHON="${CI_VENV}/bin/python"
if [[ "$JOB" == specs ]]; then
  echo "Specs validation is outside this WebXR integration scope." >&2
  exit 2
fi
if [[ "$JOB" == all || "$JOB" == backend ]]; then
  "${CI_PYTHON}" "${INTEGRATION_ROOT}/tools/prepare-runtime-data.py"
  "${CI_PYTHON}" -m pytest "${INTEGRATION_ROOT}/tests"
fi
exec bash "${INTEGRATION_ROOT}/vendor/dimos-ar/launcher/scripts/run-ci.sh" "$JOB"
