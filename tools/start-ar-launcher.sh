#!/usr/bin/env bash
# Select the integration environment before invoking the fork's AR startup command.
set -euo pipefail
INTEGRATION_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INTEGRATION_ENV="${INTEGRATION_ENV:-${INTEGRATION_ROOT}/.venv-integration}"
export VIRTUAL_ENV="${INTEGRATION_ENV}"
export DIMOS_PYTHON="${INTEGRATION_ENV}/bin/python"
export XDG_CACHE_HOME="${XDG_CACHE_HOME:-${INTEGRATION_ROOT}/.cache}"
export XDG_DATA_HOME="${XDG_DATA_HOME:-${INTEGRATION_ROOT}/.cache/data}"
export XDG_STATE_HOME="${XDG_STATE_HOME:-${INTEGRATION_ROOT}/.cache/state}"
exec bash "${INTEGRATION_ROOT}/vendor/dimos-ar/launcher/scripts/start.sh" "$@"
