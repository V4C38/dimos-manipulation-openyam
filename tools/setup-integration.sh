#!/usr/bin/env bash
set -euo pipefail
INTEGRATION_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INTEGRATION_ENV="${INTEGRATION_ENV:-${INTEGRATION_ROOT}/.venv-integration}"
export UV_CACHE_DIR="${UV_CACHE_DIR:-${INTEGRATION_ROOT}/.cache/uv}"
export XDG_CACHE_HOME="${XDG_CACHE_HOME:-${INTEGRATION_ROOT}/.cache}"
export XDG_DATA_HOME="${XDG_DATA_HOME:-${INTEGRATION_ROOT}/.cache/data}"
export XDG_STATE_HOME="${XDG_STATE_HOME:-${INTEGRATION_ROOT}/.cache/state}"
DIMOS_REVISION="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["required_dimos_revision"])' "${INTEGRATION_ROOT}/integration/ar-upstream.json")"
if [[ ! -x "${INTEGRATION_ENV}/bin/python" ]]; then
  uv venv --python 3.12 "${INTEGRATION_ENV}"
fi
export VIRTUAL_ENV="${INTEGRATION_ENV}"
DIMOS_ALLOW_MISSING_COCKPIT=1 GIT_LFS_SKIP_SMUDGE=1 uv pip install --python "${INTEGRATION_ENV}/bin/python" \
  "dimos[planning] @ git+https://github.com/dimensionalOS/dimos.git@${DIMOS_REVISION}" \
  -e "${INTEGRATION_ROOT}/vendor/dimos-ar/dimos-ar[dev,unitree,manipulation]" \
  -e "${INTEGRATION_ROOT}[perception]" pytest pytest-asyncio ruff mypy
"${INTEGRATION_ENV}/bin/python" "${INTEGRATION_ROOT}/tools/prepare-runtime-data.py" --with-perception
"${INTEGRATION_ENV}/bin/python" "${INTEGRATION_ROOT}/tools/prepare-model-assets.py"
