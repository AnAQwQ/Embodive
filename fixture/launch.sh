#!/bin/bash
set -eu
# Invoked from the fixture root by the simulation adapter.
test -f stage_g1.py
umask 077
unset ALL_PROXY HTTPS_PROXY HTTP_PROXY http_proxy https_proxy all_proxy
unset RUA_ACCESS_TOKEN RUA_ACCOUNT_ID OPENAI_API_KEY PYTHONHOME
export PYTHONPATH="$PWD:$PWD/genie_sim/source/geniesim_benchmark/src"
export GENIESIM_ASSETS_PATH=$PWD/GenieSimAssets
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
export MKL_NUM_THREADS=2 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
# Follow the simulator license workflow in your own environment.
export PXR_WORK_THREAD_LIMIT=6
ENV=${ISAAC_ENV:-.kit}
test -x "$ENV/bin/python"
exec "$ENV/bin/python" -B run_isaac.py "$@"
