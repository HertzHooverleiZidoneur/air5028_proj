#!/usr/bin/env bash
# Resolve all resources relative to the checkout, even when launched elsewhere.
set -eu
root="$(cd -- "$(dirname -- "$0")" && pwd)"
python="${STUDIO_PYTHON:-$root/.venv-mujoco4/bin/python}"
if [ ! -x "$python" ]; then
    echo 'Create .venv-mujoco4 and install requirements-studio.txt as shown in README.md.' >&2
    exit 1
fi
unset MUJOCO_GL PYOPENGL_PLATFORM EGL_PLATFORM PYTHONPATH
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export BIKE_ASSETS="$root/lab/assets"
exec "$python" -u "$root/lab/servo/studio_view.py" "$@"
