#!/usr/bin/env bash
# The replay GUI uses a different MuJoCo major version. Keep both interpreters separate.
set -eu
root="$(cd -- "$(dirname -- "$0")" && pwd)"
python="${SIM_PYTHON:-$root/.venv-sim/bin/python}"
if [ ! -x "$python" ]; then
  echo 'Create .venv-sim and install requirements.txt as shown in README.md.' >&2
  exit 1
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export BIKE_ASSETS="$root/lab/assets"
export MUJOCO_GL="${MUJOCO_GL:-egl}" PYOPENGL_PLATFORM="${PYOPENGL_PLATFORM:-egl}" EGL_PLATFORM="${EGL_PLATFORM:-surfaceless}"
unset PYTHONPATH
cd "$root"
path="lab/servo"
mode="${1:-run}"
if [ "$#" -gt 0 ]; then shift; fi
case "$mode" in
  run|batch)
    mkdir -p runs
    dir="$(mktemp -d "runs/${mode}-XXXXXXXX")"
    echo "Output: $root/$dir"
    if [ "$mode" = "run" ]; then
      "$python" -u "$path/full.py" "$dir" "$@"
      "$python" - "$dir" <<'PY'
import json, pathlib, sys
r=json.loads((pathlib.Path(sys.argv[1])/'result.json').read_text())
if not (r['passed'] and len(r['steps'])==7 and r.get('independent',{}).get('settled')):
    sys.exit(r['stop'] or 'Final-state check did not pass')
print('Seven stages completed, settled state verified.')
PY
    else
      "$python" -u "$path/batch_optical.py" "$dir/trials" "$@"
      "$python" "$path/verify_optical.py" "$dir/trials"
    fi
    ;;
  check)
    "$python" "$path/verify_optical.py"
    if [ -f "$path/evidence/sensor_40/images.npz" ]; then
      "$python" "$path/sensor_replay.py" "$path/evidence/sensor_40"
    else
      echo 'No archived RGB-D inputs in this edition. See README.md for regeneration.'
    fi
    ;;
  *)
    echo 'Usage: bash run.sh run [--seed 30] [--case normal|offset|drop] | check | batch [--jobs 2]' >&2
    exit 2;;
esac
