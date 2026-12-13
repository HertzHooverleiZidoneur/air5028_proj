"""Fresh S5/S6 positive and negative controls for both rendering profiles."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def run(job):
    out, style, case = job
    folder = out / (style + '-' + case)
    env = dict(os.environ, BIKE_APPEARANCE=style, PYTHONDONTWRITEBYTECODE='1',
               OPENBLAS_NUM_THREADS='1')
    env.setdefault('MUJOCO_GL', 'glfw' if sys.platform == 'darwin' else 'egl')
    env.setdefault('PYOPENGL_PLATFORM', 'darwin' if sys.platform == 'darwin' else 'egl')
    with (out / (folder.name + '.log')).open('w') as log:
        code = subprocess.run(
            [sys.executable, '-B', str(ROOT / 'lab/servo/live.py'), str(folder),
             '--seed', '30', '--case', case],
            stdout=log, stderr=subprocess.STDOUT, env=env).returncode
    if code:
        return dict(style=style, case=case, error=code)
    result = json.loads((folder / 'result.json').read_text())
    print(style, case, result['passed'], result['stop'], flush=True)
    return dict(style=style, case=case, passed=result['passed'], stop=result['stop'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    jobs = [(args.out, style, case) for style in ('legacy', 'workshop')
            for case in ('normal', 'offset', 'drop', 'opaque', 'free')]
    with ThreadPoolExecutor(2) as pool:
        results = list(pool.map(run, jobs))
    (args.out / 'results.json').write_text(json.dumps(results, indent=2))
    for result in results:
        assert 'error' not in result, result
        assert result['passed'] == (result['case'] not in ('opaque', 'free')), result
        if result['case'] == 'opaque':
            assert result['stop'] == 'missing visual evidence at hover', result
        if result['case'] == 'free':
            assert result['stop'] == 'no matching ring motion on probe', result


if __name__ == '__main__':
    main()
