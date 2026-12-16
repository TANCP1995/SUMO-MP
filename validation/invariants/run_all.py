"""Run every invariant script; exit 0 only if each gives its expected results.

Run: python validation/invariants/run_all.py
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = ('timing_z3.py', 'green_window_z3.py', 'selection_z3.py', 'service_z3.py', 'clearance_exhaustive.py')


def main():
    failed = []
    for name in SCRIPTS:
        print(f'== {name}')
        sys.stdout.flush()
        code = subprocess.call([sys.executable, os.path.join(HERE, name)], cwd=HERE)
        if code:
            failed.append(name)
    print('== all expected results' if not failed else f'== unexpected results in: {", ".join(failed)}')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
