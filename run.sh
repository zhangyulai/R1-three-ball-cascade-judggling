#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p .localenv/{tmp,cache,home} logs outputs
source local.env
if [[ ! -x .venv/bin/python ]]; then
    interpreter=""
    for candidate in python3.13 python3.12 python3.14 python3; do
        if command -v "$candidate" >/dev/null && "$candidate" -c 'import sys; assert (3,12)<=sys.version_info[:2]<=(3,14)' 2>/dev/null; then
            interpreter="$candidate"
            break
        fi
    done
    if [[ -z "$interpreter" ]]; then
        echo '需要 Python 3.12–3.14（实测 3.13），请参阅 README.md。' >&2
        exit 1
    fi
    "$interpreter" -m venv --copies .venv
fi
if ! .venv/bin/python -c 'import numpy, mujoco, scipy, glfw, PIL; assert mujoco.__version__=="4.1.0"' 2>/dev/null; then
    .venv/bin/python -m pip install --disable-pip-version-check -r requirements.txt
fi
if [[ "${1:-}" == "--verify" ]]; then
    .venv/bin/python tools/phase1.py
    shift
    if [[ "$#" == 0 ]]; then
        .venv/bin/python tools/regress.py
    elif [[ "$#" == 2 && "$1" == "--vision" ]]; then
        .venv/bin/python tools/regress.py --vision "$2"
    else
        echo "Usage: ./run.sh --verify [--vision off|mild|moderate]" >&2
        exit 2
    fi
    .venv/bin/python tools/audit.py outputs/recheck/phase{2,3,4,5}.npz > outputs/recheck/audit.json
    cat outputs/recheck/audit.json
    exit 0
fi
exec .venv/bin/python -m cascade "$@"
