#!/usr/bin/env bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
component=${here%/evaluation}
envs=${component%/components/simulation/mujoco}/output/envs

usage() {
    echo "Usage: $0 libero | locomanilab | robocasa"
    echo "Install PC dependencies in $envs/mujoco-<environment> (no models or scenes)."
}

if [[ $# != 1 ]]; then usage >&2; exit 2; fi
case "$1" in
    libero) version=3.11; cpu=(torch==2.12.0 torchvision==0.27.0) ;;
    locomanilab) version=3.10; cpu=(torch==2.5.1) ;;
    robocasa) version=3.10; cpu=() ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac

unset PYTHONHOME PYTHONPATH
export PYTHONNOUSERSITE=1 PIP_REQUIRE_VIRTUALENV=1
dir="$envs/mujoco-$1"
python="$dir/bin/python"
if [[ ! -e "$dir" ]]; then
    "python$version" -m venv "$dir"
fi
if [[ ! -f "$dir/pyvenv.cfg" || ! -x "$python" ||
      $("$python" -c 'import sys; print("%s.%s" % sys.version_info[:2])') != "$version" ]]; then
    echo "Expected a Python $version virtual environment at $dir" >&2
    exit 1
fi

export PATH="$dir/bin:$PATH"
"$python" -m pip install 'pip>=24'
if (( ${#cpu[@]} )); then
    "$python" -m pip install --index-url https://download.pytorch.org/whl/cpu "${cpu[@]}"
fi
"$python" -m pip install -r "$here/envs/$1.txt"
if [[ $1 == libero ]]; then
    # LIBERO stores absolute task paths on first import. Keep them tied to this venv.
    LIBERO_CONFIG_PATH="$dir/libero" "$python" -c 'import libero.libero' <<< n
elif [[ $1 == locomanilab ]]; then
    # Follow the simulator's pinned motion libraries without replacing MuJoCo or torch.
    "$python" -m pip install --no-deps \
        'any4hdmi @ git+https://github.com/EGalahad/any4hdmi.git@5d0ae1915c904c64f2480a055aa1693523b9e4b4' \
        'mjhub @ git+https://github.com/EGalahad/mjhub.git@f118fae0e54aeb3484a9f576658217528427042b'
fi
echo "Python environment ready: $python"
