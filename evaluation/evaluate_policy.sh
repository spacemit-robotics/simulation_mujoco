#!/usr/bin/env bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
component=${here%/evaluation}
envs=${component%/components/simulation/mujoco}/output/envs
python=
endpoint=
board=
alias_ip=
locomanilab_python=
locomanilab_root=
robocasa_python=
robocasa_root=

# Optional machine-local settings, not shell code.
if [[ -f "$here/local.conf" ]]; then
    while IFS='=' read -r key value || [[ -n "$key" ]]; do
        case "$key" in
            python) python=$value ;;
            locomanilab_python) locomanilab_python=$value ;;
            locomanilab_root) locomanilab_root=$value ;;
            robocasa_python) robocasa_python=$value ;;
            robocasa_root) robocasa_root=$value ;;
            endpoint) endpoint=${value:?Empty endpoint in local.conf} ;;
            k3) board=$value ;;
            k3_prefix) export EVALUATION_K3_PREFIX=${value:?Empty k3_prefix in local.conf} ;;
            host_key_alias) alias_ip=$value ;;
            ""|"#"*) ;;
            *) echo "Unknown key in $here/local.conf: $key" >&2; exit 2 ;;
        esac
    done < "$here/local.conf"
fi

render=false
model=false
environment=libero
previous=
for arg in "$@"; do
    if [[ $previous == --env ]]; then environment=$arg; fi
    previous=$arg
    case "$arg" in
        --env=*) environment=${arg#*=} ;;
        --endpoint|--endpoint=*|--k3|--k3=*) board=; endpoint= ;;
        --model|--model=*) model=true ;;
        --render) render=true ;;
        --help|-h)
            echo "Evaluate policy success rate: $0 [--endpoint tcp://K3_IP:28659] [--render] [--record]"
            echo "Set endpoint in local.conf to use an existing service. SSH is optional (--k3 USER@IP --model NAME)."
            echo "Defaults: LIBERO Spatial, task 0, 1 episode, timestamped output."
            echo "G1 example: $0 --env locomanilab --task-ids 40"
            echo "GR1 example: $0 --env robocasa --task-ids 5"
            echo "Use --task-ids all for the whole suite. Remaining options are from evaluate.py:"
            ;;
    esac
done

# The simulators require different robosuite and MuJoCo versions.
case "$environment" in
    libero)
        if [[ -z "$python" && ! -d "$envs/mujoco-libero" && -x "$component/.venv/bin/python" ]]; then
            python="$component/.venv/bin/python"
        fi
        ;;
    locomanilab) python=$locomanilab_python ;;
    robocasa) python=$robocasa_python ;;
    *) echo "Unknown environment: $environment (expected libero, locomanilab or robocasa)" >&2; exit 2 ;;
esac

if [[ -z "$python" ]]; then
    dir="$envs/mujoco-$environment"
    python="$dir/bin/python"
    if [[ ! -x "$python" ]]; then
        echo "Missing $environment environment. Run: $here/setup_env.sh $environment" >&2
        exit 2
    fi
    unset PYTHONHOME PYTHONPATH
    export PYTHONNOUSERSITE=1
    if [[ $environment == libero ]]; then
        export LIBERO_CONFIG_PATH="$dir/libero"
    elif [[ $environment == robocasa && -z "$robocasa_root" ]]; then
        echo "Set robocasa_root in $here/local.conf to the robocasa-gr1-tabletop-tasks checkout." >&2
        exit 2
    elif [[ $environment == locomanilab && -z "$locomanilab_root" ]]; then
        echo "Set locomanilab_root in $here/local.conf to the LocoManiLab checkout." >&2
        exit 2
    fi
fi

if [[ $environment == robocasa ]]; then
    export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
    if [[ -n "$robocasa_root" ]]; then
        if [[ ! -f "$robocasa_root/robocasa/utils/gym_utils/gymnasium_groot.py" ||
              ! -d "$robocasa_root/robocasa/models/assets/objects" ]]; then
            echo "Check robocasa_root and download the GR1 tabletop assets." >&2
            exit 2
        fi
        export PYTHONPATH="$robocasa_root${PYTHONPATH:+:$PYTHONPATH}"
    fi
elif [[ $environment == locomanilab ]]; then
    if [[ -n "$locomanilab_root" ]]; then
        external="$locomanilab_root/external"
        if [[ ! -d "$locomanilab_root/src/locomanilab" || ! -d "$external/g1_backend/g1_bridge" ||
              ! -d "$external/humanoid_benchmark/robosuite_src/robosuite" ]]; then
            echo "Check locomanilab_root and initialize the LocoManiLab sim submodules." >&2
            exit 2
        fi
        export PYTHONPATH="$locomanilab_root/src:$external/g1_backend:$external/humanoid_benchmark:$external/humanoid_benchmark/robosuite_src${PYTHONPATH:+:$PYTHONPATH}"
    fi
    export OPENBLAS_NUM_THREADS=1
fi

# Some terminals do not inherit the user's existing graphical session.
if [[ $render == true && -z ${DISPLAY:-} ]] && command -v systemctl >/dev/null; then
    while IFS='=' read -r key value; do
        case "$key" in
            DISPLAY|XAUTHORITY|XDG_RUNTIME_DIR|WAYLAND_DISPLAY) export "$key=$value" ;;
        esac
    done < <(systemctl --user show-environment 2>/dev/null)
fi

target=()
if $model && [[ -n "$board" ]]; then
    target=(--k3 "$board")
    if [[ -n "$alias_ip" ]]; then
        export EVALUATION_HOST_KEY_ALIAS=$alias_ip
    fi
elif [[ -n "$endpoint" ]]; then
    target=(--endpoint "$endpoint")
fi

export MUJOCO_GL=${MUJOCO_GL:-egl} NUMBA_DISABLE_JIT=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec "$python" "$here/evaluate.py" --env libero --policy libvla --task-ids 0 --episodes 1 \
    --output "${here%/*}/build/results/$(date +%Y%m%d-%H%M%S)-$$" "${target[@]}" "$@"
