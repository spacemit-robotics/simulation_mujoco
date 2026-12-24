#!/usr/bin/env bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
python=python3
if [[ -x "$here/../.venv/bin/python" ]]; then
    python="$here/../.venv/bin/python"
fi
endpoint=
board=
alias_ip=

# Optional machine-local settings, not shell code.
if [[ -f "$here/local.conf" ]]; then
    while IFS='=' read -r key value || [[ -n "$key" ]]; do
        case "$key" in
            python) python=$value ;;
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
for arg in "$@"; do
    case "$arg" in
        --endpoint|--endpoint=*|--k3|--k3=*) board=; endpoint= ;;
        --model|--model=*) model=true ;;
        --render) render=true ;;
        --help|-h)
            echo "Evaluate policy success rate: $0 [--endpoint tcp://K3_IP:28659] [--render] [--record]"
            echo "Set endpoint in local.conf to use an existing service. SSH is optional (--k3 USER@IP --model NAME)."
            echo "Defaults: LIBERO Spatial, task 0, 1 episode, timestamped output."
            echo "Use --task-ids all for the whole suite. Remaining options are from evaluate.py:"
            ;;
    esac
done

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
exec "$python" "$here/evaluate.py" --env libero --policy libvla --suite spatial --task-ids 0 --episodes 1 \
    --output "${here%/*}/build/results/$(date +%Y%m%d-%H%M%S)-$$" "${target[@]}" "$@"
