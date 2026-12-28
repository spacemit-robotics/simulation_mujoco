#!/usr/bin/env bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail
prefix=$(cd -- "$(dirname -- "$0")/.." && pwd)
config="${XDG_CONFIG_HOME:-$HOME/.config}/spacemit/mujoco/server.conf"

die() { echo "$*" >&2; exit 1; }
usage() {
    echo "Usage: $0 ENV MODEL [--bind IPv4] [--port N] [--seed N]"
    echo "Supported: libero {smolvla|pi0|molmoact2|gr00t-n1.7}"
    echo "           locomanilab gr00t-n1.7"
    echo "           robocasa gr00t-n1.5"
    echo "Example: $0 libero smolvla"
    echo "Configuration: $config"
}

case "${1:-}" in
    --help|-h) usage; exit 0 ;;
esac
(( $# >= 2 )) || { usage >&2; exit 2; }
case "$1:$2" in
    libero:smolvla)   name=SmolVLA-LIBERO;   folder=smolvla_libero;   backend=smolvla ;;
    libero:pi0)       name=Pi0-LIBERO;       folder=pi0_libero;       backend=pi0_libero ;;
    libero:molmoact2) name=MolmoAct2-LIBERO; folder=molmoact2_libero; backend=molmoact2_libero ;;
    libero:gr00t-n1.7) name=GR00T-N1.7-LIBERO; folder=gr00t_n17_libero; backend=$folder ;;
    locomanilab:gr00t-n1.7) name=GR00T-N1.7-LocoManiLab-G1; folder=gr00t_n17; backend=gr00t_n17 ;;
    robocasa:gr00t-n1.5) name=GR00T-N1.5-RoboCasa-GR1; folder=gr00t_n15_robocasa_gr1; backend=$folder ;;
    *) echo "Unsupported evaluation policy: $1 $2" >&2; usage >&2; exit 2 ;;
esac
shift 2

bind=127.0.0.1
port=28659
model_root="${VLA_CACHE_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/models/vla}"
engine_prefix=
workers=8
allow_ip=
if [[ -f "$config" ]]; then
    while IFS='=' read -r key value || [[ -n "$key" ]]; do
        case "$key" in
            bind) bind=$value ;;
            port) port=$value ;;
            model_root) model_root=$value ;;
            engine_prefix) engine_prefix=$value ;;
            workers) workers=$value ;;
            allow_ip) allow_ip=$value ;;
            ""|"#"*) ;;
            *) die "Unknown key in $config: $key" ;;
        esac
    done < "$config"
fi
[[ "$model_root" == /* ]] || die "Use an absolute model_root or VLA_CACHE_DIR"
model_dir="$model_root/$folder"

args=()
while (( $# )); do
    case "$1" in
        --bind) bind=${2:?Missing bind address}; shift 2 ;;
        --port) port=${2:?Missing port}; shift 2 ;;
        --seed) args+=(--seed "${2:?Missing seed}"); shift 2 ;;
        --exit-on-eof)
            # Managed SSH sessions accept only their own client, including through NAT.
            client=${SSH_CONNECTION%% *}
            [[ -n "$client" && ( -z "$allow_ip" || "$allow_ip" == "$client" ) ]] ||
                die "SSH client not permitted by server.conf"
            allow_ip=$client
            args+=(--exit-on-eof)
            shift ;;
        *) die "Unknown option: $1" ;;
    esac
done
[[ -z "$allow_ip" ]] || args+=(--allow-ip "$allow_ip")
[[ "$workers" =~ ^[1-8]$ ]] || die "Expected workers=1..8 on K3"
if [[ ! -s "$model_dir/model.gguf" || ! -s "$model_dir/mmproj.gguf" ]]; then
    echo "Missing weights in $model_dir. From model-zoo-vla run:" >&2
    printf 'VLA_CACHE_DIR=%q bash scripts/download_model.sh %s\n' "$model_root" "$name" >&2
    exit 1
fi
if [[ -n "$engine_prefix" ]]; then
    [[ "$engine_prefix" == /* && -d "$engine_prefix/lib" ]] || die "Invalid engine_prefix in $config"
    export LD_LIBRARY_PATH="$engine_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export GGML_SPACEMIT_BACKEND=1 GGML_SPACEMIT_WORKERS="$workers"
exec "$prefix/bin/policy_server" --backend "$backend" --model-dir "$model_dir" \
    --bind "$bind" --port "$port" "${args[@]}"
