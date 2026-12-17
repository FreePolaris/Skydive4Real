#!/usr/bin/env bash
# Source before changing directory, so --config uses the caller's working directory.
set -euo pipefail
args=()
profile=${DIVE_CONFIG:-}
while (($#)); do
    case "$1" in
        --config)
            if (($# < 2)) || [[ -z "$2" ]]; then echo '请为 --config 指定 YAML 文件' >&2; exit 2; fi
            profile=$2
            shift ;;
        --config=*) profile=${1#*=}; if [[ -z "$profile" ]]; then echo '缺少配置路径' >&2; exit 2; fi ;;
        *) args+=("$1") ;;
    esac
    shift
done
set -- "${args[@]}"
if [[ -n "$profile" ]]; then
    [[ "$profile" == /* ]] || profile="$PWD/$profile"
    export DIVE_CONFIG="$profile"
fi
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
if [[ ! -x .venv/bin/python ]]; then
    echo '未找到项目内的 Python 环境，请先运行 bash install.sh' >&2
    exit 1
fi
