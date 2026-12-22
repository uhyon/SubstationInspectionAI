#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
world=substation
options=()
shadows=false
while [[ $# -gt 0 ]]; do
    case "$1" in
        --asset-test) world=asset_test ;;
        --baseline) world=substation_baseline ;;
        --server) options=(-s) ;;
        --shadows) shadows=true ;;
        *) break ;;
    esac
    shift
done
if ! command -v gz >/dev/null 2>&1; then
    printf '%s\n' 'Gazebo Harmonic(gz sim)을 설치하세요. docs/substation_environment.md를 참고하세요.' >&2
    exit 127
fi
export GZ_SIM_RESOURCE_PATH="$repo_root/simulation/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
world_file="$repo_root/simulation/worlds/$world.sdf"
if "$shadows"; then
    if [[ "$world" != substation ]]; then
        printf '%s\n' '--shadows requires the improved substation world.' >&2
        exit 2
    fi
    world_file="$(mktemp --suffix=.sdf)"
    trap 'rm -f -- "$world_file"' EXIT
    python3 "$repo_root/scripts/substation_view.py" --shadows \
        "$repo_root/simulation/worlds/substation.sdf" "$world_file"
    gz sim -r "${options[@]}" "$@" "$world_file"
else
    exec gz sim -r "${options[@]}" "$@" "$world_file"
fi
