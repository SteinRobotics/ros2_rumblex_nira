#!/usr/bin/env bash
set -e
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
arch=$(uname -m)
case "$arch" in
    x86_64) exec "$repo/pc_build.sh" "$@" ;;
    aarch64) exec "$repo/robot_build.sh" "$@" ;;
    *) echo "Unsupported build architecture: $arch (expected x86_64 or aarch64)" >&2; exit 2 ;;
esac
