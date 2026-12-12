#!/usr/bin/env bash
# Build from the robot's colcon workspace, with a shared resource budget.
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
workspace=$(cd "$repo/../.." && pwd -P)
profile_file="${XDG_CONFIG_HOME:-$HOME/.config}/nira/build-profile"
if [[ ${1:-} == --profile ]]; then
    profile=${2:-}
    [[ $# -ge 2 ]] || { echo 'Expected --profile robot or desktop' >&2; exit 2; }
    shift 2
elif [[ -n ${NIRA_BUILD_PROFILE:-} ]]; then
    profile=$NIRA_BUILD_PROFILE
elif [[ -f $profile_file ]]; then
    profile=$(cat "$profile_file")
else
    profile=desktop
fi
case "$profile" in
    robot|desktop) ;;
    *) echo "Unknown build profile: $profile (expected robot or desktop)" >&2; exit 2 ;;
esac
packages=()
mode=parallel
duration=15m
while (( $# )); do
    case "$1" in
        -h|--help)
            cat <<'HELP'
Usage: build_pc.sh|build_robot.sh [--parallel|--sequential|--serial] [--timeout DURATION] [PACKAGE ...]
  --parallel    Build up to two packages with one compiler each (desktop default)
  --sequential  Build one package with up to two compilers
  --serial      Use one package and one compiler (always used on aarch64)
  --timeout     Whole build limit, e.g. 900s or 15m (default 15m)
Packages include their dependencies. Omit them to build the full profile.
HELP
            exit 0 ;;
        --parallel|--sequential|--serial) mode=${1#--} ;;
        --timeout)
            if [[ ! ${2:-} =~ ^[1-9][0-9]*[smh]?$ ]]; then
                echo 'Expected a positive timeout such as 900s or 15m.' >&2
                exit 2
            fi
            duration=$2
            shift ;;
        -*) echo "Unknown option: $1 (see --help)" >&2; exit 2 ;;
        *)
            [[ $1 =~ ^[a-z][a-z0-9_]*$ && -f "$repo/$1/package.xml" ]] || {
                echo "Unknown local package: $1" >&2; exit 2;
            }
            packages+=("$1") ;;
    esac
    shift
done
selection=()
if (( ${#packages[@]} )); then selection=(--packages-up-to "${packages[@]}"); fi
source "$repo/scripts/environment.sh" --underlay-only
python_executable=$(command -v python)
cd "$workspace"
discovery=(--base-paths "$workspace/src")
cmake_options=(-DBUILD_TESTING=ON)
if [[ $profile == robot ]]; then
    source "$repo/scripts/robot_packages.sh"
    robot_package_paths "$workspace/src"
    discovery=(--paths "${robot_paths[@]}" --metas "$workspace" "$repo/scripts/robot.meta")
    cmake_options=(-DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release)
fi
memory_high=6G
memory_max=8G
memory_swap=1G
if [[ $(uname -m) == aarch64 ]]; then
    mode=serial
    memory_high=40%
    memory_max=50%
    memory_swap=512M
fi
# Split the shared compiler budget across concurrent packages.
executor=(--executor sequential)
workers=1
case "$mode" in
    parallel) executor=(--executor parallel --parallel-workers 2) ;;
    sequential) workers=2 ;;
esac
if pgrep -x 'cc1plus|colcon|ninja|ctest|pytest|FreeCAD|gz' >/dev/null; then
    echo 'Another build/test/simulation process is active. Inspect it before starting this build.' >&2
    exit 1
fi
export MAKEFLAGS="-j$workers -l$workers" CMAKE_BUILD_PARALLEL_LEVEL="$workers" CTEST_PARALLEL_LEVEL=1
printf 'Building %s [%s] | %s | %s compiler(s) per package | timeout %s\n' \
    "$profile" "${packages[*]:-all packages}" "$mode" "$workers" "$duration"
previous_log=$(readlink -f log/latest_build || true)
started=$(date +%s%3N)
status=0
# Let the foreground process group handle Ctrl-C and still print the summary.
trap 'status=130' INT
flock --nonblock --conflict-exit-code 75 "/tmp/rumblex-heavy-$(id -u).lock" \
  systemd-run --user --scope -p "MemoryHigh=$memory_high" -p "MemoryMax=$memory_max" \
    -p "MemorySwapMax=$memory_swap" \
  timeout --verbose --kill-after=10s "$duration" bash -c '
    cg=$(sed -n "s/^0:://p" /proc/self/cgroup)
    for key in memory.high memory.max memory.swap.max; do
      value=$(cat "/sys/fs/cgroup$cg/$key") || exit 1
      [[ $value =~ ^[0-9]+$ ]] || { echo "Invalid $key limit: $value" >&2; exit 1; }
    done
    exec "$@"
  ' bash "$python_executable" -m colcon build --symlink-install "${executor[@]}" "${discovery[@]}" "${selection[@]}" \
    --cmake-args "${cmake_options[@]}" "-DPython3_EXECUTABLE=$python_executable" || status=$?
trap - INT

elapsed=$(( $(date +%s%3N) - started ))
case "$status" in
    0) result="Build succeeded" ;;
    75) result="Build blocked by another workload holding the lock" ;;
    124) result="Build timed out after $duration" ;;
    130|143) result="Build interrupted" ;;
    137) result="Build killed (check scope logs for memory pressure or forced timeout)" ;;
    *) result="Build failed" ;;
esac
printf '\n%s | elapsed %dm %02d.%03ds | exit %d\n' "$result" \
    "$((elapsed / 60000))" "$((elapsed / 1000 % 60))" "$((elapsed % 1000))" "$status" >&2
current_log=$(readlink -f log/latest_build || true)
if [[ $current_log != "$previous_log" && -d $current_log ]]; then
    echo "Build logs: $current_log" >&2
    if (( status != 0 )) && [[ -r $current_log/events.log ]]; then
        awk '
            $3 == "JobStarted:" { active[$2] = 1 }
            $3 == "JobEnded:" { delete active[$2] }
            END { for (pkg in active) print "Started without a completion record:", pkg }
        ' "$current_log/events.log" >&2 || true
    fi
fi
exit "$status"
