#!/usr/bin/env bash
# Exercise the wrapper in a disposable workspace without starting a ROS build.
set -euo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cd "$tmp"
mkdir -p src/nira/{scripts,nira_movement} bin log
cp "$repo"/{build,pc_build,robot_build}.sh src/nira/
cp "$repo"/scripts/{build,robot_packages}.sh src/nira/scripts/
touch src/nira/scripts/environment.sh src/nira/nira_movement/package.xml
export PATH="$tmp/bin:$PATH"
printf '#!/bin/bash\nexit 1\n' > bin/pgrep
printf '#!/bin/bash\necho "${ARCH:-x86_64}"\n' > bin/uname
printf '#!/bin/bash\necho src/nira/nira_movement\n' > bin/python
cat > bin/flock <<'STUB'
#!/usr/bin/env bash
echo "$MAKEFLAGS $CMAKE_BUILD_PARALLEL_LEVEL $CTEST_PARALLEL_LEVEL"
echo "$@"
mkdir -p log/build_fixture
ln -sfn build_fixture log/latest_build
printf '%s\n' '[0] (done) JobStarted:' '[1] (done) JobEnded:' '[2] (active) JobStarted:' > log/latest_build/events.log
exit "${RESULT:-0}"
STUB
chmod +x bin/*

check_build() {
    local expected=$1 status=0
    shift
    "src/nira/$@" > output 2>&1 || status=$?
    [[ $status == "$expected" ]] || { cat output; exit 1; }
}
contains() { grep -Fq -- "$1" output || { cat output; echo "Missing $1"; exit 1; }; }

check_build 0 build.sh
contains '-DBUILD_TESTING=ON'
contains '--executor sequential'
contains '-j2 -l2 2 1'
contains '5m bash'
contains 'MemoryHigh=6G'
contains 'MemoryMax=8G'
contains 'MemorySwapMax=1G'
contains 'Build succeeded'
contains 'Build logs:'
check_build 0 build.sh --parallel
contains '--executor parallel --parallel-workers 2'
contains '-j1 -l1 1 1'
check_build 0 build.sh --sequential --timeout 30m nira_movement
contains '--executor sequential'
contains '-j2 -l2 2 1'
contains '30m bash'
contains '--packages-up-to nira_movement'
ARCH=aarch64 check_build 0 build.sh --parallel
contains '--executor sequential'
contains '-j1 -l1 1 1'
contains 'MemoryHigh=40%'
contains '-DBUILD_TESTING=OFF'
ARCH=riscv64 check_build 2 build.sh
contains "Unsupported build architecture: riscv64"
unlink log/latest_build
RESULT=124 check_build 124 build.sh --serial --timeout 5s
contains 'Build timed out after 5s'
contains 'Started without a completion record: (active)'
if grep -Fq '(done)' output; then exit 1; fi
RESULT=1 check_build 1 build.sh
contains 'Build failed'
if grep -Fq 'Build logs:' output; then exit 1; fi
for arg in 0 0s -1 invalid; do check_build 2 build.sh --timeout "$arg"; done
check_build 2 build.sh --timeout
check_build 2 build.sh --unknown
check_build 2 build.sh missing_package
echo 'Build wrapper checks passed'
