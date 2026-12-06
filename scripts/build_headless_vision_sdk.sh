#!/usr/bin/env bash
# Build the native libraries needed by usb_cam, cv_bridge and YuNet on the Pi.
set -eo pipefail
vendor=$1
prefix=$2
work="$vendor/vision-build"
mkdir -p "$work"
cd "$work"
if pgrep -x 'cc1plus|colcon|ninja|ctest|pytest|FreeCAD|gz' >/dev/null; then
    echo 'Another build/test/simulation is active. Inspect it before building the vision SDK.' >&2
    exit 1
fi
exec 9>"/tmp/rumblex-heavy-$(id -u).lock"
flock -n 9 || { echo 'Another workload holds the build lock.' >&2; exit 1; }
export MAKEFLAGS='-j1 -l1' CMAKE_BUILD_PARALLEL_LEVEL=1
limited() {
    systemd-run --user --scope --quiet --expand-environment=no \
        -p MemoryHigh=40% -p MemoryMax=50% -p MemorySwapMax=512M \
        timeout --kill-after=10s 300s bash -ec '
            cg=$(sed -n "s/^0:://p" /proc/self/cgroup)
            for key in memory.high memory.max memory.swap.max; do
                value=$(cat "/sys/fs/cgroup$cg/$key")
                [[ $value =~ ^[0-9]+$ ]]
            done
            exec "$@"
        ' bash "$@"
}
unpack() {
    local dir=$1 url=$2 digest=$3 archive="$1.archive"
    if [[ -d $dir ]]; then return; fi
    curl --fail --location --retry 3 "$url" -o "$archive"
    echo "$digest  $archive" | sha256sum --check -
    local tmp
    tmp=$(mktemp -d "$work/unpack.XXXXXX")
    tar -xf "$archive" -C "$tmp"
    mv "$tmp/$dir" "$dir"
    rmdir "$tmp"
}

unpack opencv-4.10.0 https://codeload.github.com/opencv/opencv/tar.gz/refs/tags/4.10.0 \
    b2171af5be6b26f7a06b1229948bbb2bdaa74fcf5cd097e0af6378fce50a6eb9
limited cmake -S opencv-4.10.0 -B opencv-build -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$prefix" -DOPENCV_LIB_INSTALL_PATH=lib \
    -DBUILD_LIST=core,imgproc,imgcodecs,calib3d,objdetect,dnn \
    -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF \
    -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_OPENGL=OFF -DWITH_VTK=OFF -DWITH_OPENCL=OFF \
    -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_LAPACK=OFF -DWITH_ITT=OFF \
    -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_OPENJPEG=OFF -DWITH_OPENEXR=OFF -DWITH_JASPER=OFF \
    -DWITH_FLATBUFFERS=OFF -DCPU_BASELINE=NEON -DCPU_DISPATCH=
# Small independent batches let a Pi finish the SDK within per-job limits.
ninja -C opencv-build -t targets all | sed -n 's/\.o: .*/.o/p' > opencv-objects
batch=()
while IFS= read -r object; do
    [[ -f opencv-build/$object ]] && continue
    batch+=("$object")
    if (( ${#batch[@]} == 4 )); then
        limited ninja -C opencv-build -j1 "${batch[@]}"
        batch=()
    fi
done < opencv-objects
if (( ${#batch[@]} )); then limited ninja -C opencv-build -j1 "${batch[@]}"; fi
limited ninja -C opencv-build -j1 install

unpack ffmpeg-6.1.4 https://ffmpeg.org/releases/ffmpeg-6.1.4.tar.xz \
    a231e3d5742c44b1cdaebfb98ad7b6200d12763e0b6db9e1e2c5891f2c083a18
mkdir -p ffmpeg-build
cd ffmpeg-build
limited ../ffmpeg-6.1.4/configure --prefix="$prefix" --disable-everything --disable-autodetect \
    --disable-programs --disable-doc --disable-network --disable-avdevice --disable-avfilter \
    --disable-avformat --disable-swresample --enable-decoder=mjpeg --enable-parser=mjpeg \
    --enable-shared --disable-static
for lib in avutil swscale avcodec; do
    limited make -j1 "lib$lib/lib$lib.so"
done
limited make -j1 install
