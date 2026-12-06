#!/usr/bin/env bash
# Prepare Nira's native camera and face-detector dependencies without a display stack.
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
workspace=$(cd "$repo/../.." && pwd -P)
vendor="$workspace/vendor"
prefix="$vendor/vision"
mkdir -p "$vendor"
touch "$vendor/COLCON_IGNORE"

# Only expose the two ROS plugins Nira uses to colcon in the robot workspace.
checkout() {
    local url=$1 tag=$2 commit=$3 destination=$4 subdir=${5:-}
    if [[ ! -e $destination ]]; then
        git clone --depth 1 --branch "$tag" --sparse "$url" "$destination"
        if [[ -n $subdir ]]; then
            git -C "$destination" sparse-checkout set "$subdir"
        else
            git -C "$destination" sparse-checkout disable
        fi
    fi
    [[ $(git -C "$destination" rev-parse HEAD) == "$commit" ]] || {
        echo "Expected $tag ($commit) in $destination. Check the existing checkout." >&2
        return 1
    }
}

checkout https://github.com/ros-perception/vision_opencv.git 4.1.0 \
    f5b738d9694f0cee5904440d03912fc249943f8a "$workspace/src/vision_opencv" cv_bridge
checkout https://github.com/ros-perception/image_transport_plugins.git 6.2.6 \
    a407cfbd558f263fae4604afa723d75e2dfb9079 "$workspace/src/image_transport_plugins" compressed_image_transport
driver="$workspace/src/usb_cam"
checkout https://github.com/ros-drivers/usb_cam.git 0.8.1 \
    cb2ae6bc0a312de629f84fef933fb3e07dac1ef8 "$driver"
apply_patch_once() {
    local source_dir=$1 patch="$repo/scripts/$2"
    if ! git -C "$source_dir" apply --reverse --check "$patch" 2>/dev/null; then
        git -C "$source_dir" apply --check "$patch"
        git -C "$source_dir" apply "$patch"
    fi
}
apply_patch_once "$driver" usb_cam-0.8.1-lyrical.patch
apply_patch_once "$workspace/src/image_transport_plugins" compressed-image-transport-6.2.6-headless.patch

if [[ -f $prefix/lib/cmake/opencv4/OpenCVConfig.cmake &&
      -f $prefix/lib/pkgconfig/libavcodec.pc &&
      -f $prefix/lib/pkgconfig/libswscale.pc ]]; then
    exit 0
fi
"$repo/scripts/build_headless_vision_sdk.sh" "$vendor" "$prefix"
