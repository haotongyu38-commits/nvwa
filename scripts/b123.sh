#!/usr/bin/env bash
# Independent B123 shadow worktree; never source previous NVWA installs.
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
# A branch name is not evidence of a verified build; the receipt is. The build
# branch stays the place builds are produced, and any other branch is accepted
# only when the receipt already records its exact HEAD (the digest check and the
# clean-tree check below still run on every use).
if [[ "$(git branch --show-current)" != b123-audit && "${1:-}" != build ]]; then
  receipt_head="build/nvwa_br_tensorrt/b123_build_receipt"
  if [[ ! -r "$receipt_head" || "$(head -n 1 "$receipt_head")" != "$(git rev-parse HEAD)" ]]; then
    echo "Run from the dedicated b123-audit checkout, or from a branch at the verified build revision." >&2; exit 2
  fi
fi
# Reject known conflicting underlays rather than silently mixing ABI types.
for name in AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH; do
  value="${!name:-}"
  if [[ "$value" =~ /data/workspace/nvwa_b(53|54|55|56|121|123|_test)(/|:|$) ]]; then
    echo "Conflicting old overlay in $name. Open a clean shell and source only ROS Humble and external driver overlays." >&2; exit 2
  fi
done
source /opt/ros/humble/setup.bash
# Optional external driver/Isaac workspace, NOT a previous NVWA workspace.
if [[ -n "${B56_DRIVER_SETUP:-}" ]]; then
  setup="$(realpath "$B56_DRIVER_SETUP")"
  [[ -r "$setup" && ! "$setup" =~ /data/workspace/nvwa_b(53|54|55|56|121|123|_test)/ ]] || { echo "Invalid driver overlay" >&2; exit 2; }
  source "$setup"
fi
for pkg in nvwa_interfaces nvwa_common nvwa_br_tensorrt; do
  prefix="$(ros2 pkg prefix "$pkg" 2>/dev/null || true)"
  if [[ -n "$prefix" && "$prefix" != "$root/install/"* && "$prefix" != "$root/install" ]]; then
    echo "Conflicting NVWA package: $pkg at $prefix" >&2; exit 2
  fi
done
# Shadow is opt-in at node level; this branch's dedicated run enables it.
export B123_SHADOW="${B123_SHADOW:-1}"
# Only an independently verified, pinned engine digest establishes the
# ordering contract. Never auto-enroll a same-name replacement.
export B123_KPT_ORDER="${B123_KPT_ORDER:-R9_CAMERA_YAW_CYCLIC}"
if [[ -z "${B123_EXPECTED_ROI_SHA256:-}" && -r "${HOME}/.config/nvwa/b123_roi.sha256" ]]; then
  read -r B123_EXPECTED_ROI_SHA256 _ < "${HOME}/.config/nvwa/b123_roi.sha256" || true
fi
export B123_EXPECTED_ROI_SHA256="${B123_EXPECTED_ROI_SHA256:-}"
# Keep the source revision and installed executables in lockstep.
# The receipt is local build output; it is never checked into Git.
receipt="$root/build/nvwa_br_tensorrt/b123_build_receipt"
verify_b123_binaries() {
  local prefix exe component
  prefix="$(ros2 pkg prefix nvwa_br_tensorrt)"
  [[ "$(realpath "$prefix")" == "$(realpath "$root/install/nvwa_br_tensorrt")" ||
     "$(realpath "$prefix")" == "$(realpath "$root/install")" ]] || {
    echo "[B123] Wrong installed prefix: $prefix" >&2; return 1;
  }
  for exe in "$prefix/lib/nvwa_br_tensorrt/br_b54_live" "$prefix/lib/nvwa_br_tensorrt/br_tensorrt_box_pipeline"; do
    [[ -x "$exe" ]] && LC_ALL=C grep -aFq B123_TOWER_CARDS_V4 "$exe" || {
      echo "[B123] Missing or stale binary: $exe; run bash scripts/b123.sh build" >&2; return 1;
    }
  done
  component="$prefix/lib/libbr_tensorrt_box_component.so"
  [[ -f "$component" ]] && LC_ALL=C grep -aFq B123_TOWER_CARDS_V4 "$component" || {
    echo "[B123] Missing or stale component: $component" >&2; return 1;
  }
  export B123_REQUIRED_PREFIX="$(realpath "$prefix")"
}
verify_b123_receipt() {
  [[ -r "$receipt" ]] && [[ "$(head -n 1 "$receipt")" == "$(git rev-parse HEAD)" ]] &&
    git diff --quiet HEAD -- || {
      echo "[B123] Source/build revision mismatch; run bash scripts/b123.sh build" >&2; return 1;
    }
  verify_b123_binaries
  tail -n +2 "$receipt" | sha256sum --check --status || {
    echo "[B123] Installed binaries changed since build; rebuild." >&2; return 1;
  }
  echo "[B123] VERIFIED BUILD $(git rev-parse --short HEAD) | $B123_REQUIRED_PREFIX | B123_TOWER_CARDS_V4"
}
case "${1:-}" in
build|build-all)
  git diff --quiet HEAD -- || { echo "[B123] Tracked source has local changes; commit or preserve them before building." >&2; exit 2; }
  rm -f "$receipt"
  executor_args=()
  if [[ "${2:-}" == --low-memory ]]; then
    executor_args=(--executor sequential)
  fi
  colcon build "${executor_args[@]}" --symlink-install --packages-select nvwa_interfaces nvwa_common nvwa_br_tensorrt \
    --cmake-args -DNVWA_BUILD_TENSORRT=ON -DCMAKE_BUILD_TYPE=${B132_BUILD_TYPE:-RelWithDebInfo}
  source install/local_setup.bash
  verify_b123_binaries
  {
    git rev-parse HEAD
    sha256sum "$B123_REQUIRED_PREFIX/lib/nvwa_br_tensorrt/br_b54_live" \
      "$B123_REQUIRED_PREFIX/lib/nvwa_br_tensorrt/br_tensorrt_box_pipeline" \
      "$B123_REQUIRED_PREFIX/lib/libbr_tensorrt_box_component.so"
  } > "$receipt.tmp"
  mv "$receipt.tmp" "$receipt"
  verify_b123_receipt
  if [[ "$1" == build-all ]]; then
    ros2 pkg prefix isaac_ros_apriltag_interfaces >/dev/null || { echo "Missing external Isaac ROS interfaces overlay" >&2; exit 1; }
    opencv_dir="$(python3 -c 'import yaml; print(yaml.safe_load(open("nvwa_optical_tag/config/csv_demo.yaml"))["b54_optical_build"]["ros__parameters"]["opencv_dir"])')"
    [[ -f "$opencv_dir/OpenCVConfig.cmake" ]] || { echo "OpenCV path missing: $opencv_dir" >&2; exit 1; }
    colcon build --symlink-install --packages-select nvwa_optical_tag --cmake-args "-DOpenCV_DIR=$opencv_dir" -DCMAKE_BUILD_TYPE=RelWithDebInfo
  fi
  ;;
test)
  source install/local_setup.bash
  colcon test --packages-select nvwa_common nvwa_br_tensorrt --event-handlers console_direct+
  colcon test-result --verbose
  ;;
run|run-all)
  source install/local_setup.bash
  verify_b123_receipt
  prefix="$(ros2 pkg prefix nvwa_br_tensorrt)"
  [[ "$prefix" == "$root/install/"* || "$prefix" == "$root/install" ]] || { echo "Wrong package overlay: $prefix" >&2; exit 2; }
  case "${2:-three}" in
    three) cfg=configs/bringup/b56_r9.yaml; export B56_ENABLE_IMU="${B56_ENABLE_IMU:-0}"; export B121_TRACKING="${B121_TRACKING:-0}";;
    det-seg) cfg=configs/bringup/b56_r9_det_seg.yaml; export B56_ENABLE_IMU="${B56_ENABLE_IMU:-0}"; export B121_TRACKING="${B121_TRACKING:-0}";;
    legacy) cfg=configs/bringup/b54_camera.yaml; export B56_ENABLE_IMU=0 B121_TRACKING=0;;
    *) echo "Select three, det-seg, or legacy"; exit 2;;
  esac
  if [[ "$1" == run ]]; then
    # Box only first; don't require Stone/Logo/Isaac for model A/B testing.
    unset B54_STONE_ENGINE B54_LOGO_ENGINE B54_AUX_SESSION
    exec bash scripts/b54_camera.sh --box-only "$cfg"
  fi
  exec bash scripts/b54_all_vision.sh run "$cfg"
  ;;
*) echo "Usage: bash scripts/b123.sh build|build-all|test|run|run-all [three|det-seg|legacy]";exit 2;;
esac
