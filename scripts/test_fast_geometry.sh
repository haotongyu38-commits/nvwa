#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
ROOT="$(cd "$HERE/.." && pwd -P)"
TMP="$(mktemp -d)"
trap 'rm -rf -- "$TMP"' EXIT
CXX="${CXX:-g++}"
EIGEN="${EIGEN_INCLUDE_DIR:-/usr/include/eigen3}"
[[ -f "$EIGEN/Eigen/Core" ]] || { echo "Eigen headers required: $EIGEN" >&2; exit 1; }
tests=(test_b132_plane_consensus test_task_clearance test_rendered_clearance test_logo_alignment test_logo_target_binding test_placement_prefix test_pose_hypothesis test_multi_camera_pose test_tower_tracks test_top_consensus test_tower_layer_assembler test_tower_view_coverage test_top_color_evidence test_face_corner_fit test_led_observer test_tr_panel_state test_tr_panel_projection test_masked_geometry test_mustika_fit test_mustika_distances test_preview_size_evidence test_preview_class_stability test_weighted_preview_fusion test_physical_preview_rules test_physical_preview_cad test_b53_rgbd_sync test_rgbd_recovery_regions)
failed=0
for name in "${tests[@]}";do
  if "$CXX" -std=c++17 -O0 -g0 -UNDEBUG -I"$ROOT/nvwa_common/include" -I"$EIGEN" "$ROOT/nvwa_common/test/$name.cpp" -o "$TMP/$name" && timeout 60s "$TMP/$name";then
    echo "PASS $name"
  else
    echo "FAIL $name" >&2; failed=$((failed+1))
  fi
done
printf 'Geometry regressions: %d/%d passed\n' "$(("${#tests[@]}"-failed))" "${#tests[@]}"
(( failed == 0 ))
