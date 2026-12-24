#!/usr/bin/env bash
# Run the standard-library-only subset without ROS, Eigen, CUDA or OpenVINO.
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
ROOT="$(cd "$HERE/.." && pwd -P)"
TMP="$(mktemp -d)"
trap 'rm -rf -- "$TMP"' EXIT
CXX="${CXX:-g++}"
command -v "$CXX" >/dev/null
tests=(
  test_tower_repair_policy
  test_build_reference_window
  test_controller_command_window
  test_material_sequence
  test_material_checkpoint
  test_repair_opportunity
  test_repair_event_gate
  test_main_task_window
  test_mustika_sequence
  test_mission_rank
  test_mission_generation
  test_material_recipe
  test_logo_decode
  test_yolo_led_decode
  test_pose_seg
  test_b132_discovery
  test_b132_top_roi
  test_track_reference
  test_b132_card_stability
  test_b132_observed_tower
  test_preview_tower_semantics
  test_seg_mask_wire
  test_acquisition_cache
  test_depth_wait_budget
  test_fair_camera_scheduler
  test_vision_frame_tracker
  test_vision_frame_faults
  test_latest_camera_frame_queue
  test_latest_camera_inference_worker
  test_gpu_execution_gate
  test_frame_age_gate
  test_inference_latency
  test_model_mode_router
  test_tower_rules
  test_eight_tower_history
  test_repair_verification
)
failed=0
for name in "${tests[@]}";do
  echo "=== $name ==="
  if "$CXX" -std=c++17 -O0 -g0 -pthread -UNDEBUG -I"$ROOT/nvwa_common/include" \
       "$ROOT/nvwa_common/test/$name.cpp" -o "$TMP/$name" && timeout 30s "$TMP/$name";then
    echo "PASS $name"
  else
    echo "FAIL $name" >&2
    failed=$((failed+1))
  fi
done
printf 'Quick C++ regressions: %d/%d passed\n' "$((${#tests[@]}-failed))" "${#tests[@]}"
(( failed == 0 ))
