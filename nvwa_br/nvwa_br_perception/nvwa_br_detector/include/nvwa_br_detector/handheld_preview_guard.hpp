#pragma once

#include <string>

namespace nvwa::detector {

enum class CameraOnlyPreviewConfig {
  DISABLED,
  READY,
  FRAME_MISMATCH,
  GEOMETRY_DISABLED,
};

// Pure guard, shared by the startup check and unit tests.  A preview NEVER
// grants a robot-frame pose, a static-robot claim or permission to publish a
// graspable fact.  The transform is identity only for an identical frame.
inline CameraOnlyPreviewConfig check_camera_only_preview(
  bool enabled, const std::string & base_frame, const std::string & head_frame,
  bool require_geometry)
{
  if (!enabled) return CameraOnlyPreviewConfig::DISABLED;
  if (base_frame.empty() || head_frame.empty() || base_frame != head_frame) {
    return CameraOnlyPreviewConfig::FRAME_MISMATCH;
  }
  if (!require_geometry) return CameraOnlyPreviewConfig::GEOMETRY_DISABLED;
  return CameraOnlyPreviewConfig::READY;
}

// Candidates may only be displayed as *read-only* camera-frame previews.
// Do not confuse this with the formal semantic/track/fact admission gate.
inline bool camera_only_preview_eligible(
  const std::string & stage, const std::string & geometry_status,
  int instance_count, int instance_id, bool inside_roi)
{
  const bool preview_stage = stage == "CAMERA_ONLY_PREVIEW" || stage == "CAMERA_ONLY_PARTIAL";
  // P0-2/P0-3：DEGENERATE（多个平面但互不正交）也必须能进预览，但只能进
  // PARTIAL，绝不能进 PREVIEW——PREVIEW 隐含"尺寸已测"，而 DEGENERATE 不成立。
  // 真机实测：红色 350 方块正面连进了后方红色条幅，被判 DEGENERATE 后**静默消失**，
  // 于是界面上只剩一块 41% 不是红色的桌面反光被画成目标。拒绝理由是审计信息，
  // 不能让目标凭空不见。
  const bool partial_geometry = geometry_status == "OK" || geometry_status == "SINGLE_FACE_ONLY" ||
    geometry_status == "DEGENERATE";
  return preview_stage && partial_geometry && instance_count > 0 && instance_id >= 0 && inside_roi;
}

}  // namespace nvwa::detector
