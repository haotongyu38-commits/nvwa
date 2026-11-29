# C-F04: desktop frame contract
- camera optical: actual D455 RGB header frame; x right, y down, z forward; local geometry/track IDs belong here.
- body: Point-LIO filter IMU body state, not the MID360 shell nor a robot link. Check upstream config before changing.
- camera_init: Point-LIO session-local world, reset on LIO restart/clock discontinuity; source /aft_mapped_to_init has this parent and body child. T_camera_init_optical = T_camera_init_body * T_body_optical. No global accuracy or gravity certification.
- odom: A's navigation convention from loam_interface + sensor_scan_generation + robot URDF; not the C desktop reference. Navigation TF can be future-dated/repeated, so not valid acquisition evidence.
- map: independently versioned global prior; absent in desktop mode. No invented map->odom.
The separate result topic /br/c_joint/spatial_result carries source_frame, reference_frame, LIO epoch, calibration version and source stamp. Invalid result has no reference pose. /br/c_joint/spatial_counters is a status snapshot, not a transform. Local B54 track_id is not an official site ID. No C TF broadcaster. Consumers must revoke cached spatial evidence on epoch change, invalid result or timeout (250ms), not alter local color/geometry.

Every sidecar result also carries session_id. An explicit invalidate result is published on reset even with no pending work. Never combine different session/epoch/calibration versions. Spatial consensus is diagnostic only.
