# C line: A + B54 desktop joint bringup

Baselines: A `4a38c2c934fd346e90ed6351ad3b070f2a4d9b95`, B54 `deed51c69a4c2c86022638d982d82482f793ec12`; both are parents of merge `1cb1cf553d1c723a3c0be637fe6482d91cf2b3a8`. C only; original branches unchanged.

## Quick start

Use a fresh shell (ROS Humble, external Isaac ROS overlay if needed, no old NVWA overlay). Model files are ignored by git; copy the actual four engines from the tested B54 checkout without overwriting any existing files.

```bash
cd /data/workspace && git clone --single-branch --branch C-AB-joint-integration git@github.com:haotongyu38-commits/nvwa.git nvwa_c_joint
cd /data/workspace/nvwa_c_joint
rsync -av --ignore-existing --include='*/' --include='*.engine' --exclude='*' /data/workspace/nvwa_b54/models/b54/ models/b54/
ip -4 addr show
ip neigh show
# If using the 19 device, confirm actual device IP and host IP first:
# python3 scripts/c_joint_lidar_config.py --host-ip ACTUAL_HOST --lidar-ip ACTUAL_LIDAR
bash scripts/c_joint.sh build
bash scripts/c_joint.sh dry-run --profile mid360
bash scripts/c_joint.sh run --profile mid360
# or explicitly configured mid360_19 (do not launch both)
# bash scripts/c_joint.sh run --profile mid360_19
```

In another clean terminal in the same checkout:
```bash
bash scripts/c_joint.sh verify --seconds 20
```

For separate tests use `bash scripts/c_joint.sh lidar --profile mid360` or `bash scripts/c_joint.sh vision`. No Nav2, TR node, motor control, or remote DDS traffic is launched. All use BR domain 21, localhost only. Stop old camera/driver first. Do not run simultaneously with original workspaces. Existing B54 Isaac ROS/OpenCV paths must match the host.

## Fusion contract

Point-LIO source `/aft_mapped_to_init` carries camera_init -> body (filter's IMU state), original lidar measurement stamp, full quaternion. Do NOT confuse body with lidar shell. A's loam_interface left-multiplies a first-frame URDF transform; sensor_scan_generation republishes navigation TF with lookahead and a new stamp. Neither is evidence of exposure-time pose. C avoids that TF for tracking. Raw pose + rigid T_body_optical (measured, no default) yields T_camera_init_optical. The B54 C-only consumer uses linear interpolation and quaternion SLERP within 180 ms bracket, no extrapolation, original camera image stamp, fresh A LocalizationHealth. Frame mismatch, stale pose/health, clock rollback, jump, or gap invalidate reference. Three consecutive available frames before recovery; existing track reference resets consensus on loss/recovery. No blocking wait in the vision path. Actual coverage may be poor at 10 Hz raw LIO; measure before changing scheduling or rates. Covariance is UNKNOWN; not a precision claim. No new TF broadcaster.

Calibration config: copy `configs/bringup/c_joint_calibration.example.yaml` to a local file, measure T_body_optical using rigid target/plane alignment and known IMU-to-lidar transform, cross-check rotations/translations from multiple distances and tilted poses, record serials, calibration version and independent residual report. The source report and identity fields are required, but the validator checks format, not truth. If camera moves relative to MID360 during work, do not enable fixed calibration; use real joint state + verified dynamic transforms in a future implementation. Keep verified=false until measured. Invoke `bash scripts/c_joint.sh run --profile mid360 --calibration /absolute/local/calibration.yaml` only after verification. Match actual image header frame and physical device identities. No guessed static transform or default extrinsic.

The B54 diagnostic `c_optical_up_candidate` is R^T*[0,0,1] using Point-LIO configured gravity axis, not yet a verified gravity reference. Check stationary initialization, actual gravity alignment, clock and physical slope/tilt before using it to judge color or stack orientation. Existing optical/level-based flip decision remains available independently and is not certified as true gravity. Existing B54 flip planning does not use unverified base TF in C mode. No actuator authorization.

## Global localization and field

Initial mode is odom-only; aggregator has require_global_localization=false (global_pose_valid stays false). No fake map->odom; no small_gicp startup in first joint test. For a separate GICP phase use the A evidence contract and real map, real producer, registration sequence/epoch/map ID checks. No TR/vision moving target anchor. Eight field tower coordinates, platform heights, actual calibration, lidar IP/device identity and gravity accuracy are UNKNOWN. Do not assign track IDs to official tower IDs. No execution authorization.

## Evidence and acceptance

Run `python3 -m pytest tests/layering tests/localization -q` and `colcon test --packages-select nvwa_common nvwa_br_tensorrt point_lio_adapter nvwa_localization_health --event-handlers console_direct+`, then `colcon test-result --verbose`. New test_c_joint_pose covers interpolation, full rotation, stale/future/no bracket, frame mismatch and clock rollback. C probe samples camera-info, IMU, raw/converted odometry, health, registration and actual B54 diagnostic reference; reports posthoc bracket coverage separately from live usage. Header age is not physical latency, camera info is only a proxy. Verify actual fixed-target coordinates and RMS/P95 with independently measured target; stationary, translation, rotation, ramp, disconnection/recovery, clock rollback, multi-target, long-duration. Collect real data before declaring PASS.

Status: source merge and Git checks only; ROS build, tests in target environment, TensorRT runtime, hardware, calibration, global registration, eight tower bindings and performance NOT_RUN/UNKNOWN. A/B existing tests must remain strict; no upstream vendored code changes in C. C is a joint desktop test, not production-ready or competition-safe certified. 

### GitHub CI observation

At commit `ac4d47c0dd6676548a646776c7c0d3a2535ef474`, both [Humble build](https://github.com/haotongyu38-commits/nvwa/actions/runs/46230532168) and [fast regressions](https://github.com/haotongyu38-commits/nvwa/actions/runs/46230532179) reported failure. Job step lists were empty and log downloads returned BlobNotFound. Cause UNKNOWN: cannot infer compilation failure or success. The local clean build and full regression suite are required before hardware acceptance. The joint verify command now runs both checks even if the first fails and returns a nonzero status if either fails.
