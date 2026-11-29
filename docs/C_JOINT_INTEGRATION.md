# C desktop joint integration — C-F01..C-F10

This supersedes the cba31514 whole-robot-oriented prototype. Two independent sensors only: MID360 and D455. No robot_state_publisher/robot URDF, Nav2, motor control, arm, or TR. A/B54/main untouched; use a fresh shell, never source old NVWA overlays.

## Start

```bash
cd /data/workspace/nvwa_c_joint
git pull --ff-only
bash scripts/c_joint.sh models --source /data/workspace/nvwa_b54/models/b54
bash scripts/c_joint.sh build
bash scripts/c_joint.sh dry-run --profile mid360
bash scripts/c_joint.sh run --profile mid360
```

If not cloned: git clone --single-branch --branch C-AB-joint-integration git@github.com:haotongyu38-commits/nvwa.git nvwa_c_joint. Stop all old camera/driver processes first. B54 still needs its external Isaac ROS/OpenCV/TensorRT dependencies; source the external overlay only, not A/B54. Model sync copies four best.engine files from B54, replaces mismatched content atomically, verifies SHA256, refuses stale/missing source or unsafe symlink; stop runtime before syncing. No model binary in Git. For 19-tail device, confirm actual IP then python3 scripts/c_joint_lidar_config.py --host-ip ACTUAL_HOST --lidar-ip ACTUAL_LIDAR; use mid360_19 explicitly. No guessed address. The default uncalibrated run is L1 only.

```bash
bash scripts/c_joint.sh verify --seconds 20 --level 1
# after real calibration and independent clock evidence:
# bash scripts/c_joint.sh run --profile mid360 --calibration /absolute/cal.yaml --identity /absolute/current-rig.json
# bash scripts/c_joint.sh verify --seconds 20 --level 2
# bash scripts/c_joint.sh verify --seconds 60 --level 2 --fixed-track EPOCH:TRACK_ID
```

L1 sustained transport gates (provisional): RGB/depth >=10 Hz, raw LIO/lidar >=5 Hz, IMU >=50 Hz; each stream covers >=80% of same probe window, end gap <=0.5 s; B54 runtime verifier passes. L2 additionally >=90% bounded live pose coverage, >=30 RGB samples, real transformed geometry, healthy end, P95 waiting <=150 ms, valid calibration. Coverage denominator is received actual RGB header messages, not every physical sensor exposure; independent probe reports unmatched results and sidecar counters. L3 requires real independent physical measurements; NOT_RUN until then. Verification prints report directory with vision.log, probe.json, acceptance.json. --level selects exit status (0 PASS, 1 FAIL, 2 NOT_RUN/review required; a failing probe or vision also returns nonzero). L1 PASS is never L2/L3 PASS.

## Architecture

B54 in C mode stays optical-local. Publishes lightweight actual RGB/depth headers and independently observed optical target centers; no LIO subscription in B54, no color/flip algorithm change. C standalone Python process receives raw LIO camera_init/body and health and buffers <=24 pending records, <=64 pose samples, max 150 ms waiting, interpolation bracket <=180 ms, no extrapolation. Queue and health are independent of YOLO/RGB-D/GUI. It emits per-frame pose/target results, independent spatial consensus (not feedback to B54), explicit invalidation, session ID, epoch and counters. Runtime rates/latency still need measurement. No fabricated gravity or global TF. Rigid external calibration is not assumed.

Details: [acceptance](C_DESKTOP_ACCEPTANCE.md), [frames](C_DESKTOP_FRAMES.md), [calibration](C_DESKTOP_CALIBRATION.md), [bag](C_DESKTOP_BAG.md), [gravity](C_DESKTOP_GRAVITY_GATE.md), [future global](C_DESKTOP_GLOBAL.md).

For live calibration use actual current D455 serial; validator queries rs-enumerate-devices -s. MID360 serial is independently checked by operator in Livox Viewer/device label, because vendored driver does not publish a serial identity topic. Record hashes for identity, rigidity, independent timing and landmark report. Current tool solves matched independently measured 3D points; automatic point detection and hardware metrology are not implemented. Never calibrate with an identity placeholder. No runtime gravity use. LIO output reference is camera_init, not odom.

## Regression and evidence

```bash
bash scripts/c_joint_test.sh
bash scripts/c_joint_test.sh --ros
```

Locally executed pure Python subset (not ROS): 13 passed in 0.08 s. Files for c_joint_fusion_core, acceptance, calibrate and models and corresponding four test files were copied from GitHub source and verified by exact Git blob hashes. Tests cover bounded waiting, no extrapolation, queue overflow, invalidation, local/spatial separation, sustained stream gate, L1/L2/L3 separation, synthetic SVD/quaternion recovery, holdout/degenerate rejection and stale model replacement/identity. Full repository test suite, ROS C++ build, TensorRT execution, real bag, actual extrinsic, clock, gravity, physical accuracy, map registration and tower sites: NOT_RUN or UNKNOWN.

CI at 835f3392: fast host run 46232372923, Humble run 46232372896, C desktop run 46232372909 all failure. Four jobs show empty step arrays and log endpoint 404 BlobNotFound; root cause UNKNOWN, no false PASS. Container has no ROS Humble or direct GitHub network resolution. Existing CI not weakened; additional C-only workflow added. Local full compile/test remains mandatory.

A/B original baselines: A 4a38c2c, B54 deed51c6. No vendored upstream changes. Initial merge 1cb1cf55, prior prototype cba31514. C-F01..C-F10 commits preserve original branch history. All physical values, thresholds and model compatibility must be verified on actual rig.
