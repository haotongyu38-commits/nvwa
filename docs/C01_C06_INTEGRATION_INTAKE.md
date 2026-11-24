# C01 / C06 integration intake (2026-11-24)
Status: diagnostic only. No motion authorization, no ROS or hardware acceptance.

Pinned inputs:
- main f024701c506cc0655b1709395489fac6beb8828f
- A 1cf1764da6ccd59e4002aed99f57a843adcc85ec
- B21-rgbd-closeout aa5ed8e3c02a22f6c3b5a7bce9f09405daeb1d9a
- A/main merge base 751fbd1642080a490649056106cb52fbc0d8b7c7

C was created from main then fast-forwarded to B (draft PR #2 remains untouched).
A and B are merged on C using the pinned common ancestor and both CMake resolutions. Full ROS build remains pending.
Three-way file tree inspection against the common ancestor identified two paths changed differently by both sides: nvwa_common/CMakeLists.txt and nvwa_interfaces/CMakeLists.txt. Preserve B's three extra regressions and MaterialRecoveryAdvice/Stop messages plus A's tracking library and new R7 interface registrations. Two conflicting file paths were resolved using a three-way Git tree comparison; no local git merge command was run.

## C01
- A has nested duplicate manifest names nvwa_br_mission and nvwa_br_world, with different dependencies. Audit consumers and colcon discovery before choosing a canonical implementation. Do not remove algorithms to resolve duplication.
- scripts/c01_preflight.py inspects tracked source layout, canonical package counts and explicit quoted interface registrations. It deliberately flags nested tracked manifests even if colcon would skip them. It is not a colcon discovery or semantic ABI test.
- The preflight source is present. During remote merge, interface registrations and CMake source paths were checked against the intended tree; Python self-test and ROS build are not independently verified in this merge session.

## C06 source audit (not yet fixed)
- A ChassisVelocityGate already denies ODOM_ONLY and canceled navigation. It records localization_stamp_s_ but resolve() does not check its age; a stale healthy state can remain accepted.
- resolve() checks command age only against an upper bound, and lacks finite-number checks and same-command correlation. Equal speed magnitude does not establish identical direction or identity.
- A VelocityArbiter falls back from expired higher-priority requests to lower-priority requests. C must ensure mode changes and faults invalidate old requests and require explicit reauthorization.
- A gate publishes /br/controller/cmd_vel_requested; B serial node consumes it, with enable_serial off by default. This is not yet proof of unique runtime publisher or physical stop.
- Keep serial disabled; no wire-format changes. Require independent stop feedback before mechanical operation.

## CI blockers
- A ROS workflow 45400919000, job 138468968449: missing Livox-SDK2/lib/amd64/liblivox_lidar_sdk_shared.so required by liblivox_ros_driver2.so; 5 packages finished, 1 failed, 1 aborted, 50 unprocessed. Resolve SDK dependency provisioning without editing vendored algorithms.
- B fast workflow 45401948898 passed; full ROS run 45401948903 was still running at intake.
- Local Ubuntu worktree, actual ROS build and test, hardware data replay and physical acceptance are pending. Do not mark C01/C06 complete.

## Local continuation
From the existing A repository, use git status, git branch -avv, git worktree list, git log, git reflog, git fetch origin; create a new worktree tracking origin/C only when the path and local branch are unused. Do not switch A/B. A merge is already committed on C; run preflight and colcon list, review nested manifests/API compatibility and fix CI dependencies before building. Commit only reviewed changes to C. All real executors remain disabled.

## Remote merge status
C keeps the full A-side additions and all changes made on the C/B side since the common ancestor, with the two CMake files reconciled. Duplicate/nested package manifests remain intentionally intact pending C01 review. The merge is not production-ready; no actuator execution is authorized.
