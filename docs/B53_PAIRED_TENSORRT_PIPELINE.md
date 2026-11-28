# B53 paired TensorRT Box pipeline

## Why the previous live test was slow

The 2026-11-27 D455 run showed TensorRT GPU stream times around 3.8–6.7 ms for Pose and Seg, while the reported capture-to-publish P95 was around 70–75 ms and the Pose input rate varied from 0 to about 18.5 FPS. This indicates that GPU kernel execution alone does not explain the end-to-end delay. Acquisition, image transport, CPU preprocessing/postprocessing and display scheduling must be measured separately.

## Runtime layout

```text
D455 color (1280x720x30)
        |
        v
one C++ BoxPipeline image subscription
        |
        v
one latest-pending-frame slot
        |
        v
one shared RGB/letterbox/CHW preprocessing pass
        |
        +-----------------------------+
        |                             |
        v                             v
Pose worker thread                Seg worker thread
own TensorRT context              own TensorRT context
own CUDA stream                   own CUDA stream
Pose decode                       Mask decode
        |                             |
        +--------------+--------------+
                       |
                       v
       same acquisition timestamp on both outputs
                       |
              debug image topic
                       |
                       v
       Python ROS executor thread + GUI main thread
```

The dispatcher waits until both model workers are free, then dispatches the same newest frame to both. While they work, incoming images replace the pending slot rather than forming an unbounded queue. This intentionally prioritizes current observations over stale backlog and guarantees Pose/Seg/debug-image timestamp identity.

Pose and Seg use distinct TensorRT execution contexts and CUDA streams on separate worker threads. Their GPU admission locks are model-specific in this paired executable, allowing cross-inference stream overlap in the same process. Each execution context is still used by only one worker thread. GPU overlap is a throughput experiment, not a guaranteed speedup: benchmark the full pipeline because streams contend for SMs, cache and memory bandwidth.

The preprocessing conversion from RGB interleaved pixels to planar float CHW is parallelized with OpenCV's parallel backend. Pose and Seg share the result instead of each resizing and converting the same frame.

## D455 profile

The default camera test enables only the color stream at 1280x720x30. Depth, synchronization and depth alignment are disabled because the current Box Pose/Seg path does not consume depth. This removes unused work from the camera driver during the accuracy/performance test.

To explicitly enable depth again for a later RGB-D test:

```bash
B53_ENABLE_DEPTH=1 bash scripts/b53_camera.sh
```

Depth is not consumed by this paired Box pipeline yet; enabling it only starts the camera stream.

## Build and run

From the B53 worktree:

```bash
git pull --ff-only
source /opt/ros/humble/setup.bash
bash scripts/build.sh br
source install/setup.bash
bash scripts/b53_camera.sh
```

The launcher opens one terminal and one GUI window. The GUI is split into:
- left: smooth live D455 color preview;
- right: the paired inference frame with exact-frame Pose and Seg overlays.

Press Q or Esc in the GUI, or Ctrl+C in the terminal, to stop the test.

Engine overrides:

```bash
POSE_ENGINE=/path/to/pose.engine SEG_ENGINE=/path/to/seg.engine bash scripts/b53_camera.sh
```

## Topics

- Input: `/br/wrist/color/image_raw`
- Pose: `/br/vision/cuboid_keypoints`
- Pose frame status: `/br/diagnostics/cuboid_frame_status`
- Seg masks/status: `/br/diagnostics/seg_frame`
- Paired debug frame: `/br/vision/debug/image`
- Pipeline performance: `/br/diagnostics/box_pipeline_stats`

The pipeline stats include camera input FPS, paired dispatch FPS, actual Pose and Seg completion FPS, overwritten pending frames, preprocessing time, per-model GPU time, decode time, worker wall time, rolling P50/P95/P99/max for preprocessing and model worker stages, expiration counts and errors.

## What is not claimed yet

The new code has been committed but has not yet been built or exercised on the user's D455/RTX 5070 machine. Do not claim a frame-rate or latency improvement until the user rebuilds and runs it. Compare camera FPS, paired FPS, preprocessing, Pose/Seg GPU time, decode time and P95 end-to-end latency under the same scene and lighting.

The next optimization should be selected from those measurements. CUDA Graph capture, pinned host buffers, RealSense/ROS2 intra-process composition and GPU-side Seg mask decoding are not enabled blindly; each should be justified by the measured stage that remains slow.
