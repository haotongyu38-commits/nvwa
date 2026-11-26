# B53 dual-camera TensorRT model routing

## Backend contract
- BR Pose, Seg, LED color, Logo and Mustika YOLO all run through the existing C++ TensorRT 10 nodes. No BR CPU/PyTorch/OpenVINO YOLO fallback.
- TR remains Intel OpenVINO.
- The supplied AprilTag Isaac CUDA project remains separate and unchanged.
- Each launched model node loads exactly one TensorRT engine. Its own worker serializes calls to that engine/context and keeps one latest-only pending image per camera. The shared round-robin queue prevents a busy head camera from overwriting the wrist camera's pending slot.
- Pose already had its own worker; Seg/LED/Logo/Mustika now use the same queue policy. The two camera streams share one engine per model; they do not create duplicate engine contexts or duplicate model VRAM per camera.

## Important resource boundary
The mode router filters image delivery; it does not unload an engine. Router diagnostics now report per-camera input age and warn when no recent image arrives (500 ms watchdog). Every launched model process allocates its engine and GPU buffers even when its mode bit is off. Use the launch enable flags to avoid loading engines that are not needed in the current deployment. To switch into a mode that needs a disabled model, restart with that model enabled. `ALL` requires all five nodes and may saturate GPU compute/VRAM; it is an explicit stress profile, not a recommended competition default. Each active model has its own CUDA stream/worker, so different models can execute concurrently; benchmark on the actual RTX 5070 Laptop GPU/TensorRT 10.13 system before raising the default 15 FPS/camera.

## Topics
The router subscribes to the real camera sources and republishes the same Image/header to:
- `/br/vision_input/head/{pose,seg,led,logo,mustika}`
- `/br/vision_input/wrist/{pose,seg,led,logo,mustika}`

Each model subscribes to its two configured topics using `image_topics` and `optical_frames`. It publishes one output topic; camera identity remains in `header.frame_id`. Consumers must preserve camera ID and exact acquisition timestamp when associating Pose, Seg, depth and CameraInfo.

Default camera topics and optical frames in the template are copied from `configs/cameras/br_dual_rgbd.yaml`: head Azure Kinect and wrist D455. Verify live `header.frame_id` and exact topics before deployment; do not silently rewrite calibration.

## Configure and launch
1. Copy `config/br_tensorrt_dual_camera.template.yaml` to a local params file.
2. Fill the actual TensorRT engine paths, ordered class names, Seg input/detection/prototype tensor names, mask coefficient count, and measured pixel-grid ID. Do not guess these from filenames.
3. Enable only nodes whose engines and manifests have passed `check_model_only`. The launch defaults to Pose only; other models are opt-in.
4. Build on the NVIDIA BR computer:
   `bash scripts/build.sh br`
5. Launch after the camera drivers are already publishing:
   ```bash
   ros2 launch nvwa_br_tensorrt br_tensorrt_vision_stack.launch.py \
     params_file:=/absolute/path/to/br_vision_stack.yaml \
     mode:=SURVEY enable_pose:=true
   ```
6. Change mode locally (not from TR):
   `ros2 param set /br_vision_mode_router mode BUILD_TOWER`
7. Observe routing and each model's output/diagnostics. A routed frame count proves delivery only, not successful inference or accuracy.

For BUILD_TOWER, enable Seg as well as Pose. For TRANSFER enable Pose, Seg, LED and Logo. For COLLECT_MUSTIKA enable Mustika. LOGO_ALIGN needs Logo. A mode bit sent to a disabled process is simply not consumed.

## Regression and acceptance
- `test_latest_camera_inference_worker.cpp` blocks the active inference, floods one camera's pending slot, then verifies the latest head frame and wrist frame are both processed serially. It also checks replacement and per-camera counters.
- The standard fast host suite compiles this test with `-pthread`; CTest registers it and TensorRT targets link `Threads::Threads`.
- This host regression was compiled and run with `-Wall -Wextra -Werror -pthread` in the isolated environment. It does not compile ROS/TensorRT nodes.
- The latest GitHub Actions runs for this branch still terminate with zero job steps. No CI pass is claimed. ROS Humble/TensorRT 10.13 compilation and GPU execution remain to be verified on BR hardware.
- No model FPS, VRAM, latency, precision or competition accuracy is claimed until measured with the actual engines and both cameras.


## B53-09 cross-process GPU admission and benchmark

All five BR TensorRT runtimes (Pose, Seg, LED, Logo and Mustika) now acquire the same host-local `flock` gate around H2D, TensorRT enqueue and D2H. The default lock is `/tmp/nvwa_gpu0.inference.lock`; override it consistently for every process with `NVWA_GPU_LOCK_PATH`. The kernel releases the lock if a process exits while holding it. This serializes inference across ROS processes; it does not unload engines or reduce the VRAM reserved by models that are already launched.

Each frame's remaining freshness budget is used as the maximum GPU-lock wait. A frame that expires before admission is dropped instead of waiting indefinitely. Generic YOLO runtimes and Seg report load-time free-memory snapshots; they also emit per-100-inference lock-wait, CUDA-stream and lock-hold measurements. Pose exposes the latest GPU fields in its diagnostics.

Run the cross-process lock regression through `scripts/test_fast_core.sh`. On BR, use the all-engine binding/resource smoke test:

```bash
bash scripts/benchmark_br_tensorrt_stack.sh /absolute/path/to/br_vision_stack.yaml
```

It loads all five configured engines together, runs finite-output binding smoke checks through the shared gate, and samples `nvidia-smi` at 200 ms intervals. It reports peak sampled VRAM usage. It does not claim model accuracy, competition FPS or sustained thermal stability. The lock provides mutual exclusion, not strict FIFO fairness; use the measured per-model wait times to decide whether a future central priority scheduler is warranted.
