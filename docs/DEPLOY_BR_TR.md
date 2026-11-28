# Two PC deployment — BR NVIDIA GPU vs TR Intel OpenVINO
Both independent Ubuntu 22.04 / ROS2 Humble / C++17 systems. During a match, TR and BR must not exchange runtime messages.

## BR
All BR YOLO inference MUST use the C++ TensorRT 10 backend: tower Pose, tower Seg, LED color Detect, Logo Detect and Mustika Detect. No CPU, PyTorch or OpenVINO inference fallback on BR. CPU-only CI builds geometry and routing code, not a YOLO inference backend. The original Isaac CUDA AprilTag project remains unchanged and separate. TR remains Intel OpenVINO. Model availability is checked at build/deployment; actual engine compatibility and accuracy require real GPU tests.

Train with Ultralytics externally; the official CLI export is explicitly allowed for model conversion only.
```bash
scripts/export_br_fp16.sh /absolute/path/to/BR/best.pt
scripts/build.sh br
scripts/run_br.sh vision
```
BR file: `models/br/tower_pose/best.engine`. Do not move an engine between mismatched GPU/TensorRT versions. The engine is built FP16, but TensorRT may retain float32 I/O tensors. The existing C++ node requires float32 bindings and raw 31-channel keypoint output and fails on unsupported layouts. Test actual runtime before enabling anything else.
BR script expects an external camera driver already publishing `/br/camera/color/image_raw`. It never starts navigation, manipulator or UART motors by default.

## TR
Export a **separate TR visual-assist YOLO11 Detect** (not BR's YOLO11 Pose):
```bash
scripts/export_tr_openvino.sh /absolute/path/to/TR/detector.pt
scripts/build.sh tr
scripts/run_tr.sh
```
TR files: `models/tr/vision/model.xml` and `model.bin`.
TR `nvwa_tr_openvino` C++ detector defaults to CPU and publishes `/tr/vision/detections` only. It expects raw 4+nc class-channel YOLO11 Detect, float32 I/O, no built-in NMS, 640 static input, and already-running USB camera driver publishing `/tr/camera/image_raw`.
`TR_CLASSES` in `configs/deployment/tr.env` MUST match the checkpoint metadata. There is no MEIC LOGO PnP on TR. Remote controller retains priority.

## Auto start: opt-in
```bash
scripts/install_autostart.sh br install  # execute on BR
scripts/install_autostart.sh tr install  # execute on TR
scripts/install_autostart.sh br enable   # only on BR after validated
scripts/install_autostart.sh tr enable   # only on TR after validated
systemctl --user start nvwa-br.service
systemctl --user status nvwa-br.service
journalctl --user -u nvwa-br.service -f
```
Never enable both services on the same PC. No sudo in scripts; for headless boot user linger requires explicit admin configuration.

## Safety and scope
- All services default to perception-only, not autonomous motion.
- `scripts/stop_all.sh br|tr` stops ONLY that user's corresponding NVWA systemd service.
- No automatically invented field geometry, RGB-D drivers, USB calibration, or genuine actuators.
- Do not install random packages or alter CUDA/TensorRT on an existing machine.
- 200 Hz MEIC serial remains independent, disabled unless explicitly launched.

## Model preflight (no camera, no actuator)

After building on each target host, use `bash scripts/preflight.sh br` or `bash scripts/preflight.sh tr`. It reads the corresponding local env, verifies files/executables and optional export checksums, then invokes the exact compiled inference backend in check_model_only mode. Three warmup runs plus 20 constant-image forward passes by default, reporting p50/p95/max wall time. No image or controller topics are created in this mode. These times exclude camera acquisition, preprocessing, postprocessing, pose fusion and ROS transport. They do not establish model accuracy. Model semantics/class order, 8 keypoints and measured camera calibration remain separate tests.

Copy role-specific env examples (BR domain 21, TR domain 22) and use that same domain for all camera/navigation nodes of that robot. Existing deployment environments are not rewritten. Domain separation is not a security boundary; network isolation remains an operational requirement. The scripts require an explicitly configured domain and CPU on TR. Never start both robots using the same domain.

BR optional Logo and Mustika are controlled with NVWA_BR_ENABLE_LOGO/NVWA_BR_ENABLE_MUSTIKA; the latter requires its own engine and measured radius in metres. External-camera disabled profile requires explicit launch for optional detectors. The launch scripts remain perception-only. The preflight does not install packages, change CUDA, open a serial device, or verify physical safety.
