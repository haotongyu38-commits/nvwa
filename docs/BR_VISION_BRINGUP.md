# BR vision integration (no motor control)

Build on NVIDIA BR: `bash scripts/build.sh br`. Export the existing one-class YOLO Detect Logo model on the deployment GPU: `bash scripts/export_br_logo_fp16.sh /path/to/best.pt`. Runtime expects a static batch-one NCHW RGB input with FP32 I/O and 5 raw output channels; internal FP16 is allowed. No physical corner coordinates are invented.

Run with existing camera drivers publishing configured topics:

```bash
NVWA_BR_ENABLE_LOGO=true bash scripts/run_br.sh vision
ros2 topic echo /br/vision/meic_logo_alignment
```

The camera hub selects one calibrated stream, not simultaneous multi-camera fusion. Set preferred_camera_id=head or wrist to lock it for debugging; alternatively choose a dedicated logo image and CameraInfo topic pair. The hub publishes matching info/depth before RGB and briefly waits for aligned depth. DDS ordering across topics is not guaranteed, so downstream acquisition checks remain mandatory. Neither camera extrinsics nor field dimensions are generated automatically.

The same br_camera_vision.launch.xml has opt-in enable_world, field_yaml, regions_yaml, rules_yaml, grasp_yaml and enable_task_certification. Only enable with measured/approved configuration and a healthy map-frame localization source. Reference builder may be launched for diagnostics but publication is explicitly disabled in this bringup. No controller command or velocity is launched here. Serial protocol unchanged.

CPU CI does not compile or run TensorRT GPU targets; actual model bindings, latency and precision remain hardware acceptance items.
