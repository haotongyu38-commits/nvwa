# BR YOLO11-Pose model landing directory
Copy the trained model into this path on the **BR mini PC**, no Python runtime needed:
- `models/br/tower_pose/best.engine`: required by the C++ TensorRT 10 runtime
- `models/br/tower_pose/best.pt`: optional untracked training checkpoint, **not consumed by the C++ runtime**
- `models/br/tower_pose/model_manifest.yaml`: record exact model classes, keypoint index order, input dimensions, TensorRT I/O tensor dtype and output layout.

Example:
```bash
cd /data/workspace/nvwa
mkdir -p models/br/tower_pose
cp /your/training/output/best.engine models/br/tower_pose/best.engine
ros2 launch nvwa_br_pose_fusion br_vision_pipeline.launch.xml \
  engine_path:=/data/workspace/nvwa/models/br/tower_pose/best.engine
```
Required class IDs: 0=block350_red, 1=block350_blue, 2=top200; eight keypoints must match the established R8 CAD vertex order. `best.pt` alone cannot be loaded by TensorRT C++. The engine must match the BR hardware and current TensorRT runtime; do not treat its existence as proof of compatibility.
