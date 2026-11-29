# B54 模型目录

将自己的训练权重复制为下列文件（不要将普通检测 Logo 模型放进九点 Pose 目录）：

| 目录 | 模型 | 原始输出 |
|---|---|---|
| box_pose | 3 类、8 关键点 Pose | 31 通道 |
| box_seg | 3 类 Seg、32 mask coefficients | 39 通道 + prototype |
| stone | 单类五色石 Detect | 5 通道 |
| logo | 单类 MEIC 九关键点 Pose | 32 通道 |

每个目录使用 best.pt / best.onnx / best.engine。AprilTag CUDA 不需要 YOLO 权重。

从仓库根目录，在已有的 YOLO 训练环境（含 ultralytics、onnx、PyYAML）中执行：

```bash
python scripts/b54_export_models.py all --check
python scripts/b54_export_models.py stone
python scripts/b54_export_models.py logo
python scripts/b54_export_models.py all
```

输入尺寸由 models/b54/export.yaml 管理；默认箱体两个模型 960，Stone/Logo 640。箱体 Pose 和 Seg 尺寸必须一致。根据训练/既有部署尺寸修改此配置。

导出为静态 batch=1、无内置 NMS、FP32 ONNX，再用本机 TensorRT 10 trtexec 构建 FP16 engine 并进行推理冒烟检查。已有文件不覆盖。已有 engine 会保留，未自动重新验证；如需重建，先自行备份旧文件。

默认 bringup 配置已使用仓库内的路径，也仍支持手动填写外部绝对路径。原目录中的模型不会自动迁移。模型二进制默认被 Git 忽略，请单独备份、分发或使用 Git LFS 等明确管理方式。Engine 通常依赖 GPU 与 TensorRT 版本；换设备或版本后优先用 ONNX 重新构建。
