# 模型目录（不进版本库）

把导出的 ONNX 放在这里，文件名默认 `logo_yolo.onnx`：

```bash
env/yolo_run.sh python env/export_logo_onnx.py ~/logo_best.pt \
    --out src/custom/control/nvwa_tr_servo/models/logo_yolo.onnx
env/verify_onnx_cpp.sh \
    src/custom/control/nvwa_tr_servo/models/logo_yolo.onnx
```

要求（由 `env/export_logo_onnx.py` 保证）：固定输入 `1x3x640x640`、opset 12、simplify、FP32。
模型文件几十 MB，不提交；CMake 只在目录存在时安装，缺失不影响构建。

## Pose 模式需要另一个模型（**当前仓库里没有**）

`model.detector_type: pose` 需要**按 Pose 任务导出**的 ONNX（输出属性数 = `4 + nc + 3*k`），
而不是上面这个 detect 模型。`env/export_logo_onnx.py` 目前**没有** `task` 参数，只能导出
detect，所以 pose 模式暂时无法在本仓库内跑通。需要的导出形式：

```python
YOLO('best.pt').export(task='pose', format='onnx', imgsz=640, opset=12,
                       simplify=True, dynamic=False)
```

导出后先确认形状（最后一维 = `4+1+3*8 = 29`）再替换模型：

```bash
python3 -c "import onnx;m=onnx.load('<pose.onnx>');
print([[d.dim_value for d in o.type.tensor_type.shape.dim] for o in m.graph.output])"
```

用 detect 模型配 pose 配置时，节点会报出
`Pose 张量属性数与配置不符（期望 4+1+3*8=29）` 并按丢目标处理 —— 不会安静地给出错误结果。
另外 pose 模式**不支持 `model.backend: tensorrt`**（拿不到原始张量），会拒绝启动。
详见 `/data/workspace/yolo11_pose_logo_pnp_design.md`。
