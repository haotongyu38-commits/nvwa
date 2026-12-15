# B132：实例分割模型替换记录（R9 v17 → tower_v3 yolo11s-seg）

分支 `b132-seg-v3`，起点 `3e0f40e`（b131-roi-shadow）。工作目录 `/data/workspace/nvwa_132`，
与 `nvwa_b131` 完全隔离：独立 worktree、独立 `build/` `install/`、独立 `nvwa_b132_debug_*`
采集目录、独立 ROS domain（22，131 是 21）。

## 1. 换了什么

| 项 | 旧 | 新 |
|---|---|---|
| 分割引擎 | `r9_box_instance_seg_fp16.engine`（R9 v17） | 同名文件，内容换成 tower_v3 训练的 `yolo11s-seg` |
| 备份 | — | `r9_box_instance_seg_fp16.engine.r9v17.bak` |
| sha256 | `f8ca13aac68c0ebb…` | `a731bb7be966fe0be0d75453054bbf371b9a6ee0cbcb1e8528b58e1acb655d8d` |
| 大小 | 12.5 MB | 26.6 MB |
| pose / roi 引擎 | 未动 | 未动（roi 摘要 `3cdd7c73…` 与既有钉值一致） |

训练来源：`/data/workspace/nvwa/runs/yolo11_tower/seg/weights/best.pt`
（yolo11s-seg，100 epoch，imgsz 640，tower_v3/task_seg，
box mAP50 0.9879 / mask mAP50 0.9539）。

## 2. 为什么能直接换（契约没变）

C++ 侧这三处是**硬编码**，不是配置：

```
tensorrt_box_pipeline_node.cpp:233   SegEngine(seg_path, "images", "output0", "output1", 3, 32)
trt_seg_runtime.hpp:32               isR9Layout(): 640x640 && 8400 anchors && channels_first
                                                  && channels==39(4+3+32) && proto 160x160
tensorrt_box_pipeline_node.cpp:235   与 pose 引擎输入尺寸必须相同
```

新引擎实测（`scripts/b132_seg_export.py --inspect`）：

```
输入 images   (1,3,640,640)      float32
输出 output0  (1,39,8400)        float32
输出 output1  (1,32,160,160)     float32
[契约] PASS
```

类别顺序保持 `0=block350_red, 1=block350_blue, 2=top200`——`scripts/b132_seg_export.py`
里对 `model.names` 做了强制断言，顺序变了会直接报错而不是静默错位。

预处理无需改：`trt_runtime.hpp:271` BGR→RGB、`:277` letterbox 填充 114、`:286` ×1/255，
与 ultralytics 一致。

## 3. 本次新增的防护

`scripts/b123.sh` 原本只对 ROI 引擎做了摘要钉住（`~/.config/nvwa/b123_roi.sha256`），
seg / pose 引擎被同名替换是**不会被发现**的。`scripts/b132.sh` 补上：

```bash
bash scripts/b132.sh engines   # 校验 models/b56/r9/SHA256SUMS + 契约自检
```

`build` / `run` / `debug` / `shadow` 前都会先跑这次校验，摘要不一致直接退出。

## 4. 日常使用

```bash
cd /data/workspace/nvwa_132
bash scripts/b132.sh engines     # 引擎自检
bash scripts/b132.sh build       # 编译
bash scripts/b132.sh check       # 单元测试（不需要 GPU/相机）
bash scripts/b132.sh run         # 起车
bash scripts/b132.sh debug       # 采集会话（目录 ~/nvwa_b132_debug_*）

# 引擎级 GPU 验证（编译后可用）
source /opt/ros/humble/setup.bash && source install/local_setup.bash
ros2 run nvwa_br_tensorrt br_tensorrt_seg --ros-args \
  -p engine_path:=$PWD/models/b56/r9/r9_box_instance_seg_fp16.engine \
  -p input_tensor:=images -p detection_tensor:=output0 -p prototype_tensor:=output1 \
  -p class_names:="[block350_red,block350_blue,top200]" -p mask_coefficients:=32 \
  -p check_model_only:=true

# 新旧模型并排实时对比（相机或 dump 回放）
~/miniconda3/envs/yolo11/bin/python scripts/b132_seg_live_compare.py \
  /home/yht/b54_model_backups/seg_v17_20261129_163529/best.pt \
  /data/workspace/nvwa/runs/yolo11_tower/seg/weights/best.pt \
  --source cam:/dev/video6
```

## 5. 回滚

```bash
cd /data/workspace/nvwa_132/models/b56/r9
mv r9_box_instance_seg_fp16.engine r9_box_instance_seg_fp16.engine.new.bak
mv r9_box_instance_seg_fp16.engine.r9v17.bak r9_box_instance_seg_fp16.engine
# 再把 SHA256SUMS 里 seg 那行改回 f8ca13aac68c0ebb…
```

## 6. 未完成 / 待复测（诚实清单）

1. **`seg_confidence: 0.5` 是旧 nano 模型调定的值**，新模型置信度分布不同，必须在 B131
   实拍帧上重标；同理 `nms_iou: 0.5` 与低置信提案阈值（代码里 0.30）也要复测。
2. **延迟**：`yolo11s-seg` 计算量约为原 nano 版的 2~3 倍，需看 `box_pipeline_stats`
   的 `seg_gpu_ms` / `seg_decode_ms` 是否仍在 prepass/final 预算内；超了就换
   `yolo11n-seg` 重训（保持 640 契约，不要改 imgsz）。
3. **精度没有真值结论**：B131 dump 帧无标注，下面的对比只能说明一致性与数量：
   - 8 帧（stride=5）统计：旧模型 90% 检测判成 `top200`，新模型以 `red/blue` 为主；
   - 与运行时记录掩码对上 15/16（旧 10/16）。
   要精度结论必须采 30~50 帧标注后跑 val。
4. **域差异**：训练域 848×480 / fx=447 / 合成渲染，部署域 1280×720 / fx≈633 / 实拍。
   两者都是 16:9，350 mm 方块占画面宽度都在 ~12%，尺度接近；风险主要在光照与纹理。
5. `.engine` 不入库（`.gitignore` 已加），只提交 `SHA256SUMS` 与
   `r9_box_instance_seg_fp16.json` 来源清单，换机器需按文档重新导出。

## 7. 本机验证结果（2026-12-15 23:20）

| 步骤 | 结果 |
|---|---|
| 引擎摘要校验（三个） | PASS |
| 新 seg 引擎契约自检 | PASS：`images [1,3,640,640]` → `output0 [1,39,8400]`、`output1 [1,32,160,160]` |
| GPU 直接执行（TensorRT python，4 帧真实 dump） | 输出全有限，最高 conf 0.725，proto 形状正确 |
| `bash scripts/b132.sh check` | rc=0：7 个 C++ 单元测试 + `b54_debug_capture.py --self-test` + `test_b131_audit.py` 全 PASS |
| ROS 节点加载引擎（`br_tensorrt_seg check_model_only`） | `SEG_BINDING_SMOKE_PASS`，GPU 加载增量 58 MB，`gpu_stream_last_ms=3.042` |
| colcon 编译 | `Summary: 3 packages finished [3min 18s]`（Release + 4 路并行） |

编译用的是 `B132_BUILD_TYPE=Release`：本机 15 GB 内存下 RelWithDebInfo 的单个编译单元实测
RSS 5.3~5.7 GB（`tensorrt_box_pipeline_node.cpp` 这种大文件），2 路并行就会把可用内存压到
1 GB 以下并触发 OOM；Release 去掉 `-g` 后单单元只有 ~1.1 GB，可以安全开 4 路并行。

如需带调试符号的版本：

```bash
B132_BUILD_TYPE=RelWithDebInfo MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 \
  bash scripts/b123.sh build --low-memory
```
