# B53 Box Pose + Seg 基线报告（阶段 1，PARTIAL）

日期：2026-11-26。源码基线 4e26a4701d6219fc8832fb8afe835f606a51c9c2。当前没有实拍定量精度结果，不进入阶段 2 大规模修复或阶段 3 外围开发。本报告非最终验收。

## 本轮实际执行结果
在独立 Linux 容器用 g++ 14.2.0、C++17、-O0 -g0 -UNDEBUG 编译并运行原有三个测试；四个依赖头文件与三个测试源码均通过 git hash-object 核对，与基线 tree 中 blob SHA 完全一致：
| 测试 | blob SHA | 结果 |
|---|---|---|
| test_yolo_pose.cpp | adfcd13a912e967371838598b61052c75140ef72 | SYNTHETIC_ONLY，exit 0 |
| test_pose_seg.cpp | 1a67f7a36add1c3b3944626a91abb769acffb44c | SYNTHETIC_ONLY，exit 0 |
| test_seg_mask_wire.cpp | dd7ef47361abaa43338ce0c57ae1bc01cf8c8a24 | SYNTHETIC_ONLY，exit 0 |

stdout:
```
YOLO11-Pose 31-channel decoding + NMS tests passed
PASS Seg decoder, explicit association and mask-depth erosion
PASS RLE bounds, overlap, malformed fields and original-grid mask containment
```
头文件 blob：yolo_pose_decode.hpp b57ecf46a65c15ba5e3148ab336949747fd64406；yolo_seg_decode.hpp dd8e7f9af6624bd3534975a861479f9600033bdc；pose_seg_association.hpp a41472a71d924c7a1355ed153816829faf6e0b4e；seg_mask_wire.hpp e0e4cdaf5f849107690e5367d922dc68f4efeebe。
复现（在基线 checkout 根目录执行，不启动 ROS/模型）：
```bash
set -e
for t in test_yolo_pose test_pose_seg test_seg_mask_wire; do
  g++ -std=c++17 -O0 -g0 -UNDEBUG -I nvwa_common/include nvwa_common/test/$t.cpp -o /tmp/b53_$t
  /tmp/b53_$t
done
```
测试覆盖 31 通道、NMS、逆 letterbox、Seg tensor layout、类映射、错相机/时间/像素网格、mask erosion 和 RLE；不覆盖真实神经网络输出。没有禁用或跳过已有失败测试。全量 CI 当前 failure，见审计；没有 ROS、Eigen、TRT 的测试执行条件。

## 模型与数据清单（路径仅来源于既有任务书和训练脚本，不代表文件存在）
- 旧 Pose：/home/yht/runs/pose/train/weights/best.pt
- 旧 Seg：/data/workspace/nvwa_update/r9/runs/r9_yolo11n_seg_2300/weights/best.pt
- R9 v1.5 计划输出：/data/workspace/nvwa_update/r9/runs/r9_pose_v1_5_ft/weights/best.pt 和 r9_seg_v1_5_ft/weights/best.pt（同一 runs 目录）。
- 计划数据：/data/workspace/nvwa_update/r9/datasets/r9_merged_v1_5/{pose,seg}/dataset.yaml。计划训练日志/报告目录：/data/workspace/nvwa_update/r9/runs/r9_v15_pipeline_state。
- 现有训练脚本声明 imgsz=960、seed=42、AdamW；当前实际训练是否完成、实际 args.yaml、权重哈希和 engine 路径未知，不能把计划参数当实测。旧权重必须保留。
- 预期三类 block350_red, block350_blue, top200；Pose 8x3。实际 engine 必须通过 manifest 和加载核对，不仅验证通道数。Seg 类顺序、mask 系数、tensor 名必须从实际导出读取。

## 指标与阶段 1 阻塞
| 指标 | 合成数据 | 真实数据 |
|---|---|---|
| Pose Precision/Recall/mAP50/mAP50-95、OKS、PCK、各点像素误差 | NOT_TESTED | NOT_TESTED |
| 8 点几何关系、PnP 重投影、三维误差、抖动 | NOT_TESTED 本轮 | NOT_TESTED |
| Seg mask AP/IoU/Dice/边界/遮挡 | NOT_TESTED | NOT_TESTED |
| PT/TRT 同图对照、TRT 10 实际构建、模型加载 | NOT_TESTED | NOT_TESTED |
| 相机同步、双相机、端到端 P50/P95/P99、VRAM/GPU、长时间稳定性 | NOT_TESTED | NOT_TESTED |

只有人工张量/关联回归通过，不是模型指标。历史用户报告：蓝块漏检、普通红/蓝块误判 top200、框及关键点跳动；没有取得带真值的固定实拍原图和对应模型，不能量化失败率或确定根因。优先排查：模型/数据域、部署前后处理、几何/同步；这是排查顺序，不是已证明的根因排名。

## 实机下一步（只测试，不训练、不覆盖模型）
1. 在用户 BR 机器只读核对 git status、branch、SHA、nvidia-smi、实际训练 args.yaml/results.csv/test json、数据集 YAML、模型和 engine sha256sum。训练仍运行时不并行启动重负载推理或 colcon；不得修改用户训练目录。
2. 使用旧 Pose/Seg 与实际完成的新权重分别进行测试；同一独立固定图集、同一阈值、imgsz、rect/letterbox 与 NMS；记录原图、相机、帧/批次、模型 hash、PyTorch 和 TRT 原始 tensor 及解码结果。先匹配输入张量和 raw 输出，再比较实例框、类、关键点/Mask，最后对照实际 C++ runtime；Ultralytics engine backend 对照不等于 C++ 解码验证。PyTorch 仅离线对照，BR 生产仅 TensorRT 10。
3. 检查实际标签：Pose 每行 29 数值、类/归一化坐标/v=0/1/2、合法对称映射、颜色方向；Seg 多边形有效、实例边界、同色相邻、部分出画；按采集场景分组隔离 train/val/test，检查重复与近重复，报告遮挡分布。固定 test 不调阈值。
4. 实拍分别 D455 wrist / Azure Kinect head；实际 topic、frame、K/D、RGB/Depth stamps 从驱动确认。覆盖正面/斜视、近中远、不同高度与光照、遮挡、同色/异色邻接、运动模糊、不同背景、部分出画和空场。每组保存原图和标注；不强制绕塔/俯视/看背面。
5. 单模型逐个启动，先已有 Pose check_model_only 和 Seg check_model_only，再隔离 ROS 域下验证 Pose only / Seg only / Pose+depth / Pose+Seg+depth 诊断 / 双相机。Seg 需填写实际 tensor 名、mask count、类别、pixel_grid；不猜参数。现有 br_masked_geometry 只发诊断，不当正式融合通过。只读观察，不启动运动控制。
6. 同一实拍集统计每类 P/R/AP、OKS、逐点误差、对称感知 PCK（明确尺度和合法置换，双色单独语义方向）、mask IoU/Dice/边界、位置及抖动；错误案例保留原图、GT、模型输出、拒绝原因。报告采样数和 P50/P95/P99，区分推理与端到端、缺失/拒绝率。机械精度门限待实测容差制定。

决策：暂不追加训练，不改网络结构，不放宽几何门限。实际 PT/TRT 对比和真实留出集缺失，是否重训 UNKNOWN；需要采集或提供独立实拍留出集。完成这些证据之前，Box Pose+Seg 不具备真实验收 PASS，统一 YAML 和外围模块继续冻结。


## 现场相机直测（不新增测试工具）

使用现有 ROS2 节点，不需要编写/安装额外测试程序。先启动相机驱动，并确认实际 RGB topic 正在发布。仓库相机配置默认：
- wrist D455：`/br/wrist/color/image_raw`，frame 应核对为 `d455_color_optical_frame`
- head Azure Kinect：`/br/head/color/image_raw`，frame 应核对为 `azure_color_optical_frame`

在 BR 机器：
```bash
cd /data/workspace/nvwa
source /opt/ros/humble/setup.bash
source install/setup.bash

# 确认相机 topic 和频率
ros2 topic list | grep -E '^/br/(head|wrist)/color/image_raw$'
ros2 topic hz /br/wrist/color/image_raw

# 确认 TensorRT Pose 节点已编译
ros2 pkg executables nvwa_br_tensorrt | grep br_tensorrt_pose

# 找到真实 Pose engine；只读列出，不自动选取
find models /data/workspace/nvwa_update/r9/runs -type f -name '*.engine' -print 2>/dev/null
```

如果可执行文件不存在，且当前没有其他训练/编译任务占用机器，再执行 `bash scripts/build.sh br`；这会启用 TensorRT 10 构建。不要使用 CPU 构建结果冒充 BR GPU 节点。

先只测 D455 wrist（将 ENGINE 改为实际 Pose engine 的绝对路径）：
```bash
ENGINE=/absolute/path/to/pose.engine
ros2 launch nvwa_br_tensorrt br_tensorrt_pose.launch.xml \
  engine_path:="$ENGINE" image_topic:=/br/wrist/color/image_raw
```

另开终端观察真实输出：
```bash
source /opt/ros/humble/setup.bash
source /data/workspace/nvwa/install/setup.bash
ros2 topic echo /br/vision/cuboid_keypoints
ros2 topic echo /br/diagnostics/cuboid_frame_status
ros2 topic echo /br/diagnostics/cuboid_inference_stats
```

先拍摄静止的单个红色塔基、蓝色塔基、塔顶；再测试斜视、相邻同色块、遮挡和运动。检查 `CuboidKeypoints` 的 `class_id`、`confidence`、8 个 `keypoints` 和各自置信度；诊断状态必须是新鲜帧且没有过期/推理错误。记录终端输出并保留原始相机图像。然后停止节点，换 head Azure topic 单独测试：
```bash
ros2 launch nvwa_br_tensorrt br_tensorrt_pose.launch.xml \
  engine_path:="$ENGINE" image_topic:=/br/head/color/image_raw
```

不要同时启动两个 Pose 节点，不要启动 ALL。Pose 实拍确认后再按真实 Seg manifest 填齐 tensor 名、类别顺序、mask 系数和 pixel_grid，单独启动 Seg；未核对这些参数前不启动 Seg，也不把空配置或模拟 Mask 当验收。当前 Pose launch 的 confidence=0.55、NMS IoU=0.5；首轮保持不变，不在固定留出场景上调阈值。此步骤为现场操作指引，尚未在机器人上执行，不能标记为真实相机 PASS。
