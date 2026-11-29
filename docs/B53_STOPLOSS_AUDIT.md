# B53 止损审计（阶段 0）

日期：2026-11-26。审计源码 SHA：`4e26a4701d6219fc8832fb8afe835f606a51c9c2`。新策略：Box Pose + Seg 为 P0，未经真实箱子验收不得继续扩展 Stone、AprilTag/Logo、LED、调度或联合配置。不删除已有方案、不改其他分支、不合并 PR。

## 仓库与 CI
- B53 相对 B21（6b8909d083c5db35756f72ccf11f067167aee5c3）领先 141、落后 0，比较返回 82 个变更文件。PR #3 open/draft、未合并。
- [Fast/Geometry PR CI](https://github.com/haotongyu38-commits/nvwa/actions/runs/45825294592) failure；fast job 139927782446、geometry job 139927781633。
- [Humble PR CI](https://github.com/haotongyu38-commits/nvwa/actions/runs/45825294540) failure；job 139927780943。
- 三个 job API 都返回 runner_id=0、空 steps，未取得可定位的失败日志；具体根因 UNKNOWN，不能归因于某行 C++ 或断言 runner 配额耗尽。
- CPU CI 构建不等于 TensorRT 构建。当前执行容器无 ROS Humble、NVIDIA 工具、TensorRT Python、Ultralytics、Eigen headers 或用户 /data/workspace；无法检查用户工作区未提交修改。未运行用户训练、未修改权重、未启用控制节点。
- 固定 SHA tree 共 491 个 blob，无 PT/ONNX/engine、原始图片或 bag；不能证明用户机器上不存在这些文件。模型目录有 .gitignore、README、manifest 模板。

## 模块清单
| 模块 | 源码状态 | 本轮验证 | 未验收项 |
|---|---|---|---|
| Box Pose | C++ TensorRT 31 通道、8 点、每相机队列 | SYNTHETIC_ONLY：固定 SHA 解码单测 | 实际 engine、类别顺序、实拍精度 |
| Box Seg | C++ TensorRT 双输出、mask RLE | SYNTHETIC_ONLY：解码/关联/RLE 单测 | 实际 tensor、Mask IoU、实拍 |
| RGB-D/PnP | br_pose_fusion、masked_geometry | 源码审计；本轮 ROS/几何测试未执行 | 实际 K/D、同步、三维真值；Mask 仍仅诊断 |
| 双相机/跟踪 | 独立队列、frame/stamp、路由与缓存 | NOT_TESTED 本轮 | 真实双相机、公平性、TTL、抖动 |
| Stone/Mustika | TensorRT detect + mustika_pose + sphere fit | NOT_TESTED 本轮 | 五色分类模型和实测半径/精度 |
| AprilTag | 原 Isaac CUDA 工程的外部 ROS 接入/诊断 | NOT_TESTED 本轮 | 原工程运行、实际角点和标定 |
| Logo | TensorRT 检测和像素对齐 | NOT_TESTED 本轮 | 模型及真实 dx/dy |
| LED | TensorRT 候选、传统颜色观测 | NOT_TESTED 本轮 | 权重、独立可见性和 OFF/UNKNOWN |
| 模式/launch | 现有 router、独立模型开关及模板 | NOT_TESTED 本轮 | 统一 profile 和 reference.strategy 待 P0 通过 |

本轮没有真实相机 PASS。各模型编译情况不能由源码或过往 CI 推断。旧 Python Tag 参考与 Isaac 外部 CUDA 路径并存，后续只保留原工程作为正式检测来源；本轮不删除、不再重复开发。现有 router/launch 并非用户要求的最终统一 YAML。

## P0 风险与限制
1. models/tower_pose.yaml 的 model_file=null；实际 Pose/Seg engine hash、训练 run、类别和输入输出未核验。Pose runtime 要求静态 NCHW FP32 I/O，Seg 要求显式 tensor 名/类别/系数；FP16 内部计算不意味着允许 FP16 绑定。
2. masked_geometry_node.cpp 输出 diagnostic_only，不生成正式联合位姿。现有 br_vision_pipeline.launch.xml 启动 Pose、融合及可选 top-face，不包含 Seg；不得称为正式 Pose+Seg 生产闭环。
3. Pose/Seg 关联要求同 frame/stamp/pixel_grid/尺寸；masked_geometry 还要求深度和 CameraInfo 完全同 stamp。Pose fusion 却允许近邻深度（配置 20ms 或其他 launch 的 55ms）。必须测真实驱动时间戳及 rectified grid，不能直接放宽匹配。
4. 对称性代码可判断等价立方体几何，但不代表双色方向得到验证；PnP 同样不能证明标签语义正确。几何候选必须与可见性、重投影、深度及颜色证据区分。
5. R8 参考规范三类、8x3、原点底面中心；旧 R8 30 结构与 R9 34 组合不同，不能拿参考 YAML 作为当前实际训练配置。

阶段 0 仅完成远端与可访问环境审计；用户工作区、实际模型、训练数据和真机依然 BLOCKED。阶段 1 见 B53_BOX_BASELINE_REPORT.md。不得因为这份报告进入阶段 3。
