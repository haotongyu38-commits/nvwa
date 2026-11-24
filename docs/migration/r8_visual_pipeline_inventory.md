# R8 视觉管线清单（只读审计）

> 审计对象：`/data/workspace/nvwa_update/r8`（R8 实验工程）
> 审计方式：只读。全部结论均给 `文件:行`。无法核实的一律写 `NOT_VERIFIED` 并说明缺什么。
> 本文件不评价"好坏"，只记录**核实到的事实**。缺陷登记在 `docs/migration/r8_bug_audit.md`。

---

## 0. 证据头

| 项 | 值 |
| --- | --- |
| 仓库根 | `/data/workspace/nvwa_update`（`r8/` 为其子目录） |
| 分支 | `main` |
| `git rev-parse HEAD` | `716dd040354c08a015f662d145b7059a557ed2c8` |
| `git log -1` | `commit 716dd040354c08a015f662d145b7059a557ed2c8`<br>`Author: yht <wojiaoyuhaotong@qq.com>`<br>`Date:   Sun Nov 22 20:08:38 2026 +0800`<br>`R8 定案：不用 AprilTag，参考系靠 TABLE_EDGE / MAP / JIG，定不出来就 UNKNOWN` |
| 未提交改动数（`git status --porcelain \| wc -l`） | **8** |
| 未提交条目 | `?? r8/.yolo11n-pose.pt.5107340921e84c8d94a99a635f84c68d.part`<br>`?? r8/datasets/my_train.py`<br>`?? r8/datasets/tower_pose_68k/`<br>`?? r8/datasets/tower_pose_smoke/`<br>`?? r8/env_overlay/`<br>`?? r8/runs/`<br>`?? r8/scripts/`<br>`?? yolo11n-pose.pt` |
| 审计时刻 | 见本文件最后修改时间（工作树内容可能已变；上表 HEAD 与 status 均为本次实测） |

**注意**：`r8/scripts/*`（训练/推理脚本）与 `r8/runs/`（训练产物）、`r8/datasets/tower_pose_68k/`（68k 数据集）**全部未纳入 git**。因此上表 HEAD 无法作为这些文件的内容指纹，本清单对它们改用「文件 + 行 + 实测数值」举证。

---

## 1. 脚本清单表

依赖列说明：`cv2`=OpenCV、`np`=numpy、`yaml`=PyYAML、`uls`=ultralytics、`相机`=需要 Azure Kinect 驱动话题、`ROS`=需要 `rclpy`。

### 1.1 `r8/capture/`

| 文件 | 职责 | 输入 | 输出 | 能否直接复用 | 依赖 |
| --- | --- | --- | --- | --- | --- |
| `capture_rgbd.py`（1616 行） | Azure Kinect RGB-D 定时采集器。按时间戳配对 RGB↔对齐深度（`--max-sync-dt` 默认 0.05 s，`capture_rgbd.py:457`），构图硬门控（`GateConfig`，`capture_rgbd.py:617-651`）不合格帧不落盘，独立取景线程（`PreviewThread`，`:835`），`--profile`/`--scenario`/`--view` 解析，参考系记录（`build_reference`，`:739`） | ROS 话题 `/rgb/image_raw`、`/depth_to_rgb/image_raw`、两个 `camera_info`（`:117-120`）；`capture/profiles.yaml`、`capture/scenarios.yaml` | `<session>/rgb/*.png`（8bit BGR）、`<session>/depth/*.png`（16bit 毫米）、`camera_info.yaml`、`frames.jsonl`、`manifest.json`、`README.md`（`:1191-1216`、`:1564`） | **否**。强绑 ROS 2 + Azure Kinect 驱动 + 图形界面取景；新工程需重写适配层 | `np` `cv2` `ROS` `相机` |
| `capture.sh`（77 行） | 采集入口 shell：自动 source `/opt/ros/*` 与 K4A 驱动工作空间，再 `exec python3 capture_rgbd.py "$@"` | 命令行参数 | 同上（透传） | 否（ROS 环境引导，价值低） | ROS |
| `kinect_up.sh`（109 行） | 起/体检 Kinect 驱动。把 `point_cloud=false rgb_point_cloud=false`（`:105-107`）、`WFOV_UNBINNED` 只支持 5/15 fps、单驱动互斥（`pgrep` 检测，`:78-83`）等坑写死 | 无 | 驱动进程 | 部分（"单驱动互斥 + 参数写死"这套经验值可直接搬） | ROS + 相机 |
| `shoot_all.sh`（75 行） | 按 `scenarios.yaml` 顺序连拍 15 个场景 × N 张，每场景后自动跑 `evaluation/inspect_batch.py` | `scenarios.yaml` | 多次 session 目录 + 控制台进度 | 否（交互式、依赖已拍目录） | bash + python3 + yaml |
| `verify_session.py`（270 行） | 采集后自检：rgb/depth 成对与尺寸、depth 是否真 16bit 毫米、`frames.jsonl` 统计与 PNG 实测是否一致、同步误差/帧龄、命名连续性、`--bag` 逐帧比对原始消息 | session 目录（可选 bag） | 控制台报告 + 退出码 0/1/2 | **是（算法层可直接复用，只依赖 numpy + cv2）** | `np` `cv2`（`--bag` 时另需 ROS） |
| `test_capture_args.py`（340 行） | 32 项离线单测（`--scenario`/`--view`/profile 解析、`apply_scenario` 覆盖关系） | 无 | 退出码 | 是（作为新工程等价测试的期望值来源） | `np` `yaml` |
| `profiles.yaml`（生成物） | 30 个塔结构 + `_EMPTY`/`_OCCLUDED` = **32 条** profile（实测 `len(profiles)==32`） | 由 `taxonomy/tower_taxonomy.py --emit-profiles` 生成 | 采集命名规格 | 是（数据资产，可直接搬） | — |
| `scenarios.yaml`（生成物） | **15 条**采集场景，`budget` 合计 **2250**（实测求和）；`S07`/`S11` 的 `available: false`（块不够） | 由 `taxonomy/capture_plan.py --emit` 生成 | 采集批次规格 | 是（数据资产） | — |

### 1.2 `r8/pose/`

| 文件 | 职责 | 输入 | 输出 | 能否直接复用 | 依赖 |
| --- | --- | --- | --- | --- | --- |
| `pose_solver.py`（550 行） | 6D 位姿求解：可见角点多解枚举 → 深度证伪 → `FULL/PARTIAL/UNKNOWN` 分级 → yaw 90° 等价集。**不依赖 ROS** | `uv(8,2)`、`visibility(8,)`、`K`、`dist`、`edge_m`、可选 `depth_mm(H,W) uint16` | `PoseResult`（`pose_solver.py:100-136`）：`status/method/used/candidates/rms_px/depth_residual_mm/pnp_vs_depth_delta_mm/t_cam_m/q_xyzw/yaw_deg/symmetry/yaw_equivalent_deg/ambiguous/tilt_deg/reasons` | **可直接复用**（纯 numpy+cv2，无 ROS）。是本次迁移的最高价值资产 | `cv2` `np` |
| `test_pose_solver.py`（368 行） | 16 项合成真值单测。实测 **16/16 通过**（在 `/tmp` 副本运行，未污染被审仓库） | 无（合成投影） | 退出码 | 是（等价测试基线） | `cv2` `np` |

### 1.3 `r8/taxonomy/`

| 文件 | 职责 | 输入 | 输出 | 能否直接复用 | 依赖 |
| --- | --- | --- | --- | --- | --- |
| `tower_taxonomy.py`（580 行） | 唯一真源：YOLO 训练 3 类、塔结构 **30 类**、对齐属性（`classify_pair`，`:243`）、状态码、参考系来源枚举（`FRAME_SOURCES`，`:302-307`）、`build_observation`（`:339`）；并能生成 `tower_classes.yaml` / `capture/profiles.yaml` / `annotations/cvat_pose_labels.json` | 调用方传入 `layers`/`top_face`/`mixed_red_axis`/`tower_frame_source`/`pairs` | `TowerClass`、观测 dict（`tower_class/tower_state/color_order/top_up_face/mixed_red_axis/tower_frame_source/direction_reliable/alignment/pairs/flags`，`:395-411`） | **可直接复用**（纯标准库 + 仅写文件时用 yaml，无 cv2/无 ROS） | 标准库 + `yaml`（仅 emit） |
| `capture_plan.py`（725 行） | 采集计划：15 场景 × 150 = 2250、5 偏航 × 3 俯仰机位网格（`YAW_VIEWS`，`:54-60`）、场景↔30 类映射、进度扫描、`--emit` 生成 `scenarios.yaml` | `raw/sessions/` 目录、`scenarios.yaml` | 控制台进度 + `scenarios.yaml` | 是（纯标准库） | 标准库 |
| `tower_classes.yaml`（生成物） | `n_classes: 30`，实测 `len(classes)==30` | `tower_taxonomy.py --emit-yaml` | 30 类清单 | 是 | — |
| `test_tower_taxonomy.py`（349 行） | 30 项单测，实测 **30/30 通过** | — | 退出码 | 是 | 标准库 |
| `test_capture_plan.py`（416 行） | 38 项单测，实测 **38/38 通过** | — | 退出码 | 是 | 标准库 |

### 1.4 `r8/evaluation/`

| 文件 | 职责 | 输入 | 输出 | 能否直接复用 | 依赖 |
| --- | --- | --- | --- | --- | --- |
| `inspect_batch.py`（382 行） | 批次体检（拍完先跑）：占屏高、底/顶/侧裁切、深度有效率、串色。判据常量在 `:45-53`（`HEIGHT_RATIO_MIN=0.30`、`MAX=0.80`、`BOTTOM_CLIP_MAX=0.20`、`TOP_CLIP_MAX=0.35`、`SIDE_CLIP_MAX=0.35`、`VALID_DEPTH_MIN=0.30`、`COLOR_CROSSTALK_MAX=0.30`）；`assess()` `:154`；`--quarantine` 可移动文件 | session 目录（`rgb/`+`depth/`+`manifest.json`） | 控制台报告 / `--json` | **是（算法层可复用）** | `cv2` `np` |
| `test_inspect_batch.py`（183 行） | 13 项单测，实测 **13/13 通过** | 合成图 | 退出码 | 是 | `cv2` `np` |

**离线单测总计实测 129 项全通过**：16（pose）+ 30（taxonomy）+ 38（capture_plan）+ 32（capture_args）+ 13（inspect）= 129，与 HEAD commit message 的"129 项全通过"一致。

### 1.5 `r8/scripts/`（全部未纳入 git）

| 文件 | 职责 | 输入 | 输出 | 能否直接复用 | 依赖 |
| --- | --- | --- | --- | --- | --- |
| `env.sh`（36 行） | 训练环境：`NVWA_*` 路径、`PYTHONPATH` overlay（`env_overlay/py310`，离线补 matplotlib/scipy）、把 `yolo` 包成函数用指定 python | 环境变量 | 导出变量 + `yolo()` 函数 | 否（绑定本机 miniconda 路径 `/home/yht/miniconda3/envs/yolo11/bin/python`，`env.sh:22`） | ultralytics |
| `train_pose_68k.sh`（71 行） | 正式训练：`Adam lr0=0.001 lrf=0.01 cosine warmup 3`、`imgsz=960 batch=8 epochs=200 patience=40`、**增强全关**（`fliplr/flipud/hsv_h/hsv_s/hsv_v/mosaic/mixup=0`，`close_mosaic=0`） | `tower_pose_68k/dataset.yaml`、`yolo11n-pose.pt` | `runs/<NAME>/` | 否（路径/环境绑定），但**参数表可搬** | `uls` |
| `val_pose_68k.sh`（27 行） | 在独立 `test` split 验收（禁 `split=train`） | `weights/best.pt` | `runs/val_test/` | 否（环境绑定）；参数可搬 | `uls` |
| `predict_pose_68k.sh`（25 行） | 推理 + 落盘可视化（`conf=0.5`） | `weights/best.pt`、`images/test` | `runs/predict_test/` | 否；参数可搬 | `uls` |
| `smoke_pose_68k.sh`（93 行） | 四步冒烟：抽子集 → 校验 29 列 → 训 3 epoch → 子集 test 上 val | `tower_pose_68k` | `tower_pose_smoke/` + `runs/smoke_pose/` | 否；参数可搬 | `uls` `yaml` |
| `make_subset.py`（94 行） | 按 profile 分层抽 30/9/9 建软链子集，保证 34 个 profile 全覆盖 | `tower_pose_68k` | `tower_pose_smoke/`（软链，实测 `os.path.islink==True`） | **是（纯标准库 + yaml）** | `yaml` |

### 1.6 `r8/datasets/`

| 路径 | 职责 / 内容 | 输入 | 输出 | 能否直接复用 | 依赖 |
| --- | --- | --- | --- | --- | --- |
| `tower_pose_68k/` | 合成 Pose 数据集。实测 `images/{train,val,test}` = **47600 / 10200 / 10200**，`labels` 同名同数；`dataset.yaml`（`kpt_shape [8,3]`，3 类，`flip_idx [1,0,3,2,5,4,7,6]`，`image_size [1280,720]`） | — | — | **仅作参考**：全部合成、无深度图（见 §4.6） | — |
| `tower_pose_68k/metadata/source_manifest.json` | 数据集指纹：`images: 68000`、`per_split`、`per_profile`（**34 键**）、`flip_idx`、`generator`（`nvwa-r8-pose-gen 1.0.0`，`source_content_hash 14a2d443c26cad78`，`rule_adjudication: not_implemented_status_not_evaluated`） | — | — | 是（溯源用） | — |
| `tower_pose_68k/metadata/qc_report.json` | 全量 68000 张体检：`images=labels=metadata=68000`、`label_rows=234373`、`label_format_errors=1`、`sha_duplicate_count=0`、`cross_split_scene_family_leaks=0`、`max_independent_reprojection_error_px=2.54e-13`、`v0/v1/v2 = 18144/515001/1341839`（`v2_ratio 0.7157`）、`instances_per_image 3.447`、`verdict PASS_WITH_1_QA_FLAG` | — | — | 是（现成证据） | — |
| `tower_pose_68k/metadata/scenes.jsonl` | 每行一个 `scene_family`（3.8 MB） | — | — | 是 | — |
| `tower_pose_68k/metadata/split_manifest.csv` | 逐图 seed/split/场景族（18.6 MB） | — | — | 是 | — |
| `tower_pose_68k/metadata/per_image/<stem>.json` | 逐图真值：`K`、`distortion`、`camera`（含 `azimuth_deg`/`mount_height_m`/`hfov_deg`）、`lighting`、`objects[]`（`T_world_label`、`yaw_deg`、`keypoints_world`、`keypoints_2d_px`、`visibility`、`corner_depth_m`、`bbox*`、`symmetry_group`、`symmetry_note`、`alignment`、`rule_status`） | — | — | 是（**仅标定/几何真值，无深度图**） | — |
| `tower_pose_68k/metadata/config_snapshot/render.yaml` | 渲染器参数 88 行：`backend: "numpy+pillow (no Blender, no cv2, no distortion)"`（`:3`）、`distortion: [0,0,0,0,0]`（`:10`）、`hfov_deg_range [55,85]`（`:13`）、`distance_ranges_m [0.6,4.0]`（`:16-20`）、`mount_height_m_range [0.25,0.65]`（`:22`）、`tower_yaw_deg_range [-25,25]`（`:51`）、`shift_translation_m_range [0.020,0.060]`（`:60`）、`min_visible_corners 4`（`:68`）、`noise_std_range [0,2.2]`、`blur_prob 0.06`、`max_reprojection_error_px 1.0` | — | — | 是 | — |
| `tower_pose_68k/metadata/config_snapshot/field_v3.yaml` | 场地/器材工程参数：`block350_side_m 0.350`、`top200_side_m 0.200`、`full_tower_height_m 0.900`、`cap_inset_m 0.075`（塔顶相对 350 中段四边各退 75 mm）、附录 RGB、建塔处 `L1 6 + L2 4 = 10`、计分说明 | — | — | 是（与 `nvwa/field/official_reference/rules_v3.yaml` 需比对） | — |
| `tower_pose_68k/metadata/config_snapshot/profiles.json` | **34 条** profile：`profile_id`/`profile_name`/`bottom_to_top`/`shift_m`/`cap_red_normal` | — | — | 是 | — |
| `tower_pose_68k/metadata/config_snapshot/splits.yaml` | `per_profile_total 2000`、`profile_count 34`、`grand_total 68000`、`train 1400/val 300/test 300`、seed 区间 base `1e6/1e7/2e7` stride `1e5`、`scene_family_id = p{pid:02d}_{split}_g{idx//8:04d}` | — | — | 是 | — |
| `tower_pose_smoke/` | 1020/306/306 软链子集 + 自动生成 `dataset.yaml` | `make_subset.py` | — | 是 | — |
| `tower_pose_v1/`、`tower_seg_v1/` | **空壳**：`images/{train,val,test}` 与 `labels/{train,val,test}` 全部 0 个文件（实测 `ls | wc -l` = 0），只有 `dataset.yaml` | — | — | 否（无数据） | — |
| `my_train.py`（41 行，未纳入 git） | 另一次训练尝试：`YOLO("/home/yht/Yolo11/ultralytics111/ultralytics/yolo11n.pt")`（**detect 权重**，`my_train.py:13`）在 **pose 数据集**上 `train(epochs=100, batch=32, imgsz=640, optimizer="AdamW")`，并把所有 `Conv` 的激活换成 `ReLU`（`:14-17`） | — | `runs/train/logo` | **否**（与正式方案冲突，见 bug audit） | `uls` `torch` |

### 1.7 `r8/runs/`

| 路径 | 内容（实测） |
| --- | --- |
| `runs/yolo11n_pose_adam_68k/` | `args.yaml`（110 行）、`results.csv`（36 行数据）、`labels.jpg`、`train_batch0/1/2.jpg`、`weights/best.pt`（22.2 MB，mtime 11-23 08:13）、`weights/last.pt`（22.2 MB，mtime 11-23 10:21）。**只有这 1 个 run 目录**；`smoke_pose/`、`val_test/`、`predict_test/` 均不存在 |
| 缺失产物 | 无 `results.png`、无 `val_batch*.jpg`、无 `confusion_matrix.png`、无 `labels_correlogram.jpg`。Ultralytics 的 `plots: true`（`args.yaml:45`）会在训练结束时写这些图 —— 缺失是"训练未跑到收尾"的证据（配合 §4.4 的 36/200 epoch） |

---

## 2. 关键算法摘要：`pose/pose_solver.py` 解算链路

### 2.1 入口与形状契约

`solve_pose(uv, visibility, K, dist, edge_m, depth_mm, cfg)`（`pose_solver.py:315`）：

- `uv (8,2)`：`v=0` 的位置内容无所谓，**不参与**求解；
- `visibility (8,)`：`>=1` 参与（`:339 mask = visibility >= 1`）；
- 形状不对 → `method="BAD_INPUT"` + `KEYPOINT_SHAPE_MISMATCH`（`:334-337`）；
- `n < min_points(3)` → `method="INSUFFICIENT"` + `TOO_FEW_POINTS` + `UNKNOWN`（`:342-345`）；
- 物体系：`cube_corners(edge)`（`:50-60`），原点**底面中心**、`+Z` 朝上、`0..3` 下底面俯视逆时针、`4..7` 与 `0..3` 的 xy 一一对应；
- 边长：`BLOCK350_EDGE_M = 0.350`（`:41`）、`TOP200_EDGE_M = 0.200`（`:42`）；便利入口 `solve_block350`（`:529`）/`solve_top200`（`:533`）。

### 2.2 阈值常量（真实数值 + 所在行）

| 常量 | 真实值 | 行 | 作用 |
| --- | --- | --- | --- |
| `max_rms_px` | **3.0** | `pose_solver.py:81` | 重投影 RMS 上限；超限整解作废（不是加权） |
| `min_points` | **3** | `:83` | 少于 3 点不求解 |
| `ambiguity_margin_px` | **0.5** | `:85` | 两解 RMS 差小于它就视为"重投影分不开" |
| `max_depth_residual_mm` | **50.0** | `:87` | 深度残差上限；超限降级 `UNKNOWN` |
| `depth_separation_mm` | **20.0** | `:89` | 靠深度区分两解所需的最小残差差 |
| `planar_tol_m` | **0.02** | `:91` | 共面判定：点到拟合平面的 RMS 偏离上限 |
| `crosscheck_mm` | **40.0** | `:93` | PnP 平移 vs 深度抬升+Kabsch 平移差上限 |
| `up_cam` | **(0,-1,0)** | `:95` | 相机系下"世界向上"（OpenCV：x 右 y 下 z 前） |
| `refine` | **True** | `:97` | 是否 LM 精修 |
| `SQUARE_SYMMETRY_DEG` | **90.0** | `:45` | yaw 等价步长 |
| 深度采样窗口 | `win=2` → **5×5 邻域中值** | `:215`（`sample_depth_mm(..., win: int = 2)`）、切片 `:230` | 与 `docs/keypoint_pose_spec.md:103`「5×5 邻域的中值深度」一致 |
| `TILTED` 门限 | **25.0°** 硬编码（未进 `PoseConfig`） | `:505` | 只追加 reason，**不降级** |

### 2.3 解算链路（按代码顺序）

1. **共面判定** `_is_planar(obj, planar_tol_m)`（`:189-200`）：对可见物体系点做 SVD，取最小奇异值方向为法向，算点到拟合平面距离的 RMS < `0.02 m` 即判共面；`len(obj) < 4` 时直接返回 `True`（`:191-192`）。
2. **3 点分支**（`:353-378`，`method="DEPTH_KABSCH_3PT"`）：
   - 理由：`docs/keypoint_pose_spec.md`（`pose_solver.py:17` 注释同）OpenCV 的 P3P/solvePnP 最少 4 点；
   - 无深度 → `NO_DEPTH_FOR_3PT` + `UNKNOWN`（`:355-357`）；
   - `sample_depth_mm` 取 5×5 中值，任一点无有效值 → `DEPTH_MISSING_AT_KEYPOINT` + `UNKNOWN`（`:359-361`）；
   - 抬升到相机系（`lift_to_camera`，`:237-244`），点集秩 < 2 → `DEGENERATE_POINTS`（`:363-365`）；
   - `kabsch(obj, Q)` 绝对定向（`:203-212`）→ 重投影 RMS > `max_rms_px` 则 `REPROJECTION_TOO_LARGE`（`:369-372`）；
   - 通过则**恒为 `PARTIAL`**（`:376`），跳过 §2.3 步骤 5～7 的深度残差/交叉校验/倾斜判定。
3. **4 点及以上：多解枚举**
   - **共面** → `method="PLANAR_IPPE_MULTI"`，只调 `cv2.SOLVEPNP_IPPE`（`:382-384`）；
   - **非共面** → `method="NONPLANAR_MULTI"`，调 `EPNP` + 若存在则 `SQPNP`（`:387-390`），并在 `n<=5` 时对全部 `C(n,4)` 个 4 点子集枚举 `AP3P` 以找出镜像解（`:391-398`）；
   - `_dedupe_solutions`（`:284-296`，`rot_tol=0.05`、`trans_tol=0.01`）去重，`res.candidates = len(cands)`。
4. **淘汰**（`:405-416`）：任一可见角点在相机系 `z <= 1e-6` → 丢；`rms > max_rms_px` → 丢；全丢则 `REPROJECTION_TOO_LARGE` + `UNKNOWN`。
5. **深度证伪与择优**（`:419-463`）：
   - `depth_residual(r,t)`（`:423-432`）：把物体角点变换到相机系，取 `z_exp = cam[:,2]*1000`，与 `sample_depth_mm(depth_mm, pts)` 的中值深度求**逐点绝对差的中位数**；
   - 有深度：按**深度残差**升序择优（`:440`），不是按重投影；
   - 二义性判定（`:442-453`）：`|Δrms| < ambiguity_margin_px(0.5)` **且** `|Δdepth| < depth_separation_mm(20)` → `ambiguous=True` + `AMBIGUOUS_UNRESOLVED` + `UNKNOWN`（`:447-452`）；至少一条证据能分开 → `ambiguous=False`；
   - 无深度：`len(scored)>1` 且 `Δrms < 0.5` → `ambiguous=True` + `AMBIGUOUS_NO_DEPTH` + `UNKNOWN`（`:459-463`）。
6. **LM 精修**（`:466-477`）：`cv2.solvePnPRefineLM`，仅当 `rms2 <= best_rms` 才采纳。
7. **PnP↔深度交叉校验**（`:486-492`）：有效深度点 ≥3 时 `kabsch(obj[ok], lift(pts[ok]))`，`pnp_vs_depth_delta_mm = ||tk - best_t|| * 1000`。
8. **定级**（`:494-514`）：
   - `depth_residual_mm > 50` → `DEPTH_RESIDUAL_TOO_LARGE` + `degraded`；
   - `pnp_vs_depth_delta_mm > 40` → `PNP_VS_DEPTH_DISAGREE` + `degraded`；
   - `tilt_deg > 25` → 仅追加 `TILTED`；
   - `degraded` → `UNKNOWN`；否则 `n >= 6 且 not ambiguous` → `FULL`；其余 → `PARTIAL`。

### 2.4 对称性：yaw 等价集

`_yaw_and_tilt(R, up_cam)`（`:247-281`）口径写死：

- `yaw`：物体 `+X` 在水平面上的方向，自**相机水平右**起算，**俯视逆时针为正**（`:277-278`，`np.arctan2(dot(ex_h,fwd), dot(ex_h,right))` 后再归一化到 `(-180,180]`）；
- `tilt_deg`：物体 `+Z` 与 `up_cam` 的夹角（`:263`）；
- `yaw_equivalent_deg`：`k = 0..3` 的 4 个等价代表（`:279-280`，步长 `SQUARE_SYMMETRY_DEG = 90.0`）；
- 下游必须用 `nearest_equivalent_yaw(yaw_equiv, reference_deg)`（`:537-550`）取"离机器人当前朝向最近"的等价解，不能直接用 `yaw_deg`。

**实测行为**（本次审计在 `/tmp` 副本运行，`/tmp/audit_r8/pose`）：

- `test_pose_solver.py` **16/16 通过**；
- 8 点噪声 0.5 px：`FULL`，`len(yaw_equivalent_deg)==4`，相邻差 90°（`test_pose_solver.py:127-131` 断言通过）；
- 4 点平面（仅上顶面）在相机高于塔的配置下：**恒为 `PARTIAL`**，`candidates=2`，第二解 `tilt≈180°`（即"方块倒扣"），两者 `Δrms` 通常 2–16 px，远大于 `ambiguity_margin_px=0.5`，因此 `ambiguous` 一直为 `False`；
- 在 **1707 次**（4 点平面，0.5 px 像素噪声）+ **2900+ 次**（3上+1下 / 2上+2下 / 3上+2下 / 侧面4点）合成求解中，**`ambiguous=True` 一次都没出现**，`AMBIGUOUS_UNRESOLVED` / `AMBIGUOUS_NO_DEPTH` 两个 reason 从未被触发；深度噪声加到 60 mm 也未触发（此时是 `max_depth_residual_mm=50` 把结果打成 `UNKNOWN`，60 mm 时 288 例中 163 例 `UNKNOWN`）。

---

## 3. 34 类 vs 30 类的真实差集

### 3.1 两边的真实计数

| 来源 | 类/条目数 | 实测方式 |
| --- | --- | --- |
| `taxonomy/tower_taxonomy.py` → `TOWER_CLASSES` | **30** | `_build_all()`（`tower_taxonomy.py:137-157`）：单层 2 + 双层 4 + 三层 `4 × 6 = 24` |
| `taxonomy/tower_classes.yaml` | **30** | `n_classes: 30`，`len(classes)==30` |
| `capture/profiles.yaml` | **32** | 30 结构 + `_EMPTY` + `_OCCLUDED`（`tower_taxonomy.py:481-488`） |
| `datasets/tower_pose_68k/metadata/source_manifest.json` → `per_profile` | **34** | 34 个键，每个 `2000` 张 |
| `datasets/tower_pose_68k/metadata/config_snapshot/profiles.json` | **34** | 34 条记录（`profile_id` 1..34） |

### 3.2 差集：正好这 4 个

用 `per_profile` 的 34 个键（去掉 `pNN_` 编号前缀）与 `TOWER_CLASSES` 的 30 个键做集合差，差集**恰好 4 个**：

```
RR_SHIFT   (p04)
RB_SHIFT   (p06)
BR_SHIFT   (p08)
BB_SHIFT   (p10)
```

对应 `profiles.json` 的 `profile_id` 4 / 6 / 8 / 10（`config_snapshot/profiles.json:39-51, 65-77, 91-103, 117-129`）。34 − 4 = 30，无其它差异（`TOWER_CLASSES` 里 `R B RR RB BR BB` + 24 个 `*_TOP_*` 全部出现在 `per_profile` 里）。

### 3.3 这 4 个是"结构类"还是"采集 profile"？

**结论：这 4 个是采集 profile（场景/摆放变体），不是结构类。** 依据（每条都可复核）：

1. **`config_snapshot/profiles.json` 里它们的 `bottom_to_top` 与不带 `_SHIFT` 的那条完全相同**，唯一差别在 `shift_m`。以 p03/p04 为例：`RR` 的 `bottom_to_top=["R","R"]`、`shift_m=[0,0]`（`:26-38`）；`RR_SHIFT` 的 `bottom_to_top=["R","R"]`、`shift_m=[0.055,-0.025]`（`:39-51`）。结构（层数 + 颜色自下而上 + 有无 top200）**一模一样**。
2. **它们的 `cap_red_normal` 都是 `null`**（同上四处），即没有 top200 塔顶，因此不可能是三层 30 类中的任何一类。
3. **`TOWER_CLASSES` 里没有任何 `*_SHIFT` 名字**；`_build_all()` 只按 `(单层颜色) × (双层颜色对) × (6 种塔顶状态)` 组合（`tower_taxonomy.py:137-157`），生成逻辑里没有"偏移"这一维。
4. **"偏移"在 R8 自己的定义里明确不是类别，而是带数值的属性**：`docs/tower_taxonomy.md:90-102`「对齐状态：不是类别，是带数值的属性……必须同时存数值 `dx_mm dy_mm yaw_deg tilt_deg`」；代码对应 `classify_pair()`（`tower_taxonomy.py:243-274`）与 `AlignmentConfig.shift_tol_mm = 8.0`（`:238`）。
5. **数据集自己也是这么说的**：`tower_pose_68k/metadata/qc_report.json` 的 `caveats[0]`「34 种塔组合是场景不是类别：YOLO 只学 3 类」；`datasets/tower_pose_68k/README.md:6`「34 种塔结构 × 2000 张」但 `:31`「**34 种塔组合不是 34 个类别**」；`source_manifest.json` 里这些键的前缀是 `p04_`＝`profile_id 4`。`splits.yaml` 也写 `profile_count: 34`。
6. **`per_image` 逐图真值给的是 `shift_m_spec`，不是类别名**：`metadata/per_image/p001_R_test_000000.json` 有 `shift_m_spec: [0,0]`、`alignment.relative_shift_m`、`rule_status: not_evaluated` 这些**属性**字段，没有 34 类标签。

### 3.4 它们的 `shift_m` 数值

`config_snapshot/profiles.json:46-49, 72-75, 98-101, 124-127`，四条**完全相同**：

```json
"shift_m": [0.055, -0.025]
```

即 **上层相对底层 +55 mm（X）、−25 mm（Y）**。按 `AlignmentConfig.shift_tol_mm = 8.0`（`tower_taxonomy.py:238`）判定：`dx=+55 mm > 8 mm` → `SHIFT_X_POS`；`dy=−25 mm < −8 mm` → `SHIFT_Y_NEG`；即这 4 个 profile 是 **`MISALIGNED` 且同时命中 `SHIFT_X_POS` + `SHIFT_Y_NEG`** 的双层塔。

同时注意：`render.yaml:60` 声明 `shift_translation_m_range: [0.020, 0.060]`，实测固定值 0.055 / −0.025 落在区间内，但**是常量而非区间内随机**——34 个 profile 里只有这一个固定的错位幅度（`profiles.json` 是单一数值对，不是范围）。

---

## 4. 模型与数据现状

### 4.1 `r8/runs/yolo11n_pose_adam_68k` 里有什么

| 产物 | 实测 |
| --- | --- |
| `args.yaml`（110 行） | `task: pose`、`mode: train`、`model: yolo11n-pose.pt`、`data: .../tower_pose_68k/dataset.yaml`、**`epochs: 200`**、`patience: 40`、`batch: 8`、`imgsz: 960`、`optimizer: Adam`、`lr0: 0.001`、`lrf: 0.01`、`cos_lr: true`、`warmup_epochs: 3`、`seed: 42`、`deterministic: true`、`amp: true`、`close_mosaic: 10`、`hsv_s: 0.7`、`hsv_v: 0.4`、`hsv_h: 0.0`、`mosaic: 0.0`、`mixup: 0.0`、`fliplr: 0.0`、`flipud: 0.0`、`erasing: 0.4`、`plots: true`、`exist_ok: false` |
| `results.csv` | 23 列 × **36 行数据**（epoch 1..36，无表头缺行）。列名：`epoch,time,train/box_loss,train/pose_loss,train/kobj_loss,train/cls_loss,train/dfl_loss,metrics/precision(B),metrics/recall(B),metrics/mAP50(B),metrics/mAP50-95(B),metrics/precision(P),metrics/recall(P),metrics/mAP50(P),metrics/mAP50-95(P),val/box_loss,val/pose_loss,val/kobj_loss,val/cls_loss,val/dfl_loss,lr/pg0,lr/pg1,lr/pg2` |
| `weights/best.pt` | 22,235,054 B（mtime 11-23 08:13） |
| `weights/last.pt` | 22,236,462 B（mtime 11-23 10:21，与 `results.csv` 同刻） |
| `labels.jpg` / `train_batch0.jpg` / `train_batch1.jpg` / `train_batch2.jpg` | 存在（训练起始阶段的图） |
| **缺** | `results.png`、`val_batch*.jpg`、`confusion_matrix.png`、`labels_correlogram.jpg`（`plots: true` 应在收尾时产出） |

### 4.2 训练了多少 epoch

**36 个 epoch**（`results.csv` 只有 epoch 1..36），`args.yaml:5` 要求 **200**，`patience: 40`。36 < 200 且 36 < (best+40)，因此既**不是跑完**，也**不是早停触发**——训练在中途终止。累计训练时间 `results.csv` 最后一行 `time = 39681.3 s ≈ 11.02 h`。

### 4.3 最终指标（读真实 csv，给文件名与列）

来源：`r8/runs/yolo11n_pose_adam_68k/results.csv`。列里 **`(B)` = bbox/box 指标，`(P)` = pose/keypoint 指标**。

| 指标列 | 最好的值 | 出现在 epoch | 最后一行（epoch 36）的值 |
| --- | --- | --- | --- |
| `metrics/mAP50(P)`（关键点 mAP@50） | **0.93524** | 36 | 0.93524 |
| `metrics/mAP50-95(P)`（关键点 mAP@50-95） | **0.92130** | 36 | 0.92130 |
| `metrics/precision(P)` | 0.96994 | 36 | 0.96994 |
| `metrics/recall(P)` | 0.95475 | 35 | 0.95461 |
| `metrics/mAP50(B)`（包围框 mAP@50） | 0.98823 | 26 | 0.98820 |
| `metrics/mAP50-95(B)` | 0.97635 | 29 | 0.97516 |

同一行（epoch 36）的 loss：`train/box_loss 0.22998`、`train/pose_loss 0.73655`、`train/kobj_loss 0.02426`、`val/box_loss 0.18011`、`val/pose_loss 0.46332`、`val/kobj_loss 0.02446`。

**这些数字只能当"合成 val split 上的"数**，理由见 §4.6 与 §4.7：`val` 与 `train` 来自同一批合成场景族（`qc_report.json` 的 `caveats[1]`「同一种塔结构同时出现在 train/val/test，本划分衡量的是新位姿+新光照泛化，不是新塔型泛化」），且 **`test` split 的独立验收从未执行**——`runs/` 下没有 `val_test/` 目录，`scripts/val_pose_68k.sh` 虽存在但无运行产物。

### 4.4 `args.yaml` 与 `scripts/train_pose_68k.sh` 不一致

| 参数 | `args.yaml`（实跑） | `train_pose_68k.sh`（声明方案） | 脚本注释给的理由 |
| --- | --- | --- | --- |
| `hsv_s` | **0.7** | 0.0（`train_pose_68k.sh:47`） | "色相抖动会破坏红/蓝语义"（`:43-45`） |
| `hsv_v` | **0.4** | 0.0（`:47`） | 同上 |
| `close_mosaic` | **10** | 0（`:52`） | — |
| `exist_ok` | **false** | True（`:57`） | — |

即：**`results.csv` 对应的那次训练不是由仓库里提交的脚本产生的**；`hsv_s/hsv_v` 实际是非 0，而脚本显式要求 0。

### 4.5 合成数据集规模

| 项 | 值 | 来源 |
| --- | --- | --- |
| 图像总数 | **68,000** | `source_manifest.json:7`；实测 `images/{train,val,test}` = 47600/10200/10200 |
| 每 profile | 2,000（train 1400 / val 300 / test 300） | `splits.yaml`；`source_manifest.json:8-48` |
| profile 数 | 34 | `source_manifest.json:13-48` |
| 实例行（标签） | **234,373** | `qc_report.json` `totals.label_rows` |
| 实例/图 | 3.447 | `qc_report.json` |
| scene_family | 8,534 | `datasets/tower_pose_68k/README.md:3` |
| 关键点总量 | v0=18,144 / v1=515,001 / v2=1,341,839（v2 占 71.57%） | `qc_report.json` `keypoint_visibility` |
| 标签列数 | 29 = `class cx cy w h` + 8×`(x y v)` | `dataset.yaml`、`smoke_pose_68k.sh` 的列数检查 |
| 图像字节 | 3,365,222,355（≈3.13 GiB） | `source_manifest.json:49` |
| 构建耗时 | 12.0 s（只是搬运） | `source_manifest.json:85` |
| 是否含深度图 | **不含**。目录只有 `images/` `labels/` `metadata/`（实测 `ls -d */` 只有这三个） | — |
| 图像来源 | 合成长，`source_root: /home/yht/Yolo11/nvwa_r8_pose`（**不在本仓库内**） | `source_manifest.json:4` |

### 4.6 本次实测的可见点分布（用标签真值直接统计）

抽样：每个 split 随机 6000 个标签文件（`random.seed(0)`），逐实例统计 `v>=1` 的点数：

| split | 实例数 | =8 点 | =7 | =6 | =5 | =4 | =3 | =2 | =1 | **≤5 点占比** |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| train | 20,610 | 20,225 | 14 | 105 | 16 | 152 | 8 | 85 | 5 | **1.29%** |
| val | 20,823 | 20,422 | 8 | 128 | 12 | 153 | 14 | 82 | 4 | **1.27%** |
| test | 20,782 | 20,379 | 11 | 105 | 18 | 183 | 8 | 71 | 7 | **1.38%** |

`v` 值分布（同批抽样）：`v=0` 0.89% / `v=1` **27.34%** / `v=2` 71.77%（train），与 `qc_report.json` 的全量数（0.97% / 27.45% / 71.53%）一致。

对照 `docs/keypoint_pose_spec.md:146-148` 的硬要求「按首版 2,400 张的分配，至少 **25% 的样本可见点数 ≤ 5**」，68k 实测是 **≈1.3%**（实例级）。即使改按"图像级"统计，一图 3.447 个实例、其中 98% 以上每实例 8 点全在，也远达不到 25%。**`render.yaml:68` 的 `min_visible_corners: 4` 只保证"下界"，没有对分布加权。**

### 4.7 `SYMMETRY_POLICY.md` 里未解决的对称性冲突要点

**先说事实：`SYMMETRY_POLICY.md` 这个文件在 `nvwa_update` 仓库里不存在。** `grep -rl "SYMMETRY_POLICY" /data/workspace/nvwa_update` 只命中 3 个**引用方**：

- `r8/datasets/tower_pose_68k/README.md:33`：「纯色立方体有 C4 角点身份歧义，训练标签保留固定编号，冲突未解决，见 SYMMETRY_POLICY.md。」
- `r8/datasets/tower_pose_68k/dataset.yaml:6`：「纯色立方体存在 C4 角点身份歧义，见 SYMMETRY_POLICY.md；本数据集未启用翻转增强。」
- `r8/datasets/tower_pose_68k/metadata/qc_report.json` `caveats[2]`：「纯色立方体 C4 角点身份歧义未解决（标签冲突仍在），见 SYMMETRY_POLICY.md。」

`find` 全仓库 `-iname "*symmetry*"` → **0 个文件**。同样缺失的还有 `dataset.yaml:5` 引用的 `KEYPOINT_SCHEMA.md`（`find -iname "*KEYPOINT_SCHEMA*"` → 0），以及 `dataset.yaml:1` 引用的生成器 `build_pose_68k.py`（`find -iname "build_pose_68k*"` → 0；`source_manifest.json:4` 的 `source_root` 指向仓库外的 `/home/yht/Yolo11/nvwa_r8_pose`）。

因此"`SYMMETRY_POLICY.md` 里未解决的冲突要点"只能从**引用它的三处文字 + 逐图真值**反推，无法读到原文。可核实的事实：

1. **冲突内容**：纯色立方体的 4 个角在 90° 旋转下等价（C4），单帧外观**无法**恢复"绝对角点身份"。`metadata/per_image/<stem>.json` 里逐物体记录了这一点：
   - `symmetry_group = [[0,1,2,3,4,5,6,7],[1,2,3,0,5,6,7,4],[2,3,0,1,6,7,4,5],[3,0,1,2,7,4,5,6]]` —— 4 个互等价的编号排列；
   - `symmetry_note = "纯色竖直立方体 C4 等价置换；单帧外观无法恢复绝对角点身份，标签保留固定编号。"`；
   - 整图级 `notes[1] = "纯色立方体 C4 对称歧义保留，未重编号伪造可辨识方向。"`
2. **为什么"固定编号"救不了**：单看该物体的 yaw 确实被限制在 `render.yaml:51 tower_yaw_deg_range [-25,25]`（实测 `p001_R_*` 主塔 yaw ∈ [−24.49, 24.22]）。但**相机方位角是全域均匀的**（`render.yaml:26 azimuth_deg_range [0,360]`，实测 500 张样本 `azimuth_deg ∈ [0.5, 359.9]`）。决定外观的是"相机相对塔"的方位角；实测 `(azimuth_deg − tower_yaw) mod 90` 在 9 个 10° 区间里是 `10.00%–12.20%`（理想均匀 11.11%）——**基本均匀**。也就是说：同一套外观（纯红立方体）会在整个 0–360° 相对方位上出现，而标签编号由生成器的物体系固定，因此**外观→标签不是函数**，C4 冲突在数据里是真实存在的。
3. **与求解器口径的关系**：`pose_solver.py` 只承诺 yaw 的 **mod 90° 等价集**（`_yaw_and_tilt`，`pose_solver.py:279-280`；`nearest_equivalent_yaw`，`:537-550`），而 `docs/keypoint_pose_spec.md:92-94` 明确「这一步不能由几何模块越权完成，几何只能给出等价集」。训练指标 `metrics/mAP50(P)=0.93524` 是在"固定编号"标签上算的，与下游"只用等价集"的用法不同源 —— 指标不能证明角点身份可用。
4. **规避手段**：`train_pose_68k.sh:48-49` 与 `dataset.yaml:16-17` 关闭 `fliplr`（`flip_idx` 已定义但 `fliplr=0.0`，`args.yaml:99` 也确为 0.0）。

### 4.8 68k 合成分布 vs 真实 Azure Kinect 的差距（可量化部分）

| 项 | 合成 68k | 真实 Azure Kinect（实测采集） | 差距 |
| --- | --- | --- | --- |
| 相机模型 | `render.yaml:3`「no distortion」，`distortion: [0,0,0,0,0]`（`:10`）；`per_image` 里 `distortion` 也是 5 个 0 | `raw/sessions/S01_R_001/camera_info.yaml`：`distortion_model: rational_polynomial`，`d = [0.3614, -2.5214, -2.99e-4, -8.51e-5, 1.4550, 0.2377, -2.3318, 1.3754]`（8 项） | 真实相机是强畸变的 8 项有理模型，合成是针孔无畸变 |
| 内参 | `hfov_deg_range [55, 85]`（`render.yaml:13`）→ `fx ∈ [698.4, 1229.4]`（1280 宽）；实测样本 `fx=fy=752.16, cx=642.81, cy=359.04` | `k = [606.3494, 0, 644.3511, 0, 606.3788, 361.7059, 0, 0, 1]` → **hfov = 93.09°** | 真实 `fx=606.35` **落在合成采样区间的下界之外**（合成最小 fx 698.4）；合成集从未见过真实相机的成像几何 |
| 深度 | **无深度图**（数据集目录无 `depth/`） | 每帧 `depth/*.png` 16bit 毫米，`S01_R_001` 500 帧、`S03_TOP_001` 496 帧 | `pose_solver` 的深度证伪链路在 68k 上**完全无法训练或验证** |
| 关键点 `v` | 27.34% 为 `v=1`（"遮挡但有可靠几何真值"），`v=0` 仅 0.89% | 无真实标注（`annotations/` 只有生成的 `cvat_pose_labels.json`，`tower_taxonomy.py:511-513` 自认"未在真实 CVAT 实例验证"） | 27% 的 `v=1` 只有"生成器能解析算出"才成立，人工标注不可能复现这个比例 |
| 噪声/成像 | `noise_std_range [0,2.2]`、`blur_prob 0.06`、`blur_radius [0.3,0.8]`、`renderer: python_perspective_rasterizer_v1`（`render.yaml:2,41-43`） | 真实 JPEG/PNG 有传感器噪声、卷帘/运动模糊、反光空洞（`inspect_batch.py:51 VALID_DEPTH_MIN=0.30` 就是为深度有效率设的门） | 合成无深度空洞、无真实反光 |
| 真实数据量 | 68,000（全合成） | **996 帧**（`S01_R_001` 500 + `S03_TOP_001` 496）；`raw/_retired_20261122` 另有 600 帧旧数据（`B_001` 240、`R_001` 240、`RR_aligned_001` 120、`S01_R_001` 7、`RR_TOP_R_001` 0） | 真实数据只覆盖 2 个场景（S01 单红、S03 单塔顶） |
| 采集门控代价 | 无 | `S01_R_001` 收 2545 帧 RGB，门控丢掉 **344** 帧才存 500（`manifest.json` `counts.gate_skipped: 344`）；`S03_TOP_001` 收 2507，丢 336 存 496 | 实际有效帧率 2.98 Hz（`S03_TOP_001` `stats.effective_hz`） |

---

## 5. 采集参考系（`TABLE_EDGE / MAP / JIG`）在代码里的实际落点

- 枚举与判定：`tower_taxonomy.py:302-313`（`FRAME_SOURCES`、`REPRODUCIBLE_FRAME_SOURCES = ("TABLE_EDGE","MAP","JIG")`、`_FRAME_ALIASES = {"MARKER":"UNKNOWN","ROBOT_START":"UNKNOWN"}`）；
- 消费点：只出现在 `build_observation()`（`tower_taxonomy.py:361-372, 402-406`）里做**是否允许输出方向**的门控，并生成 `direction_reliable`；
- 生产点：只有采集侧把字符串写进 `manifest.json.camera_reference`（`capture_rgbd.py:1194`，`build_reference()` 在 `:739-763`），`--ref-frame` 的**默认值是 `table_edge`**（`:432-434`）；
- 真实样本证据：`raw/sessions/S03_TOP_001/manifest.json` 的 `camera_reference` = `{"ref_frame":"TABLE_EDGE","yaw_deg":null,"yaw_key":null,"pitch_key":null,"height_m":null,"standoff_m":null,"map_pose":null,"granularity":"session"}`；`raw/sessions/S01_R_001/manifest.json` **没有 `camera_reference` 键**（该 session 采集于 20:05:18–20:08:08，早于引入该字段的提交 20:08:38）；
- **全仓库没有任何代码计算 `mixed_red_axis`**：`grep -rn "mixed_red_axis" --include=*.py` 的命中只有 `tower_taxonomy.py` 的定义/校验与 `test_tower_taxonomy.py` 的断言，没有从图像或雷达产生它的实现；也没有任何代码实现 `TABLE_EDGE/MAP/JIG` 的建立。

---

## 6. 复核方式（本次审计实际执行过的命令）

```bash
# 证据头
cd /data/workspace/nvwa_update/r8 && git rev-parse HEAD && git log -1 && git status --porcelain | wc -l

# 离线单测（在 /tmp 副本跑，不写被审仓库）
cp -r r8/pose r8/taxonomy r8/evaluation r8/capture /tmp/audit_r8/
cd /tmp/audit_r8/pose      && python3 test_pose_solver.py       # 16/16
cd /tmp/audit_r8/taxonomy  && python3 test_tower_taxonomy.py    # 30/30
cd /tmp/audit_r8/taxonomy  && python3 test_capture_plan.py      # 38/38
cd /tmp/audit_r8/capture   && python3 test_capture_args.py      # 32/32
cd /tmp/audit_r8/evaluation && python3 test_inspect_batch.py    # 13/13

# 34 vs 30 差集
python3 -c "import json;print(sorted(json.load(open('.../source_manifest.json'))['per_profile']))"

# 指标
python3 -c "import csv;rows=list(csv.DictReader(open('runs/yolo11n_pose_adam_68k/results.csv')));..."
```

未运行：任何训练、任何 `--emit`（会写 `capture/profiles.yaml` 等生成物）、`r8/run_tests.sh`（它会执行 `--emit` 并改写仓库内生成物）、`shoot_all.sh`（需要相机）。
