# R8 缺陷审计（只读）

> 审计对象：`/data/workspace/nvwa_update/r8`
> 基线：`716dd040354c08a015f662d145b7059a557ed2c8`（`main`，仓库有 **8** 项未提交改动，见 `r8_visual_pipeline_inventory.md` §0）
> 纪律：不修改被审仓库、不跑训练/构建、不提交 git。所有结论给 `文件:行`；无法核实的标 `NOT_VERIFIED` 并写清缺什么。
> 配套清单：`docs/migration/r8_visual_pipeline_inventory.md`
> 待迁移目标模块按 `AGENTS.md` §2 的分层填写（纯库 → `nvwa_common/*`，ROS 适配 → `nvwa_br/*`）。

## 汇总

| severity | 数量 | id |
| --- | --- | --- |
| CRITICAL | 0 | — |
| HIGH | 9 | 101 102 103 104 105 106 107 108 109 |
| MEDIUM | 12 | 110 111 112 113 114 115 116 117 118 119 120 121 |
| LOW | 3 | 122 123 124 |
| 合计 | 24 | NVWA-AUDIT-101 … 124 |

---

## NVWA-AUDIT-101：`v=1` 在求解器里没有任何降权，与标注规范冲突

```yaml
issue:
  id: NVWA-AUDIT-101
  source_repository: nvwa_update
  source_file: "r8/pose/pose_solver.py:339"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: ANNOTATION_QUALITY
  severity: HIGH
  title: "规范要求 v=1 参与求解但权重降低，求解器把 v=1 与 v=2 完全等价处理"
  evidence: >
    docs/keypoint_pose_spec.md:43 规定「被遮挡，但有可靠几何真值能推出投影位置 → v=1，参与求解，权重降低」。
    pose_solver.py:339 只有一行 mask = visibility >= 1，v=1 与 v=2 进入同一个 mask；
    全函数（:315-514）此后只按 pts=uv[mask] 做 solvePnP/IPPE/EPnP/Kabsch，没有任何权重参数
    （cv2.solvePnP 家族本身无权重接口，说明"降权"从未实现，而不是实现方式不同）。
    数据集侧 v=1 占比很高：qc_report.json keypoint_visibility v1=515001/1875984=27.45%；
    本次抽样实测（每 split 6000 个标签文件）train v1=27.34%、val=27.47%、test=27.59%。
    即约 1/4 的监督信号来自"规范说不可与 v=2 等价"的点，求解器却等价使用。
  reproduction_steps:
    - "读 r8/pose/pose_solver.py:315-350，确认 mask 只有 visibility >= 1 一个条件，且 solve_pose 无 weights 形参"
    - "grep -n 'weight' r8/pose/pose_solver.py → 0 命中"
    - "抽样统计标签 v 值分布（见 r8_visual_pipeline_inventory.md §4.6），确认 v=1 ≈ 27%"
    - "构造同一组角点，把若干点的 v 由 2 改 1，观察 solve_pose 输出完全不变（status/rms_px/t_cam_m 逐位相同）"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry（位姿求解）+ nvwa_br/nvwa_br_perception/tower_structure（标注→求解的 v 语义转换）"
  required_tests:
    - "同一组 uv，v 全为 2 与部分为 1 时，求解结果必须不同（证明降权生效）"
    - "v 全部为 1 且点数=3 时必须降级到 PARTIAL 或 UNKNOWN"
    - "加权最小二乘的重投影指标必须与不加权结果分别可复现（固定期望值）"
```

---

## NVWA-AUDIT-102：深度图"无有效回波"与"完全没有深度"不可区分，8 点仍判 `FULL`

```yaml
issue:
  id: NVWA-AUDIT-102
  source_repository: nvwa_update
  source_file: "r8/pose/pose_solver.py:434-458"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: DEPTH_FALSIFICATION
  severity: HIGH
  title: "传入一张在全部关键点处深度为 0 的深度图，与完全不传深度得到完全相同的 FULL 结论，且无任何 reason"
  evidence: >
    pose_solver.py:420 depth_used = depth_mm is not None 只看"有没有传数组"，不看"有没有有效值"。
    :435-436 计算 residuals 后 :436 valid = [(d,s) for d,s in zip(residuals,scored) if np.isfinite(d)]；
    若全部关键点采不到有效深度，valid 为空，走 :455-456 else 分支直接取 scored[0]（重投影最优），
    既不置 ambiguous 也不追加任何 reason。随后 :483 depth_residual_mm = nan，:497-498
    「if not np.isfinite(...): pass」使降级判定被跳过，:510 在 n>=6 且 not ambiguous 时给出 FULL。
    实测（/tmp 副本）：8 点、0.5 px 噪声，K 用真实 720P 内参，
      A 不传深度       -> FULL，reasons=[]，depth_residual_mm=nan
      B 传 720x1280 全 0 uint16 深度图 -> FULL，reasons=[]，depth_residual_mm=nan
    两者 status 完全相同。docs/keypoint_pose_spec.md:62 把 6~8 点的 FULL 路径定义为
    「AP3P/EPNP 多解枚举 → 内点 LM 精修 → 深度校验」，:101「深度不是再来一路独立测量，而是位姿的证伪器」；
    但"深度校验形同不存在"这件事对下游不可见（无 reason、无字段），
    而 docs/keypoint_pose_spec.md:139 允许 FULL 直接用于对齐/抓取计算。
  reproduction_steps:
    - "在 /tmp 副本里 import pose_solver"
    - "用 K=[[606.3494,0,644.3511],[0,606.3788,361.7059],[0,0,1]]、R=绕世界上 yaw 10° + tilt 6°、t=(0,0.35,1.60)，把 350 方块的 8 个角点投影成 uv"
    - "分别调用 solve_pose(..., depth_mm=None) 与 solve_pose(..., depth_mm=np.zeros((720,1280),np.uint16))"
    - "对比 res.status / res.reasons / res.depth_residual_mm —— 二者完全相同（FULL / [] / None）"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry"
  required_tests:
    - "全零深度图 + 8 点时，输出必须带 DEPTH_UNAVAILABLE（或等效）reason，且 status 不得为 FULL"
    - "部分关键点有深度、部分无深度时，residual 的样本数必须显式输出（如 depth_samples 字段）"
    - "深度有效率低于阈值（例如 <3 个可见点有有效深度）必须降级为 PARTIAL"
```

---

## NVWA-AUDIT-103：68k 合成集不含深度图，`pose_solver` 的核心证伪链路无法训练也无法验收

```yaml
issue:
  id: NVWA-AUDIT-103
  source_repository: nvwa_update
  source_file: "r8/datasets/tower_pose_68k/metadata/config_snapshot/render.yaml:1"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: DEPTH_FALSIFICATION
  severity: HIGH
  title: "68k 数据集只有 RGB + 标签，没有深度图，深度证伪/交叉校验分支在全部训练与验收数据上为 0 覆盖"
  evidence: >
    r8/datasets/tower_pose_68k/ 顶层实测只有 images/ labels/ metadata/ 三个目录（ls -d */），
    无 depth/；dataset.yaml 只有 train/val/test 三个图像目录，无深度路径；
    render.yaml:3 声明 backend: "numpy+pillow (no Blender, no cv2, no distortion)"，
    render.yaml:1-88 全部参数里没有深度渲染项（只有 lighting.noise_std_range、
    visibility 用 :80-83 的 3D 射线求交算关键点可见性，没有输出深度图）。
    per_image/*.json 里有 corner_depth_m（真值深度）字段，但那是元数据，不是可采样深度图。
    后果：pose_solver.py:419-505 的整段（深度择优 :440、二义性判定 :444-452、
    depth_residual :423-432、PnP↔Kabsch 交叉校验 :486-492、DEPTH_RESIDUAL_TOO_LARGE /
    PNP_VS_DEPTH_DISAGREE :499-504）在任何 68k 样本上都不会被执行；而
    docs/keypoint_pose_spec.md:108-110 明确说"只有深度能揭出来"的那类沿光轴缩放假解，
    正是本数据集无法暴露的。
  reproduction_steps:
    - "ls -d r8/datasets/tower_pose_68k/*/  → 只有 images/ labels/ metadata/"
    - "读 render.yaml 全文，确认无 depth 输出项"
    - "读 dataset.yaml，确认无深度目录"
    - "对照 pose_solver.py:419-505，列出只有 depth_mm is not None 时才执行的代码行"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_perception/tower_structure（训练数据契约）+ nvwa_common/nvwa_geometry（深度证伪的验收测试）"
  required_tests:
    - "数据集构建脚本必须同时产出对齐深度图（uint16 毫米）与相机内参，并给出深度有效率分布"
    - "必须在带真实噪声（含空洞）的合成深度上跑 pose_solver，断言 FULL/PARTIAL/UNKNOWN 三档都能出现"
    - "深度证伪回归：同一 uv + 深度整体偏 90 mm 时必须 UNKNOWN（已有 16 项里的 test_depth_falsifies_pose 可作期望值来源）"
```

---

## NVWA-AUDIT-104：68k 的可见点分布严重不满足规范硬要求（1.3% vs ≥25%）

```yaml
issue:
  id: NVWA-AUDIT-104
  source_repository: nvwa_update
  source_file: "r8/datasets/tower_pose_68k/metadata/config_snapshot/render.yaml:68"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: EVALUATION
  severity: HIGH
  title: "规范要求至少 25% 样本可见点数 ≤5，实测只有约 1.3%；数据几乎全是 8 点齐全的视角"
  evidence: >
    docs/keypoint_pose_spec.md:146-148：「数据集必须大量包含 3～5 点可见的样本…
    至少 25% 的样本可见点数 ≤ 5」；:147-148 还要求「统计 v 的分布并写进数据集报告」。
    render.yaml:68 只设了 min_visible_corners: 4（下界），没有任何分布约束。
    本次直接统计标签真值（每 split 随机 6000 个标签文件，random.seed(0)，逐实例统计 v>=1 点数）：
      train: 20610 实例，=8 点 20225(98.13%)、≤5 点 1.29%
      val  : 20823 实例，=8 点 20422(98.07%)、≤5 点 1.27%
      test : 20782 实例，=8 点 20379(98.06%)、≤5 点 1.38%
    v 分布 train：v0=0.89% / v1=27.34% / v2=71.77%（与 qc_report.json 全量 0.97/27.45/71.53 一致）。
    qc_report.json 只报 v0/v1/v2 总数与 v2_ratio，没有"可见点数分布"这一项，
    因此规范 :149-150 要求的验收指标（可见点数分布 / v=1 占比 / 每类 PCH）目前只有 v=1 占比一项可查。
  reproduction_steps:
    - "python3: 对 labels/{train,val,test}/*.txt 每行取 8 个 v（第 7,10,13,16,19,22,25,28 列），统计 v>=1 的个数分布"
    - "把得到的 ≤5 点比例与 docs/keypoint_pose_spec.md:146-148 的 25% 对照"
    - "读 qc_report.json，确认没有可见点数分布字段"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_perception/tower_structure（数据契约）+ docs/acceptance（验收指标）"
  required_tests:
    - "数据集构建必须有硬门槛：≤5 可见点样本占比 >= 25%，不满足则构建失败（不是警告）"
    - "QC 报告必须输出可见点数直方图与每类 PCH（阈值 0.05×边长）"
    - "必须在低机位/部分遮挡配置下抽样验证 v>=1 的求解链路（3/4/5 点各至少 N 例）"
```

---

## NVWA-AUDIT-105：C4 角点身份二义性未解决，同一外观对应 4 套不同标注编号

```yaml
issue:
  id: NVWA-AUDIT-105
  source_repository: nvwa_update
  source_file: "r8/datasets/tower_pose_68k/metadata/per_image/p001_R_test_000000.json"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: ANNOTATION_QUALITY
  severity: HIGH
  title: "纯色立方体 C4 等价置换使'外观→角点编号'不是函数，策略文件 SYMMETRY_POLICY.md 在仓库中不存在"
  evidence: >
    (1) 数据集自己承认未解决：tower_pose_68k/README.md:33、dataset.yaml:6、
    qc_report.json caveats[2] 三处都写「C4 角点身份歧义未解决（标签冲突仍在），见 SYMMETRY_POLICY.md」；
    但 find /data/workspace/nvwa_update -iname "*symmetry*" → 0 个文件，该策略文件不存在，
    冲突的处置方式无法核实。
    (2) 逐图真值记录了等价置换：per_image/p001_R_test_000000.json 的
    objects[0].symmetry_group = [[0,1,2,3,4,5,6,7],[1,2,3,0,5,6,7,4],[2,3,0,1,6,7,4,5],[3,0,1,2,7,4,5,6]]，
    symmetry_note = "纯色竖直立方体 C4 等价置换；单帧外观无法恢复绝对角点身份，标签保留固定编号。"，
    整图 notes[1] = "纯色立方体 C4 对称歧义保留，未重编号伪造可辨识方向。"
    (3) "固定编号"并没有让外观→标签成为函数，因为决定外观的是相机相对塔的方位角，而它是全域均匀的：
    render.yaml:26 azimuth_deg_range [0,360]；实测 500 张 p001_R 样本 azimuth_deg ∈ [0.5, 359.9]，
    且 (azimuth_deg − tower_yaw) mod 90 落在 9 个 10° 区间的比例为 10.00%–12.20%（理想均匀 11.11%）。
    render.yaml:51 把 tower_yaw 限制在 [-25,25] 只约束了塔本身，没有约束相机绕塔的相对方位。
    (4) 与下游口径不同源：pose_solver.py:279-280 只输出 mod 90° 的 4 个等价代表，
    :537-550 nearest_equivalent_yaw 供下游取最近解；docs/keypoint_pose_spec.md:92-94 明确
    「几何只能给出等价集」，收窄是颜色模块的事。因此 metrics/mAP50(P)=0.93524
    （runs/yolo11n_pose_adam_68k/results.csv 第 36 行）衡量的绝对角点身份，
    与下游真正使用的等价集不是同一件事，该指标不能证明角点身份可用。
  reproduction_steps:
    - "find /data/workspace/nvwa_update -iname '*symmetry*'  → 无结果（策略文件缺失）"
    - "读 metadata/per_image/p001_R_test_000000.json 的 objects[0].symmetry_group / symmetry_note"
    - "抽样 500 个 p001_R_*.json，统计 (camera.azimuth_deg − objects[*].yaw_deg) mod 90 的分布，确认近似均匀"
    - "对照 pose_solver.py:279-280 与 docs/keypoint_pose_spec.md:92-94，确认下游只用等价集"
  status: NOT_VERIFIED
  missing_for_verification: "SYMMETRY_POLICY.md 原文（说明冲突是'接受'还是'待解'）、按 profile 留出的 test 划分、以及任何一次真实标注批次上的角点一致性统计"
  target_module: "nvwa_br/nvwa_br_perception/tower_structure（角点身份与对称等价集的接口定义）"
  required_tests:
    - "同一外观（相对方位 φ 与 φ+90°）的样本，下游求解器必须给出相同的 status 与相同的 yaw 等价集"
    - "关键点评估必须同时报'模 90° 误差'与'绝对角点身份准确率'两个数，禁止只报后者"
    - "必须存在一份机器可读的对称策略（等价群 + 哪些类允许收窄到 180°/唯一），并与 pose_solver 的 symmetry 字段一致"
```

---

## NVWA-AUDIT-106：`TOP_MIXED_RED_±X/±Y` 依赖的外部参考系只有契约、没有实现，8/30 个类名无生产者

```yaml
issue:
  id: NVWA-AUDIT-106
  source_repository: nvwa_update
  source_file: "r8/taxonomy/tower_taxonomy.py:361-372"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: TAXONOMY
  severity: HIGH
  title: "混色方向类靠调用方传入 mixed_red_axis + tower_frame_source，仓库内没有任何代码能算出这两个量"
  evidence: >
    docs/tower_taxonomy.md:73-88 把 TOP_MIXED_RED_±X/±Y 定义为"必须靠外部参考系"的类，
    并规定来源 ∈ {TABLE_EDGE, MAP, JIG}，UNKNOWN 时禁止输出方向。
    代码侧只有"门控"，没有"产生"：
    - tower_taxonomy.py:364-372：只有当调用方已经给了 mixed_red_axis ∈ MIXED_AXES
      且 tower_frame_source ∈ REPRODUCIBLE_FRAME_SOURCES(:310) 时才允许输出方向；
    - tower_taxonomy.py:339-346 build_observation 的 mixed_red_axis / tower_frame_source
      都是调用方形参，默认 tower_frame_source="UNKNOWN"；
    - grep -rn "mixed_red_axis" --include=*.py：命中只有 tower_taxonomy.py 的定义/校验
      与 test_tower_taxonomy.py 的断言，没有任何"从图像/点云算出红半面朝向"的实现；
    - TABLE_EDGE/MAP/JIG 三者在代码里只以字符串常量出现（tower_taxonomy.py:302-313），
      没有实现"桌面边缘定 +X""雷达 map 位姿 + 相机外参""夹具定方向"中的任何一条；
      capture 侧只会把命令行字符串抄进 manifest（capture_rgbd.py:1194 → build_reference :739-763）。
    结论：30 个结构类里 24 个三层类中的 8 个（4 种底色 × POS_X/NEG_X/POS_Y/NEG_Y）
    在当前代码库里没有任何生产者，只能由外部喂参；docs/tower_taxonomy.md:158-171 说
    "30 个结构各有一条 profile"，但 profile 只是采集命名，不是分类能力。
  reproduction_steps:
    - "grep -rn 'mixed_red_axis' r8 --include=*.py，排除 tower_taxonomy.py 与 test_*，确认无生产者"
    - "grep -rn 'TABLE_EDGE\\|REPRODUCIBLE_FRAME_SOURCES' r8 --include=*.py，确认只有枚举/判定，无建立实现"
    - "读 tower_taxonomy.py:339-346 与 364-386，确认 mixed_red_axis=None 时 tower_class 恒为 None（:379-383）"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_perception/tower_structure（塔顶朝向判定 + 参考系解析）"
  required_tests:
    - "给一张混色塔顶的 RGB-D + 已知 TABLE_EDGE 参考，必须能产出 mixed_red_axis 与 tower_class=*_TOP_MIXED_RED_POS_X 之类的具体类名"
    - "参考系缺失时必须输出 tower_class=null + top_up_face='MIXED' + flags=['TOP_FACE_UNKNOWN'] + tower_state='PARTIALLY_VISIBLE'（已有 test_tower_taxonomy.py:271-276 覆盖，需保留为等价测试）"
    - "同一塔在 TABLE_EDGE 与 MAP 两种来源下必须给出一致的轴名（符号约定一致性测试）"
```

---

## NVWA-AUDIT-107：`--ref-frame` 默认断言 `TABLE_EDGE`，真实 session 里该字段无任何数值支撑

```yaml
issue:
  id: NVWA-AUDIT-107
  source_repository: nvwa_update
  source_file: "r8/capture/capture_rgbd.py:432"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: CAPTURE_QUALITY
  severity: HIGH
  title: "表格参考系默认就是 table_edge，无需任何操作即被记成可复现来源；唯一带该字段的真实 session 里 yaw/height/standoff/map_pose 全是 null"
  evidence: >
    capture_rgbd.py:432-434：--ref-frame 的 choices 含 table_edge/map/jig/unknown，
    default="table_edge"；build_reference(:739-763) 在未给 --ref-yaw-deg/--camera-height/
    --standoff/--map-pose 时把这些值全部填 None，但 ref_frame 仍是 "TABLE_EDGE"。
    tower_taxonomy.py:310 把 TABLE_EDGE 列入 REPRODUCIBLE_FRAME_SOURCES，
    :405 direction_reliable = tower_frame_source in REPRODUCIBLE_FRAME_SOURCES and mixed_red_axis is not None。
    真实证据：r8/raw/sessions/S03_TOP_001/manifest.json 的 camera_reference =
      {"ref_frame":"TABLE_EDGE","yaw_deg":null,"yaw_key":null,"pitch_key":null,
       "height_m":null,"standoff_m":null,"map_pose":null,"granularity":"session",
       "note":"手持走位无逐帧位姿；ref_frame=MAP 时以雷达 map 位姿为准"}
    该 session 的 argv 是 "--scenario S03 --count 500"，没有给任何参考系参数，
    即 TABLE_EDGE 是默认值硬写进去的。另一个真实 session S01_R_001 的 manifest.json
    甚至没有 camera_reference 键（采集 20:05:18–20:08:08，早于引入该字段的提交 20:08:38），
    说明同一批 raw 数据里该字段存在两种 schema。
    docs/reference_frame.md 的 TABLE_EDGE 建法（贴胶带、画箭头、每次摆塔对齐）在代码里没有任何校验。
  reproduction_steps:
    - "读 capture_rgbd.py:432-434，确认 default='table_edge'"
    - "读 raw/sessions/S03_TOP_001/manifest.json 的 camera_reference，确认 ref_frame 有值而其余全 null"
    - "读 raw/sessions/S01_R_001/manifest.json 的键列表，确认没有 camera_reference"
    - "对照 tower_taxonomy.py:310 与 :405，确认 TABLE_EDGE 会直接把 direction_reliable 变成 True（只要 mixed_red_axis 非空）"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_perception/tower_structure（参考系来源的事实纪律）+ nvwa_common/nvwa_facts（参考系的 TruthValue 表达）"
  required_tests:
    - "未显式声明参考系时，ref_frame 必须是 UNKNOWN/未设置，不得默认为 TABLE_EDGE"
    - "TABLE_EDGE 声明必须伴随至少一个可复核量（yaw_deg 或 map_pose），否则 direction_reliable 必须为 False"
    - "manifest schema 必须有版本号与向后兼容规则，缺 camera_reference 的旧 session 读取时不得静默当 TABLE_EDGE"
```

---

## NVWA-AUDIT-108：训练只跑 36/200 epoch，且实跑 `args.yaml` 与提交的训练脚本参数冲突

```yaml
issue:
  id: NVWA-AUDIT-108
  source_repository: nvwa_update
  source_file: "r8/runs/yolo11n_pose_adam_68k/results.csv:1"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: EVALUATION
  severity: HIGH
  title: "训练中途终止（36/200 epoch，patience=40 未触发），且 hsv_s/hsv_v/close_mosaic 与仓库脚本声明的'增强全关'相反"
  evidence: >
    (1) results.csv 只有 36 行数据（epoch 1..36），最后一列 lr/pg0=0.000927057（cos 退火未走完），
    time=39681.3 s≈11.02 h；args.yaml:5 epochs: 200、:7 patience: 40。
    36 < 200 且 36 < best+40，既非跑完也非早停 → 中途终止。
    (2) 缺收尾产物：args.yaml:45 plots: true，但 runs/yolo11n_pose_adam_68k/ 下没有
    results.png / val_batch*.jpg / confusion_matrix.png / labels_correlogram.jpg（实测只有
    args.yaml、results.csv、labels.jpg、train_batch0/1/2.jpg、weights/），
    与"训练未走到 save_plots 阶段"一致。
    (3) 实跑参数与提交脚本冲突（args.yaml vs scripts/train_pose_68k.sh）：
      hsv_s   : 0.7  vs 0.0（train_pose_68k.sh:47）
      hsv_v   : 0.4  vs 0.0（train_pose_68k.sh:47）
      close_mosaic: 10 vs 0（train_pose_68k.sh:52）
      exist_ok: false vs True（train_pose_68k.sh:57）
    脚本 :43-45 的注释明确写「色相抖动会破坏红/蓝语义；Mosaic/Mixup 会造出不存在的堆叠关系」，
    即 args.yaml 记录的那次训练违反了脚本自己声明的红线（hsv_s/hsv_v 非 0）。
    (4) 指标只能在合成 val 上读：results.csv 第 36 行
    metrics/mAP50(P)=0.93524、metrics/mAP50-95(P)=0.92130、metrics/mAP50(B)=0.98820；
    独立 test split 验收从未执行（runs/ 下无 val_test/，scripts/val_pose_68k.sh 存在但无产物）。
  reproduction_steps:
    - "wc -l r8/runs/yolo11n_pose_adam_68k/results.csv → 37（含表头），即 36 个 epoch"
    - "读 args.yaml 的 epochs/patience/hsv_s/hsv_v/close_mosaic/exist_ok，与 scripts/train_pose_68k.sh:47,52,57 逐项对比"
    - "ls r8/runs/ → 只有 yolo11n_pose_adam_68k 一个目录；无 val_test/、smoke_pose/、predict_test/"
    - "python3 读 results.csv，取 metrics/mAP50(P) 的最大行与最后一行"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_perception/tower_structure（训练配置与验收）+ docs/acceptance/acceptance_matrix.md"
  required_tests:
    - "训练必须可复现：由仓库内脚本启动，产物 args.yaml 必须与该脚本参数逐项一致（加一致性断言）"
    - "训练必须跑满 epochs 或由 patience 触发早停，并把停止原因写进 run 目录"
    - "必须在独立 test split 上产出一份验收报告（mAP + pose mAP + 可见点数分布 + 每类 PCH）"
```

---

## NVWA-AUDIT-109：`test_yaw_symmetry_is_explicit` 里的断言是 `... or True`，恒真，什么都没验证

```yaml
issue:
  id: NVWA-AUDIT-109
  source_repository: nvwa_update
  source_file: "r8/pose/test_pose_solver.py:295"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: EVALUATION
  severity: HIGH
  title: "「转 90° 后投影完全相同」这条前提被写成 assert ... or True，永远不会失败"
  evidence: >
    test_pose_solver.py:292-295：
      uv1 = project(corners, R1, t)
      uv2 = project(corners, R2, t)
      # 纯色方块转 90° 后投影**完全相同**（说明几何上无法区分，必须靠等价集表达）
      assert np.allclose(np.sort(uv1, axis=0), np.sort(uv2, axis=0), atol=1e-6) or True
    assert 表达式整体被 or True 短路，恒为真。AGENTS.md:94 明令"禁止 assert(true)"。
    而且这条断言本身在数学上也不成立：方块绕竖直轴转 90° 后，编号集合{(x,y)}确实不变，
    但 np.sort(..., axis=0) 是对**列独立**排序，不是点的集合比较，写法也错。
    该测试的其余断言（:301-302）只检查"两个解 yaw 差是 90° 的整数倍"和
    "等价集长度是 4"，这两条无论几何前提是否成立都会通过（都是 _yaw_and_tilt 的构造性质）。
  reproduction_steps:
    - "读 r8/pose/test_pose_solver.py:287-302"
    - "把该行改成不带 or True 的 assert np.allclose(...)，观察它是否失败（说明原断言是假命题）"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry（等价测试基线）"
  required_tests:
    - "必须去掉 or True，用正确写法断言：把 uv2 的编号按 symmetry_group 置换后与 uv1 逐点相等"
    - "必须断言：同一外观下 yaw_deg 可以不同但 yaw_equivalent_deg 集合交集非空"
    - "必须有一条会失败的负例（例如把对称步长改成 45°，测试必须红）"
```

---

## NVWA-AUDIT-110：共面 4 点只有 IPPE 一条求解路径，没有回退，求解器失败时报成 `REPROJECTION_TOO_LARGE`

```yaml
issue:
  id: NVWA-AUDIT-110
  source_repository: nvwa_update
  source_file: "r8/pose/pose_solver.py:382-384"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: PNP_AMBIGUITY
  severity: MEDIUM
  title: "共面分支只调 SOLVEPNP_IPPE，无 EPNP/SQPNP/AP3P 回退；IPPE 数值失败时被归因为重投影超限"
  evidence: >
    pose_solver.py:382-390：
      if planar:   res.method="PLANAR_IPPE_MULTI"; cands += _generic(..., cv2.SOLVEPNP_IPPE)
      else:        EPNP + (若有) SQPNP + n<=5 时 C(n,4) 个 AP3P 子集枚举
    共面分支没有任何回退。_generic(:299-309) 只在 cv2.error 时返回空列表，
    不检查返回值里是否含 nan/inf。:408-413 的淘汰用 cam[:,2] <= 1e-6 与 rms <= max_rms_px，
    nan 参与比较恒为 False → 所有候选被丢 → :415 报 REPROJECTION_TOO_LARGE。
    实测（/tmp 副本）：只给上顶面 4 点（planar），相机与顶面近乎共面时（t=(0,0.35,1.6)，
    即相机高度与顶面齐平），yaw=0/15/30/45/60/75 在多个距离上 IPPE 返回两解均为 nan，
    21 个配置里 14 个得到 UNKNOWN 且 reason 只有 REPROJECTION_TOO_LARGE ——
    真实原因是求解器数值退化而不是重投影大，reason 会误导现场排查。
  reproduction_steps:
    - "python3: K 用真实 720P 内参，物体仅上顶面 4 点（vis[4..7]=2），t=(0,0.35,1.6)，yaw 取 0..90 步长 15"
    - "对每个 yaw 调 solve_pose，观察 status/reasons/candidates"
    - "直接调 ps._generic(obj, pts, K, D, cv2.SOLVEPNP_IPPE) 打印返回的 rvec/tvec，确认含 nan"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry"
  required_tests:
    - "共面分支必须至少有两类求解器（如 IPPE + SQPNP），任一路给出的候选必须做 isfinite 过滤"
    - "求解器全失败必须给出 SOLUTION_NUMERIC_FAILURE 之类的独立 reason，不得与 REPROJECTION_TOO_LARGE 混用"
    - "共面 4 点在相机与平面近乎共面时必须稳定给出 UNKNOWN 且 reason 正确"
```

---

## NVWA-AUDIT-111：镜像二义性与 yaw 对称性没有分开报，`ambiguous` 通道在实测中从未触发

```yaml
issue:
  id: NVWA-AUDIT-111
  source_repository: nvwa_update
  source_file: "r8/pose/pose_solver.py:114"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: SYMMETRY
  severity: MEDIUM
  title: "PoseResult 只有一个布尔 ambiguous，无法区分'镜像（IPPE 两解）'与'C4 yaw 等价'；两个 AMBIGUOUS_* reason 在合成扫描中一次未触发"
  evidence: >
    docs/keypoint_pose_spec.md:95-96 要求：「平板相机近似正对时，平面 4 点还存在镜像二义性
    （IPPE 的两解），这是与 yaw 对称性**不同**的另一类歧义，必须分开报。」
    代码侧 PoseResult（pose_solver.py:100-116）只有 ambiguous: bool 一个字段，
    以及 reasons 里的字符串 AMBIGUOUS_UNRESOLVED(:449)/AMBIGUOUS_NO_DEPTH(:461)，没有独立字段。
    yaw 等价信息走的是另一条字段（symmetry/yaw_equivalent_deg，:112-113，构造于 :279-280），
    下游无法用结构化的方式回答"这次是镜像歧义还是对称歧义"。
    可达性实测（/tmp 副本，全程 Noise ≤0.5 px）：
      - 4 点平面（仅上顶面）× 12 yaw × 4 tilt × 6 次噪声 = 288 例，ambiguous 触发 0 次；
      - 深度噪声 0/5/15/30/60 mm 各 288 例，ambiguous 触发 0 次（60 mm 时靠
        max_depth_residual_mm=50 把 163 例打成 UNKNOWN，而不是靠 ambiguous）；
      - 4 点平面全套 1707 例 + 非共面 4/5 点四类配置 1430 例，ambiguous 触发 0 次。
    原因可解释：IPPE 的第二解是"方块倒扣"（实测 tilt≈180°），其重投影 RMS 通常 2–16 px，
    远大于 ambiguity_margin_px=0.5，因此总被 :412 的 rms<=3.0 或 :444 的比较分开。
    也就是说这两个 reason 分支在本审计能构造的所有输入上都是不可达的，其正确性无任何证据。
  reproduction_steps:
    - "读 pose_solver.py:100-116、:442-463，确认只有 ambiguous 一个布尔"
    - "对 4 点平面/非共面 4-5 点做参数扫描 + 像素噪声 0.5 px + 深度噪声 0..60 mm，统计 res.ambiguous"
    - "直接调 ps._generic(..., SOLVEPNP_IPPE) 打印两解的 rms/tilt，确认第二解 tilt≈180°、rms 远大于 0.5 px"
  status: NOT_VERIFIED
  missing_for_verification: "能真实触发 AMBIGUOUS_UNRESOLVED / AMBIGUOUS_NO_DEPTH 的输入（例如近正对平面 + 毫秒级噪声 + 特定角点配置），以及真实深度相机数据"
  target_module: "nvwa_common/nvwa_geometry"
  required_tests:
    - "PoseResult 必须有分离字段：mirror_ambiguous / symmetry_group / yaw_equivalent_deg，禁止共用一个布尔"
    - "必须构造并固定一条能触发镜像歧义的用例（期望 UNKNOWN + 专门 reason），防止该分支变成死代码"
    - "必须有一条用例断言 yaw 等价集与镜像歧义同时出现时两者都被报出、互不覆盖"
```

---

## NVWA-AUDIT-112：`tilt > 25°` 只追加 reason，不参与降级

```yaml
issue:
  id: NVWA-AUDIT-112
  source_repository: nvwa_update
  source_file: "r8/pose/pose_solver.py:505-513"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: OTHER
  severity: MEDIUM
  title: "倾斜超过 25° 时只加 TILTED reason，status 仍可为 FULL；重力方向这个最强的物理先验没有用来否决"
  evidence: >
    pose_solver.py:505-506：
      if res.tilt_deg > 25.0: reasons.append("TILTED")
    随后 :508-513：degraded 只由 DEPTH_RESIDUAL_TOO_LARGE(:499-501) 与
    PNP_VS_DEPTH_DISAGREE(:502-504) 置位，TILTED 不影响 degraded，也不影响 FULL/PARTIAL 判定。
    25.0 这个阈值还是硬编码（不在 PoseConfig:79-97 里），改不动、也没有物理依据注释。
    PoseConfig 里明明已有 up_cam(:95, (0,-1,0)) 这个重力先验，_yaw_and_tilt(:263) 也已算出 tilt，
    却只用来生成一个文本标记。字段契约（docs/keypoint_pose_spec.md:118-133）里
    tilt_deg 也不是 FULL/PARTIAL 的判据。
  reproduction_steps:
    - "读 pose_solver.py:494-514，确认 TILTED 不修改 degraded/status"
    - "构造 tilt=30° 的合成真值（test_pose_solver.py:49-54 的 make_pose 支持 tilt 参数），
       8 点全可见、无深度，调 solve_pose，观察 status 是否为 FULL 而 reasons 只含 TILTED"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry"
  required_tests:
    - "tilt 超过配置阈值必须降级（至少 PARTIAL，建议 UNKNOWN）并给出独立 reason"
    - "阈值必须进 PoseConfig 并有物理依据注释（塔必须竖直摆放，倾斜容差来自规则或工装）"
    - "必须有一条 tilt>T 的用例断言 status 不再是 FULL（当前 16 项里没有任何 tilt 相关用例）"
```

---

## NVWA-AUDIT-113：3 点分支跳过深度残差、交叉校验与倾斜判定

```yaml
issue:
  id: NVWA-AUDIT-113
  source_repository: nvwa_update
  source_file: "r8/pose/pose_solver.py:353-378"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: DEPTH_FALSIFICATION
  severity: MEDIUM
  title: "3 点走 DEPTH_KABSCH_3PT 后只查重投影就返回 PARTIAL，不检查 depth_residual / pnp_vs_depth_delta / TILTED"
  evidence: >
    pose_solver.py:353-378：3 点分支在 :369-372 只做 rms > max_rms_px 一项检查，
    然后 :374 _fill_pose、:376 status=PARTIAL、:377 覆写 method、:378 return。
    因此根本走不到 :482-504（depth_residual 赋值、pnp_vs_depth_delta 计算、
    DEPTH_RESIDUAL_TOO_LARGE / PNP_VS_DEPTH_DISAGREE / TILTED 判定）。
    而 3 点解是**完全由深度抬升决定**的（:362 lift_to_camera + :366 kabsch），
    恰恰是最需要深度自洽性检查的一档。docs/keypoint_pose_spec.md:66 只说
    「3 点 → 多解枚举 + 必须有深度 corroborate 才能出位姿 → PARTIAL」，
    没有说"有深度就不用交叉校验"，而 pose_solver.py:23-24 的模块注释把深度定位为证伪器。
    另外该分支也没有 ambiguous 判定（3 点无多解可言，属可接受，但应在文档里写明）。
  reproduction_steps:
    - "读 pose_solver.py:353-378，确认 return 早于 :482-504"
    - "构造 3 点（仅上顶面 3 个顶点）+ 合成深度，把深度整体偏 45 mm（< 50 mm 门限），
       观察 status 仍为 PARTIAL 且 depth_residual_mm 为 None（未被计算）"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry"
  required_tests:
    - "3 点分支必须同样输出 depth_residual_mm 与 pnp_vs_depth_delta_mm"
    - "3 点 + 深度整体偏 45 mm 时必须降级（当前必然 PARTIAL）"
    - "3 点 + tilt>阈值 时必须降级"
```

---

## NVWA-AUDIT-114：两个 4 点平面测试写成"要么…要么…"，关键行为错了也不会红

```yaml
issue:
  id: NVWA-AUDIT-114
  source_repository: nvwa_update
  source_file: "r8/pose/test_pose_solver.py:165-199"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: EVALUATION
  severity: MEDIUM
  title: "test_partial_4_points_planar_without_depth 与 test_planar_4_points_depth_resolves_ambiguity 的关键断言都是集合判定，且实测恒走同一分支"
  evidence: >
    (1) test_pose_solver.py:177 assert res.status in (ps.PARTIAL, ps.UNKNOWN)，
        :179-180 只有 status==UNKNOWN 时才额外断言 AMBIGUOUS_NO_DEPTH；
        实测该用例恒为 PARTIAL 且 reasons 为空（本审计复跑：status=PARTIAL, reasons=[]），
        所以 :179-180 那段分支从不执行，AMBIGUOUS_NO_DEPTH 这个 reason 从未被断言过。
    (2) test_pose_solver.py:195 assert res.status in (ps.PARTIAL, ps.UNKNOWN)，
        :196-199 只有 PARTIAL 时才检查位姿误差，且阈值放宽到 60 mm。
        一个"永远返回 UNKNOWN"的实现能让这两个测试全绿。
    (3) 这两个用例合起来本该钉住"镜像二义性必须报出来"，实际什么都没钉住。
    AGENTS.md:93 要求"禁止跳过式空测试"，这类"集合判定 + 条件内断言"等价于半个空测试。
  reproduction_steps:
    - "在 /tmp 副本跑 python3 test_pose_solver.py，全绿（16/16）"
    - "把 pose_solver 里 :459-463 的 AMBIGUOUS_NO_DEPTH 分支整段删掉，重跑测试 → 仍然 16/16 通过（说明无测试保护）"
    - "读 test_pose_solver.py:165-199 确认断言的集合性质"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry（测试基线）"
  required_tests:
    - "每个用例必须断言唯一确定的状态与 reason 集合（不是 in (...)）"
    - "必须有一条能把'删掉 ambiguous 分支'变红的测试"
    - "位姿误差阈值必须按物理依据给（当前 40/60/80 mm 三档无出处注释）"
```

---

## NVWA-AUDIT-115：合成真值测试的覆盖缺口（缺哪些情形、缺哪个函数）

```yaml
issue:
  id: NVWA-AUDIT-115
  source_repository: nvwa_update
  source_file: "r8/pose/test_pose_solver.py:115-345"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: EVALUATION
  severity: MEDIUM
  title: "16 项用例覆盖不到 v=1、6 点、TILTED、两个 AMBIGUOUS reason、真实畸变、空深度图、深度噪声"
  evidence: >
    已覆盖（实测 16/16 通过）：test_full_8_points(:115)、test_full_7_points_one_occluded(:134)、
    test_partial_5_points_nonplanar(:150)、test_partial_4_points_planar_without_depth(:165)、
    test_planar_4_points_depth_resolves_ambiguity(:183)、test_three_points_with_depth_is_partial(:205)、
    test_three_points_without_depth_is_unknown(:222)、test_two_points_is_unknown(:237)、
    test_depth_falsifies_pose(:254)、test_clean_depth_keeps_full(:270)、
    test_yaw_symmetry_is_explicit(:287)、test_nearest_equivalent_yaw(:305)、
    test_planar_detection(:316)、test_bad_input_shape(:323)、
    test_z_behind_camera_rejected(:329)、test_top200_uses_own_edge(:339)。
    未覆盖（逐条给出缺的原因）：
      a) v=1 从没出现：全部用例 vis 只用 0 或 2（:122,138-140,154-156,170-172,187-189,209-211,
         226-228,241-242,258,274,297-298,335,343）。
      b) 6 点（FULL 的临界档，pose_solver.py:510 n>=6）没有任何用例；只有 8/7/5/4/3/2。
      c) TILTED（tilt>25°）与 tilt 相关断言全无 —— make_pose 支持 tilt 参数(:49-54)但所有用例 tilt<=20。
      d) AMBIGUOUS_UNRESOLVED / AMBIGUOUS_NO_DEPTH 两个 reason 从未被断言发生过（见 NVWA-AUDIT-114）。
      e) DEPTH_RESIDUAL_TOO_LARGE 与 PNP_VS_DEPTH_DISAGREE 只在同一用例里用 or 断言(:265-266)，
         没有分别单独触发的用例，无法定位是哪条门限生效。
      f) 畸变全用 D_ZERO(:27)，而真实相机是 rational_polynomial 8 项
         （raw/sessions/S01_R_001/camera_info.yaml），D!=0 这条路径 0 覆盖。
      g) 深度图"在关键点处无有效回波"（无遮挡空洞/反光）没有用例（见 NVWA-AUDIT-102）。
      h) 深度噪声没有用例：synth_depth(:63-80) 只支持整体 offset_mm，没有任何随机噪声/空洞。
      i) 单点在相机后方（部分点在 z<=0）没有用例，只有整物体在背后(:329-336)。
      j) top200 只测了 8 点 FULL(:339)，3/4/5 点的 top200 无覆盖。
      k) DEGENERATE_POINTS(:363-365)、DEPTH_MISSING_AT_KEYPOINT(:359-361)、
         SOLVER_FAILED(:401-403)、INSUFFICIENT(:342-345) 里只有 TOO_FEW_POINTS 被覆盖。
  reproduction_steps:
    - "grep -n 'vis\\[\\|= 2\\|= 0\\|np.full(8' r8/pose/test_pose_solver.py，确认没有 v=1"
    - "grep -c 'def test_' r8/pose/test_pose_solver.py → 16；逐项对照 pose_solver.py 的所有 reason 字符串，列出未断言项"
    - "在 /tmp 副本把 pose_solver.py 的 TILTED / DEGENERATE_POINTS / DEPTH_MISSING_AT_KEYPOINT 分支删除，重跑测试确认仍全绿"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry（测试基线）"
  required_tests:
    - "为 pose_solver 里出现的每一个 reason 字符串各写一条能触发它的用例（当前 9 个 reason 里 5 个无覆盖）"
    - "v=1 至少一条：同一点 v=1 与 v=2 结果必须不同"
    - "6 点 FULL 临界档一条；3/4/5 点的 top200 各一条；D!=0 一条；深度含随机噪声与空洞各一条"
    - "每条门槛（max_rms_px / max_depth_residual_mm / depth_separation_mm / crosscheck_mm）都有'刚好过'与'刚好不过'两侧的用例"
```

---

## NVWA-AUDIT-116：合成集无畸变且 HFOV 不覆盖真实相机（93.09°），成像几何域外

```yaml
issue:
  id: NVWA-AUDIT-116
  source_repository: nvwa_update
  source_file: "r8/datasets/tower_pose_68k/metadata/config_snapshot/render.yaml:3"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: OTHER
  severity: MEDIUM
  title: "合成数据 D=0、HFOV 采样 [55,85]°（fx 698–1229），真实相机 HFOV=93.09°（fx=606.35）且带 8 项有理畸变"
  evidence: >
    合成侧：render.yaml:3 backend 声明 "no distortion"；:10 distortion: [0,0,0,0,0]；
    :13 hfov_deg_range: [55.0, 85.0]；实测样本 per_image/p001_R_test_000000.json 的
    K=[[752.1627,0,642.8064],[0,752.1627,359.0354],[0,0,1]]，distortion 5 个 0。
    由此 fx ∈ [(1280/2)/tan(85°/2), (1280/2)/tan(55°/2)] = [698.44, 1229.43]。
    真实侧：raw/sessions/S01_R_001/camera_info.yaml
    distortion_model: rational_polynomial，
    d = [0.3613773584365845, -2.521404504776001, -0.0002992780355270952,
         -8.514279761584476e-05, 1.4550108909606934, 0.23768140375614166,
         -2.3318235874176025, 1.375420331954956]（8 项），
    k = [606.349365234375, 0, 644.3511352539062, 0, 606.3788452148438, 361.7059020996094, ...]，
    即 hfov = 2·atan(640/606.3494) = 93.09°，fx=606.35 **小于合成采样下界 698.44**。
    也就是说：68k 里没有任何一张图的成像几何与真实相机一致；
    pose_solver 的 max_rms_px=3.0 门限是在"无畸变+更窄视场"下校准的，
    在真实畸变下同一门限的物理含义会变。
    另外 r8/pose/test_pose_solver.py:27 用 D_ZERO 配真实 K，也没有覆盖 D!=0。
  reproduction_steps:
    - "读 render.yaml:3,10,13 与 per_image 样本的 K/distortion"
    - "读 raw/sessions/S01_R_001/camera_info.yaml 的 k 与 d"
    - "python3 计算 2*atan(640/606.349365234375) 与 (640)/tan(radians(85/2)) 对照"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_perception/tower_structure（数据域）+ nvwa_common/nvwa_geometry（畸变处理）"
  required_tests:
    - "合成渲染必须使用真实相机内参（或至少覆盖 93° 视场）与 8 项有理畸变，或显式声明域外并配一次真实数据验收"
    - "pose_solver 必须有 D!=0 的等价测试，且 max_rms_px 在去畸变后的坐标上定义（先 undistort 再 PnP）"
    - "必须在真实 Kinect 数据上报告 rms_px 与 depth_residual_mm 的分布，证明 3.0 px / 50 mm 门限可用"
```

---

## NVWA-AUDIT-117：34 与 30 之间没有校验器，两套 profile 定义并存且字段不同

```yaml
issue:
  id: NVWA-AUDIT-117
  source_repository: nvwa_update
  source_file: "r8/datasets/tower_pose_68k/metadata/config_snapshot/profiles.json:39-51"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: TAXONOMY
  severity: MEDIUM
  title: "capture/profiles.yaml（32 条，30 类+2 负样本）与 config_snapshot/profiles.json（34 条，含 4 个 *_SHIFT）两套定义并存，无转换器、无一致性检查"
  evidence: >
    (1) r8/capture/profiles.yaml：32 条 = 30 个 TOWER_CLASSES + _EMPTY + _OCCLUDED
        （生成逻辑 tower_taxonomy.py:474-497；实测 len(profiles)==32）；
        每条字段 = {session, prefix, label, expected, notes}。
    (2) r8/datasets/tower_pose_68k/metadata/config_snapshot/profiles.json：
        34 条（profile_id 1..34）；字段 = {profile_id, profile_name, bottom_to_top,
        shift_m, cap_red_normal}。两套字段**没有任何重叠**。
    (3) 差集 4 个 = RR_SHIFT/RB_SHIFT/BR_SHIFT/BB_SHIFT，其 bottom_to_top 与同名无 SHIFT 版本
        完全相同，只有 shift_m=[0.055,-0.025]（profiles.json:46-49,72-75,98-101,124-127）；
        cap_red_normal 为 null。它们不是结构类（见 r8_visual_pipeline_inventory.md §3.3），
        但任何"用 TOWER_CLASSES 校验 per_profile 键"的代码都会报错，
        反过来说仓库里也没有任何代码做这个校验。
    (4) 生成 profiles.json 的 build_pose_68k.py 不在仓库内（find 无结果），
        source_manifest.json:4 的 source_root 指向仓库外 /home/yht/Yolo11/nvwa_r8_pose，
        因此这 34 条定义无法从仓库内重建或复现。
  reproduction_steps:
    - "python3 -c 读 capture/profiles.yaml 与 config_snapshot/profiles.json，比较键集合与字段集合"
    - "diff 差集：34 − 30 = {RR_SHIFT, RB_SHIFT, BR_SHIFT, BB_SHIFT}"
    - "find /data/workspace/nvwa_update -iname 'build_pose_68k*'  → 0"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_perception/tower_structure（类与场景的命名分层）"
  required_tests:
    - "必须有单一数据结构同时表达'结构类'与'采集变体'，并带一个校验函数：变体不属于结构类时不得让下游误判"
    - "*_SHIFT 必须映射到 (tower_class, alignment flags, dx_mm, dy_mm)，不能只留一个 profile 名"
    - "结构类集合与 profile 集合的差集必须被显式断言（当前 4 个差额应作为固定期望值）"
```

---

## NVWA-AUDIT-118：`left30` 的偏航符号在采集侧与采集计划侧相反

```yaml
issue:
  id: NVWA-AUDIT-118
  source_repository: nvwa_update
  source_file: "r8/capture/capture_rgbd.py:735"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: CAPTURE_QUALITY
  severity: MEDIUM
  title: "同一个机位键 left30 在 capture_rgbd.py 里是 +30°，在 capture_plan.py 里是 −30°"
  evidence: >
    capture_rgbd.py:733-736：
      #: 机位 key -> 相机光轴相对参考系 +X 的偏航角（逆时针为正，左转为正）
      YAW_DEG = {"front": 0.0, "left30": 30.0, "right30": -30.0,
                 "left60": 60.0, "right60": -60.0}
    taxonomy/capture_plan.py:54-60：
      #: (键, 中文, 偏航角度)。偏航是**相机相对塔**转过的角度：左=负，右=正，正视=0
      YAW_VIEWS = (("front","正对",0), ("left30","左 30°",-30), ("right30","右 30°",30),
                   ("left60","左 60°",-60), ("right60","右 60°",60))
    两份是同一批机位键，符号完全相反。docs/reference_frame.md 又说
    「`--view left30` 时偏航角会自动记成 `+30°`」（与 capture_rgbd 一致）。
    build_reference(capture_rgbd.py:739-763) 会把 YAW_DEG 的值写进
    manifest.camera_reference.yaw_deg，而 capture_plan.py 的 YAW_VIEWS 用于采集配额分配与
    scenarios.yaml 生成（:635-657），两者的"左 30°"在物理上是不同方向。
  reproduction_steps:
    - "grep -n 'YAW_DEG\\|left30' r8/capture/capture_rgbd.py r8/taxonomy/capture_plan.py"
    - "读 docs/reference_frame.md 中 TABLE_EDGE 一节的 --view left30 说明"
    - "构造 --view left30:low 走 build_reference，确认 yaw_deg=+30.0"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_perception/tower_structure（机位/参考系常量单一来源）"
  required_tests:
    - "机位键→偏航角的映射必须只有一处定义，两个模块共享同一常量"
    - "必须有一条测试断言 capture_rgbd 与 capture_plan 对同一 view 键给出同一个角度与同一个符号约定"
    - "符号约定必须在 docs 与代码注释里用同一句话表述（当前两处注释互相矛盾）"
```

---

## NVWA-AUDIT-119：数据集引用的三份文件在仓库中不存在（策略/规范/生成器）

```yaml
issue:
  id: NVWA-AUDIT-119
  source_repository: nvwa_update
  source_file: "r8/datasets/tower_pose_68k/dataset.yaml:1-6"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: EVALUATION
  severity: MEDIUM
  title: "SYMMETRY_POLICY.md、KEYPOINT_SCHEMA.md、build_pose_68k.py 三份被引用的文件都不在仓库里"
  evidence: >
    dataset.yaml:1 「由 build_pose_68k.py 生成」；:5 「关键点编号见 KEYPOINT_SCHEMA.md」；
    :6 「见 SYMMETRY_POLICY.md」。
    实测：
      find /data/workspace/nvwa_update -iname "*symmetry*"       → 0
      find /data/workspace/nvwa_update -iname "*KEYPOINT_SCHEMA*" → 0
      find /data/workspace/nvwa_update -iname "build_pose_68k*"   → 0
      grep -rl "SYMMETRY_POLICY" /data/workspace/nvwa_update
        → 只有 3 个引用方：tower_pose_68k/README.md:33、dataset.yaml:6、metadata/qc_report.json(caveats[2])
    source_manifest.json:4 source_root="/home/yht/Yolo11/nvwa_r8_pose"（仓库外），
    generator.version="nvwa-r8-pose-gen 1.0.0"、source_content_hash="14a2d443c26cad78"。
    后果：68k 数据集的关键点编号契约、对称性冲突的处置结论、以及生成器本身都不可复核；
    qc_report.json 的 PASS_WITH_1_QA_FLAG 结论无法独立重算。
  reproduction_steps:
    - "依次执行上面 4 条 find/grep"
    - "读 source_manifest.json:4 与 :69-84，确认 generator 与 source_root 都在仓库外"
  status: OPEN
  target_module: "docs/migration（证据链）+ nvwa_br/nvwa_br_perception/tower_structure（数据契约）"
  required_tests:
    - "数据集目录内被引用的每一份文档/脚本必须存在，且由 CI 校验引用可解析"
    - "数据集必须在仓库内可重建（生成器 + 配置快照 + 内容 hash 三者齐全）"
    - "qc_report 必须可由仓库内脚本重跑并得到同一 verdict"
```

---

## NVWA-AUDIT-120：`datasets/my_train.py` 用 detect 权重在 pose 数据集上训练，且改写所有 Conv 激活

```yaml
issue:
  id: NVWA-AUDIT-120
  source_repository: nvwa_update
  source_file: "r8/datasets/my_train.py:13-17"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: OTHER
  severity: MEDIUM
  title: "my_train.py 加载 yolo11n.pt（检测头）在 kpt_shape[8,3] 的 pose 数据集上 train，并用 ReLU 替换全部 Conv 激活；文件未纳入 git"
  evidence: >
    my_train.py:10 ACTIVATION = torch.nn.ReLU()；:14-17 遍历 model.model.named_modules()，
    把所有 isinstance(module, Conv) 的 module.act 换成 ReLU；
    :13 model = YOLO("/home/yht/Yolo11/ultralytics111/ultralytics/yolo11n.pt") —— 是检测权重，
    不是 yolo11n-pose.pt；:19-41 model.train(data=.../tower_pose_68k/dataset.yaml, epochs=100,
    batch=32, imgsz=640, optimizer="AdamW", lr0=0.0005, warmup_epochs=10, patience=30,
    cls=0.75, project="runs/train/logo", name="meiclogo", exist_ok=True) ——
    与正式方案 scripts/train_pose_68k.sh（Adam、imgsz=960、batch=8、epochs=200、patience=40、
    exist_ok=True、name=yolo11n_pose_adam_68k）全面不一致；
    且 my_train.py 里没有任何 pose/kobj 相关超参，而正式方案的 kwargs 里有 pose/kobj
    （args.yaml:85-86 pose: 12.0 / kobj: 1.0）。
    该文件是 git status 里的未跟踪项（?? r8/datasets/my_train.py），
    路径 /home/yht/Yolo11/ultralytics111/... 在本机不存在（仓库外绝对路径）。
    Ultralytics 在 detect 权重 + pose 数据集上的具体行为（是否会重建 pose 头、是否直接报错）
    本次无法验证：NOT_VERIFIED，缺 ultralytics 运行环境（/home/yht/miniconda3/envs/yolo11）。
  reproduction_steps:
    - "读 r8/datasets/my_train.py 全文（41 行）"
    - "grep -n 'epochs\\|batch\\|imgsz\\|optimizer\\|patience' r8/datasets/my_train.py 与 r8/scripts/train_pose_68k.sh 对比"
    - "cd /data/workspace/nvwa_update && git status --porcelain | grep my_train"
  status: NOT_VERIFIED
  missing_for_verification: "ultralytics 运行环境（/home/yht/miniconda3/envs/yolo11/bin/python）与 /home/yht/Yolo11/ultralytics111/ultralytics/yolo11n.pt 权重；无法实跑确认 detect 权重在 pose 数据集上的实际行为"
  target_module: "docs/acceptance（训练方案单一来源）"
  required_tests:
    - "训练入口必须唯一：仓库内只保留一处可启动训练的脚本，其余实验脚本必须带显式 EXPERIMENT 标记并写明与正式方案的差异"
    - "必须断言 model.task == 'pose'（防止误用 detect 权重），失败即退出"
    - "所有权重/数据路径必须可由环境变量覆盖，禁止硬编码 /home/<user>/..."
```

---

## NVWA-AUDIT-121：`qc_report.json` 与当前磁盘状态不一致，`label_format_errors: 1` 已无法复现

```yaml
issue:
  id: NVWA-AUDIT-121
  source_repository: nvwa_update
  source_file: "r8/datasets/tower_pose_68k/metadata/qc_report.json:14"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: EVALUATION
  severity: MEDIUM
  title: "QC 报告记录 1 处标签格式错误，但全量重扫 68000 个标签文件得到 0 处；labels/ 目录 mtime 晚于 QC 时间"
  evidence: >
    qc_report.json checks.label_format_errors = 1，scope 声明"全量 68000 张（非抽样）…标签一一对应+29列"，
    validated_at = 2026-11-22，文件 mtime = 2026-11-22 23:14:35。
    本次全量重扫（68000 个 labels/{train,val,test}/*.txt，逐行检查空行与列数 != 29）：
      "检查标签文件数: 68000 / 问题条数: 0"。
    各 split 的标签文件 mtime 全部落在 2026-11-22 22:10:05–22:50:42（早于 QC），
    但目录 labels/ 自身的 mtime 是 2026-11-23 18:34:21 —— 晚于 QC 报告，
    说明 QC 之后 labels/ 下发生过条目增删（不是就地修改，否则文件 mtime 会变）。
    另外 labels 计数与 images 计数当前完全一致（47600/10200/10200），
    即现在没有"缺标签"的文件。所以 QC 报告描述的那个错误状态已经不可复现，
    该报告不能作为"当前磁盘数据"的证据。
  reproduction_steps:
    - "stat -c '%y %n' r8/datasets/tower_pose_68k/labels r8/datasets/tower_pose_68k/metadata/qc_report.json"
    - "全量扫描 labels/{train,val,test}/*.txt，统计列数 != 29 与空行的条数 → 0"
    - "读 qc_report.json 的 checks.label_format_errors 与 scope"
  status: NOT_VERIFIED
  missing_for_verification: "QC 之后 labels/ 目录的具体增删记录（缺 git 跟踪：r8/datasets/**/labels/**/*.txt 被 .gitignore 第 20 行排除），以及那份出错标签的原文"
  target_module: "docs/migration（证据链）+ nvwa_br/nvwa_br_perception/tower_structure（数据 QC）"
  required_tests:
    - "QC 报告必须绑定内容指纹（每个 split 的文件数与 SHA 摘要），指纹不符即报告失效"
    - "QC 必须可重跑，且重跑结果与归档报告逐字段一致"
    - "数据集标签必须纳入版本控制或可重建，不允许出现'报告说的状态已不存在'"
```

---

## NVWA-AUDIT-122：`run_tests.sh` 会改写被审仓库的生成物，且 `tmp` 变量从未使用

```yaml
issue:
  id: NVWA-AUDIT-122
  source_repository: nvwa_update
  source_file: "r8/run_tests.sh:20-28"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: OTHER
  severity: LOW
  title: "离线单测入口在'running tests'时重写 4 个受版本控制的生成物，无法在只读审计下运行"
  evidence: >
    run_tests.sh:21-23：
      tmp=$(mktemp -d)
      ( cd taxonomy && python3 tower_taxonomy.py --emit-yaml --emit-profiles --emit-cvat >/dev/null \
          && python3 capture_plan.py --emit >/dev/null ) || fail=1
      git diff --quiet -- taxonomy/tower_classes.yaml capture/profiles.yaml \
          capture/scenarios.yaml annotations/cvat_pose_labels.json && echo "  OK ..." || { ... }
    :20 tmp=$(mktemp -d) 之后从未使用（:29 rm -rf "$tmp"），是无效代码；
    主体逻辑是"重新生成 → git diff"，即测试会**写**这 4 个受版本控制的文件
    （git ls-files 确认 4 个文件都被跟踪）。若在只读审计或 CI 的只读工作树下运行即失败，
    若中途被打断会留下脏工作树。
    本次审计因此**未运行** run_tests.sh，改为在 /tmp 副本逐个跑 5 个 test_*.py（129 项全通过）。
  reproduction_steps:
    - "读 r8/run_tests.sh 全文（32 行）"
    - "cd /data/workspace/nvwa_update && git ls-files r8/taxonomy/tower_classes.yaml r8/capture/profiles.yaml r8/capture/scenarios.yaml r8/annotations/cvat_pose_labels.json（4 个都被跟踪）"
    - "grep -n 'tmp' r8/run_tests.sh（确认 mktemp 结果未使用）"
  status: OPEN
  target_module: "docs/migration（审计脚本约定）+ scripts/audit_legacy.sh"
  required_tests:
    - "生成物一致性检查必须在临时目录里 regenerate 再 diff，不得写工作树"
    - "run_tests.sh 必须在干净只读工作树下可运行（CI 用 git archive 解出的树验证）"
```

---

## NVWA-AUDIT-123：`_is_planar` 的 `len(obj) < 4` 分支在 `solve_pose` 里不可达

```yaml
issue:
  id: NVWA-AUDIT-123
  source_repository: nvwa_update
  source_file: "r8/pose/pose_solver.py:189-192"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: PNP_AMBIGUITY
  severity: LOW
  title: "共面判定的 '少于 4 点直接算共面' 分支永远走不到，且没有任何测试覆盖它"
  evidence: >
    _is_planar(:189-200) 第 191-192 行：if len(obj) < 4: return True。
    但唯一调用点 :350 planar = _is_planar(obj, cfg.planar_tol_m) 之前已经有
    :342-345 的 n < min_points(3) 早退，和 :353 的 n == 3 分支早退（该分支在 :378 return），
    因此在 :350 处 n 必然 >= 4。这个分支是死代码，给出"3 点也按平面处理"的假象。
    对应地，test_pose_solver.py:316-320 的 test_planar_detection 只测了 4 点/8 点，
    没有测 len<4 的行为，使这个分支既不可达也不被测试。
  reproduction_steps:
    - "读 pose_solver.py:189-200、:342-350、:353-378，确认 :350 处 n>=4 恒成立"
    - "copy 一份 pose_solver，在 _is_planar 的 len(obj)<4 分支插 raise，跑 test_pose_solver.py，确认 16 项仍全绿"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry"
  required_tests:
    - "要么删掉不可达分支，要么把它变成显式契约并有测试（3 点共面的行为必须写清）"
    - "覆盖率工具必须能指出不可达分支（当前无覆盖率门槛）"
```

---

## NVWA-AUDIT-124：`tower_pose_v1` / `tower_seg_v1` 是空目录壳，但仍被 README 列为交付物

```yaml
issue:
  id: NVWA-AUDIT-124
  source_repository: nvwa_update
  source_file: "r8/README.md:57-58"
  source_commit: "716dd040354c08a015f662d145b7059a557ed2c8"
  category: EVALUATION
  severity: LOW
  title: "README 声称存在 tower_seg_v1（YOLO-Seg 数据集）与 tower_pose_v1，实际两个目录 images/labels 里 0 个文件"
  evidence: >
    r8/README.md:57-58 目录树里写：
      datasets/tower_seg_v1/   YOLO-Seg 数据集（3 类）
      datasets/tower_pose_v1/  YOLO-Pose 数据集（同图 + 8 角点，kpt_shape [8,3]）
    实测：r8/datasets/tower_seg_v1/images/{train,val,test} 与 labels/{train,val,test} 各 0 个文件；
    r8/datasets/tower_pose_v1 同样各 0 个文件；两者只有 dataset.yaml。
    真正有数据的是未纳入 git 的 tower_pose_68k（47600/10200/10200）与 tower_pose_smoke
    （1020/306/306，软链子集）。
    同类不一致：r8/README.md:30 写 test_pose_solver.py "16 项"——实测 16/16 通过，这一条是准的；
    但 R8 的整体 YOLO-Seg 方案（README:12-16 的"实例分割 → 表面属性 → RGB-D 几何"三段式）
    在当前仓库里没有对应的数据集与训练产物。
  reproduction_steps:
    - "for s in train val test; do ls r8/datasets/tower_pose_v1/images/$s | wc -l; ls r8/datasets/tower_seg_v1/images/$s | wc -l; done  → 全 0"
    - "读 r8/README.md:55-60 与 :12-16"
  status: OPEN
  target_module: "docs/acceptance/acceptance_matrix.md"
  required_tests:
    - "README 列出的每个目录必须有非空内容或明确标 NOT_IMPLEMENTED"
    - "验收矩阵必须记录 Seg 路线是否放弃（当前只有 Pose 路线有数据与产物）"
```

---

## 附：本次审计未做/做不到的事

| 项 | 原因 |
| --- | --- |
| 运行 `r8/run_tests.sh` | 它会 `--emit` 改写 4 个受版本控制的生成物（见 NVWA-AUDIT-122）。改为在 `/tmp/audit_r8` 副本逐个跑 5 个 `test_*.py`，129 项全通过 |
| 跑训练 / 推理 / 构建 | 任务禁止；且缺 ultralytics 环境（`/home/yht/miniconda3/envs/yolo11/bin/python` 不在本机） |
| 核实 `properties.json`（68k）的生成过程 | 生成器 `build_pose_68k.py` 不在仓库，`source_root` 指向仓库外（NVWA-AUDIT-119） |
| 核实 `SYMMETRY_POLICY.md` 的处置结论 | 文件不存在（NVWA-AUDIT-105 / 119） |
| 真机验证 `rms_px ≤ 3.0` / `depth_residual ≤ 50 mm` | 缺可运行的 Azure Kinect 与真实标注；另见 NVWA-AUDIT-116（域外） |
| 真实 Kinect 数据上的全链路验收 | 真实数据只有 996 帧、2 个场景（S01 单红、S03 单塔顶），无关键点标注 |
| `TOP_MIXED_RED_±X/±Y` 能否在真实图像上定出 | 代码里没有生产者，只能在拿到真机数据 + 参考系实测后验证 |
