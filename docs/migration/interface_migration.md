# 旧 ROS 接口 → 新工程 `nvwa_interfaces` 迁移映射

> **摘要**：本文件把 R7 `meic_vision_msgs` 的 **31 个接口定义**（28 `.msg` + 1 `.srv` + 2 `.action`）逐字段列全，
> 并给出新工程 **8 msg + 2 srv + 3 action** 的应含字段设计与旧字段迁移路径。所有旧字段名逐字取自真实文件
> （`文件:行` 已标）。核心结论：**三值真相 / source_level / ttl / observed_at 观测时刻 / 残差导出 confidence /
> reason 码** 六项语义必须原样进新接口；`ServoVelocity`（速度指令）**不得**迁入视觉侧接口（违反 AGENTS.md §4）。

---

## 0. 证据头

| 项 | 值 | 证据 |
|---|---|---|
| 旧接口包 | `/data/workspace/nvwa_vision/src/custom/interfaces/meic_vision_msgs` | `ls -la` |
| R7 HEAD | `7b176a05ff46d915628787916b7c2a8ff8da147c`（分支 `integration/w1`，未提交 196） | `git rev-parse HEAD` |
| 接口文件数 | `msg/` **28** 个、`srv/` **1** 个、`action/` **2** 个，共 **31** | `ls -la msg srv action` |
| 注册清单 | `CMakeLists.txt:19-49` 的 `rosidl_generate_interfaces` 逐行列出这 31 个文件 | `grep -n msg/ srv/ action/ CMakeLists.txt` |
| 包版本 | `2.0.0`（`package.xml:5`） | `read package.xml` |
| 依赖 | `builtin_interfaces` / `std_msgs` / `geometry_msgs` / `action_msgs`（`CMakeLists.txt:10-13,50`） | 同上 |
| 字段枚举方式 | 对每个文件跑 `grep -vn "^\s*$" <f> \| grep -v ":\s*#"`，只保留非空、非纯注释行（常量行保留） | 本地执行，见各表 `行` 列 |
| 新工程接口包 | `/data/workspace/nvwa/nvwa_common/nvwa_interfaces/` **当前为空**（`find … -type f` 无输出） | `find nvwa_common/nvwa_interfaces -type f` |
| 新工程 migration 目录 | `docs/migration/` 审计前为空 | `ls -la docs/migration` |
| 审计时间 | `2026-11-23T18:37:39+08:00` | `date -Iseconds` |

**本次审计的硬边界**：全程只读 R7/R8；新工程侧只写 `docs/migration/rules_v3_migration.md` 与本文件。

**术语约定**：本文件「字段」列格式为 `名字:类型(行号)`；`#` 后为语义。
旧接口中 `uint8` 枚举的编码**逐字保留**（例如 `0=UNKNOWN, 1=RED, 2=BLUE`），下标均标注。

---

## 1. 旧消息清单（31 个接口，逐字段）

### 1.1 核心事实类（Blocks / Towers / WorldState / Events）

#### `msg/Block.msg`（48 行）

| 字段 | 语义 | 新工程对应 |
|---|---|---|
| `header:std_msgs/Header(6)` | 帧头；`stamp` 为该件事实的采集/观测时刻 | `BlockObservation.stamp`（拆为三时间戳，见 §3） |
| `slot_id:string(9)` | 槽位 id（`transfer_01…`），与 `SlotRecord` 的 join 键 | `BlockObservation.site_id` |
| `track_id:string(12)` | 跨帧稳定轨迹 id；与 `slot_id` 分工：前者管身份、后者管位置 | `BlockObservation.track_id`（**必须分开保留**） |
| `kind:uint8(15)` | 品类：`0=UNKNOWN,1=HEAVY_350,2=TOP_200` | `BlockObservation.kind`（枚举原样） |
| `color:uint8(18)` | 颜色：`0=UNKNOWN,1=RED,2=BLUE` | `BlockObservation.team_color` |
| `up_face:uint8(22)` | 朝上面：`0=UNKNOWN,1=PURE_RED,2=PURE_BLUE,3=MIXED` | `BlockObservation.up_face`（**必须保留 MIXED 与 UNKNOWN 的区分**） |
| `source_level:uint8(25)` | 来源等级：`0=L0_ROI_3D,1=L1_2D_DEPTH,2=L2_SINGLE_3D,3=L3_PRIOR` | 统一 `ObservedFact.source_level` |
| `confidence:float32(27)` | 置信度（须由残差导出） | `ObservedFact.confidence` |
| `graspable:bool(28)` | 等级达 L1 且置信度足够 = 可抓 | `BlockObservation.grasp_ready`（**派生量，不入事实主线**） |
| `stack_index:uint8(31)` | 叠放层号：`0=最上层可直抓` | `BlockObservation.stack_index` |
| `pose:geometry_msgs/Pose(34)` | `base_link` 下**当帧相对位姿**（不是 map 坐标） | `BlockObservation.pose` + `frame_id` |
| `top_pose:geometry_msgs/Pose(37)` | 顶面中心（抓取/叠放接触点） | `BlockObservation.top_pose` |
| `dimensions:geometry_msgs/Vector3(39)` | 三边尺寸（由 kind 推导，非实测） | `BlockObservation.dimensions`（须标 `INFERRED`） |
| `flip:FlipPlan(42)` | 翻转方案（嵌套） | `BlockObservation.flip` |
| `image_bbox:int32[4](47)` | 彩色图像素框，仅调试 | **不进正式接口**（归 debug 流） |
| `image_bbox_valid:bool(48)` | 上述是否有效 | 同上 |

#### `msg/BlockArray.msg`（3 行）
`header(2)`、`items:Block[](3)` → `BlockObservationArray`（新工程 15 接口未列 array 容器，需在 `nvwa_interfaces` 内补齐或改用 topic 分帧单条）。

#### `msg/SlotRecord.msg`（22 行）—— **通用槽位状态表，最难迁移**

| 字段 | 语义 | 新工程对应 |
|---|---|---|
| `header(9)` | 帧头 | 各事实 msg 的三时间戳 |
| `group:string(12)` | 槽组：`transfer / tower / pedestal / robot_pose` | **无 1:1 对应**：被拆到 `BlockObservation`(transfer) / `TowerState`(tower) / `BallObservation`(pedestal) / `LocalizationHealth`(robot_pose)。**建议保留 `group` 作为可选判别位**，否则消费者要猜 |
| `slot_id:string(13)` | 槽位 id | 各事实 msg 的 `site_id` |
| `state:string(16)` | **字符串**状态（各组取值不同） | 拆成各 msg 的 **枚举** 字段；`string state` 必须消失（原因见 §4-B） |
| `confidence:float32(18)` | 置信度 | `ObservedFact.confidence` |
| `observed_at_s:float64(19)` | **观测时刻**（不是写入时刻） | `ObservedFact.observed_at_s` |
| `source_level:uint8(20)` | 来源等级 | `ObservedFact.source_level` |
| `ttl_s:float64(21)` | 有效期 | `ObservedFact.ttl_s` |
| `detail:string(22)` | 理由码 / 残差 / 算子名；过期时含 `TTL_EXPIRED(was=…)` | **必须结构化**为 `reason`(枚举) + `evidence`(残差数值) + `expired_was` |

#### `msg/SlotRecordArray.msg`：`header(1)`、`items:SlotRecord[](2)` → 同上。

#### `msg/Tower.msg`（70 行）—— 结构 / 归属 / 对齐三类语义混在一条消息里

| 字段 | 语义 | 新工程对应 |
|---|---|---|
| `header(6)`、`slot_id:string(7)` | 帧头、建塔处 id | `TowerObservation.stamp` / `site_id` |
| `level:string(8)` | `"L1"` / `"L2"` | 改 `enum TOWER_LEVEL`（字符串难校验） |
| `is_public_build_zone:bool(9)` | 3.6.1「公共建塔处」判据 | `TowerObservation.is_public_build_zone` |
| `state:uint8(14)` | `0=UNKNOWN,1=EMPTY,2=FOUNDATION_PLACED,3=STACK_READY,4=COMPLETE,5=WRONG_ORDER,6=OCCUPIED_OR_INVALID,7=LEANING` | `TowerState.structure_state`（**枚举原样，7 档全保留**） |
| `height_m:float32(16)` | **实测总高**（非 Δz 求和） | `TowerObservation.measured_height_m` |
| `top_edge_m:float32(17)` | 顶层水平长边：`0.20`=塔顶在最上 / `0.35`=顶层是 350 件 | `TowerObservation.top_edge_m` |
| `footprint_m:float32(18)` | 水平包络（3.5.1 不得超 500 mm） | `TowerObservation.footprint_m` |
| `verticality_deg:float64(20)` | 塔轴与重力夹角 | `TowerObservation.verticality_deg` |
| `verticality_valid:bool(21)` | 层数<2 时为 false（**测不出 ≠ 很直**） | 改三值 `TruthValue`（§3-A） |
| `top_face:uint8(24)` | 顶层顶面类型，取值同 `Block.up_face` | `TowerObservation.top_face` |
| `scoring_team:uint8(27)` | 得分归属 `0=UNKNOWN,1=RED,2=BLUE`（由 `top_face` 推出） | `TowerState.scoring_team` |
| `layers:string[](29)` | 层符号，如 `["BOX","BOX","TOP"]` | `TowerState.layers`（改枚举数组） |
| `confidence:float32(30)`、`source_level:uint8(31)` | 同前 | `ObservedFact` |
| `structurally_complete:bool(35)` | 三层齐全 + 层序正确，**不含**对齐/垂直度结论 | `TowerState.structurally_complete`（三值） |
| `alignment_verified:bool(39)` | 是否**有有效证据**且据此判合格（false ≠ 不合格，可能是没证据） | `TowerState.alignment` 三值 + 独立 `evidence_valid` |
| `alignment_reason:string(43)` | `VERTICALITY_UNOBSERVABLE / LAYER_OFFSET_EXCEEDED / VERTICALITY_EXCEEDED` | `TowerState.alignment_reason`(枚举) |
| `foundation_team:uint8(47)` | 塔基颜色（**不代表得分**） | `TowerState.foundation_team` |
| `middle_team:uint8(50)` | 中段颜色（不代表得分） | `TowerState.middle_team` |
| `top_face_team:uint8(53)` | 顶面纯色队色（仅纯色时非 UNKNOWN） | `TowerState.top_face_team` |
| `alignment_pair_count:int32(57)` | 应有多少对相邻层（三层 2 对 / 二层 1 对 / 单层 0 对） | `TowerObservation.alignment_pair_count` |
| `alignment_pair_verified:int32(60)` | 证据齐全且合格的层对数 | 同上 `alignment_pair_verified` |
| `alignment_precise:bool(65)` | 结论是否来自**精确层间对齐**而非粗判 | `TowerObservation.alignment_precise` |
| `alignment_requires_edges:bool(70)` | 本轮是否要求棱线证据（区分「换角度重测」与「该纠错」） | `TowerObservation.requires_edge_evidence` |

#### `msg/TowerArray.msg`：`header(2)`、`items:Tower[](3)`。

#### `msg/VisionEvent.msg`（17 行）—— 边沿触发的事件

| 字段 | 语义 | 新工程对应 |
|---|---|---|
| `header(6)` | 帧头 | `TowerEvent.stamp` |
| `code:string(12)` | 事件码 `LAYER_OK / TOWER_OK / TOWER_WRONG_ORDER / SLOT_OCCUPIED / TOP_NEEDS_FLIP / TOP_FACE_MISMATCH / NO_PIECE_IN_TRANSFER / NO_TOP_AVAILABLE / LOW_CONFIDENCE / PREDICTION_MISMATCH / STONE_SEATED` | `TowerEvent.event_type`(**枚举，11 个值必须全保留**) |
| `source_id:string(14)` | 触发事件的槽位/件 | `TowerEvent.source_id` |
| `confidence:float32(15)` | 置信度 | `TowerEvent.confidence` |
| `detail:string(16)` | 判定依据（**含规则条号**） | `TowerEvent.clause` + `TowerEvent.evidence`（条号必须独立成字段，不能埋在字符串里） |
| `stamp_s:float64(17)` | 事件时刻（秒） | 与 `header.stamp` 重复 → 合并为一个 `observed_at_s` |

#### `msg/VisionEventArray.msg`：`header(1)`、`items:VisionEvent[](2)`。

### 1.2 几何与对齐类

#### `msg/FlipPlan.msg`（35 行）

| 字段 | 语义 | 新工程对应 |
|---|---|---|
| `needed:bool(13)` | 是否需翻转；**注意**：`up_face=3` 但看不到纯色侧面时也报 `false`（"需要翻但轴向未知"） | `FlipPlanV2.required` + 必须带 `unknown_reason` |
| `target_color:uint8(18)` | 目标色 `0=UNKNOWN,1=RED,2=BLUE` | `FlipPlanV2.target_color` |
| `axis:geometry_msgs/Vector3(21)` | 旋转轴，单位向量、**水平**（`base_link`） | `FlipPlanV2.axis` |
| `angle_deg:float64(24)` | 旋转角（默认 +90.0） | `FlipPlanV2.angle_deg` |
| `flip_required:bool(28)` | 三值语义追加字段：`true`=必须翻 / `false`=已纯色无需翻 | `FlipPlanV2.required`（取代 `needed`） |
| `flip_plan_valid:bool(32)` | 是否已给出经 Rodrigues 回代验证的轴/角 | `FlipPlanV2.plan_valid` |
| `orientation_observable:bool(35)` | 是否观测到足够判纯色面 3D 朝向的信息 | `FlipPlanV2.orientation_observable` |

#### `msg/TopOrientation.msg`（36 行）：`header(7)`、`slot_id:string(9)`、`up_face:uint8(12)`、`mixed_face_red_direction_3d:geometry_msgs/Vector3(15)`、`red_pure_normal:Vector3(18)`、`blue_pure_normal:Vector3(21)`、`orientation_valid:bool(24)`、`flip_plan_valid:bool(27)`、`flip_axis:Vector3(30)`、`flip_angle_deg:float64(33)`、`confidence:float32(35)`、`reason:string(36)`
→ 语义：从可见混色面的红蓝空间方向推断纯色面法向与翻转方案；`orientation_valid=false` 时**禁止**据此翻转。
→ 新工程：并入 `TowerObservation.top_orientation`（嵌套）或 `BlockObservation.orientation`；**`orientation_valid` 与 `flip_plan_valid` 必须分开保留**（前者「看清了方向」，后者「算出了合法转轴」）。

#### `msg/LayerAlignment.msg`（51 行）

| 字段 | 语义 | 新工程对应 |
|---|---|---|
| `header(8)`、`tower_slot:string(10)` | 帧头、所属建塔处 | `TowerObservation.alignment` |
| `lower_id:string(11)`、`upper_id:string(12)` | 下层/上层 `track_id` | 保留（层间 join 键） |
| `dx_m:float64(14)`、`dy_m:float64(15)` | 上层相对下层横向中心偏移（`base_link`） | `LayerAlignmentV2.dx_m/dy_m` |
| `delta_yaw_rad:float64(16)` | 相对偏航（按正方形 90° 对称归一） | 保留 |
| `tilt_deg:float64(17)` | 层面法向夹角 / 整塔竖直度 | 保留 |
| `support_overlap_ratio:float64(18)` | 上层底面与下层顶面投影重叠面积占比 [0,1] | 保留 |
| `max_extent_m:float64(19)` | 上层底面投影相对塔位中心的最大水平包络（3.5.1） | 保留（**规则判据**） |
| `valid:bool(21)`、`confidence:float32(22)`、`reason:string(23)` | 三值+残差+原因 | 三值化 |
| `edge_pairs:meic_vision_msgs/EdgePairError[](30)` | 逐边误差 | 嵌套保留 |
| `edge_match_count:int32(31)` | 参与配对的可观测棱线对数 | 保留 |
| `edge_max_error_m:float64(32)` | 全部对应棱线最大距离误差 | 保留 |
| `edge_angle_error_deg:float64(33)` | 全部对应棱线最大夹角误差 | 保留 |
| `edge_alignment_valid:bool(38)` | 是否已用边线证据判定（false 时不得理解成"棱线也对齐了"） | **必须保留为独立三值** |
| `edge_evidence_conflict:bool(41)` | 边线证据与中心证据矛盾 → 按 UNKNOWN | **必须保留** |
| `correction_x_m:float64(45)`、`correction_y_m:float64(46)` | 往哪边修（下层系，米） | 保留（动作侧需要方向） |
| `center_uncertainty_m:float64(51)` | 中心偏移 1σ 不确定度（NaN=无法估计）；**判定必须用它** | **必须保留**（否则 9.9 mm±6 mm 会被判合格） |

#### `msg/CuboidObservation.msg`（55 行）
`header(10)`、`track_id:string(12)`、`slot_id:string(13)`、`kind:uint8(16)`、`team_color:uint8(19)`、`pose:geometry_msgs/Pose(22)`、`dimensions:geometry_msgs/Vector3(25)`、`pose_covariance:float64[6](28)`（**不可估计自由度用 NaN，不是 0**）、`visible_edge_count:uint32(31)`、`visible_faces:string[](34)`、`confidence:float32(36)`、`valid:bool(37)`、`reason:string(38)`、`measured_edge_long_m:float64(42)`、`measured_edge_short_m:float64(43)`、`top_visible_ratio:float64(47)`、`center_constraints:int32(51)`、`edges_3d:meic_vision_msgs/CuboidEdge3D[](55)`
→ 新工程：`BlockObservation.geometry`（嵌套 `CuboidGeometry`）。**`dimensions`(先验) 与 `measured_edge_*_m`(实测) 必须继续分开**——两者之差就是可信度证据。

#### `msg/CuboidEdge3D.msg`（21 行）
`start:geometry_msgs/Point(8)`、`end:geometry_msgs/Point(9)`、`length_m:float64(10)`、`observable:bool(12)`、`confidence:float32(13)`、`edge_index:int32(16)`（**0–11 棱线身份，-1=未关联**）、`cuboid_id:string(17)`、`direction_axis:int32(18)`、`side_sign:int32(19)`、`obb_residual_m:float64(20)`、`reason:string(21)`
→ 新工程：`Edge3DV2`（嵌套）。**`edge_index` 是层间对应棱线的唯一身份，不能丢**。

#### `msg/EdgePairError.msg`（14 行）
`lower_edge_index:int32(5)`、`upper_edge_index:int32(6)`、`direction_axis:int32(7)`、`distance_m:float64(9)`、`angle_deg:float64(10)`、`offset_x_m:float64(11)`、`offset_y_m:float64(12)`、`endpoint_gap_m:float64(13)`、`observable:bool(14)`
→ 新工程：`EdgePairErrorV2`（嵌套在 `LayerAlignmentV2.edge_pairs`）。

#### `msg/TowerAffiliation.msg`（21 行）
`header(7)`、`slot_id:string(9)`、`foundation_team:uint8(11)`、`middle_team:uint8(12)`、`top_face_team:uint8(13)`、`scoring_team:uint8(14)`、`is_opponent_base:bool(16)`、`is_opponent_scoring:bool(17)`、`valid:bool(19)`、`confidence:float32(20)`、`reason:string(21)`
→ 新工程：并入 `TowerState.affiliation`。**`is_opponent_base`（塔基是对手色，事实）与 `is_opponent_scoring`（得分归属是对手）必须继续是两个字段**——混用会直接写错战术。

### 1.3 伺服 / 对位类（**边界最危险的一组**）

#### `msg/LogoOffset.msg`（56 行）
`header(7)`、`valid:bool(10)`、`class_name:string(13)`、`corners:geometry_msgs/Point[](19)`（顺序固定：左上→右上→右下→左下）、`center:geometry_msgs/Point(22)`、`width_px:float32(25)`、`height_px:float32(26)`、`score:float32(29)`、`dx_px:float32(33)`、`dy_px:float32(34)`、`yaw_err_rad:float32(39)`、`pitch_err_rad:float32(40)`、`range_m:float32(43)`、`state:uint8(46)` + 常量 `STATE_IDLE=0(47) / STATE_ACQUIRING=1(48) / STATE_TRACKING=2(49) / STATE_ALIGNED=3(50) / STATE_LOST=4(51) / STATE_HORIZONTAL_ONLY=5(56)`
→ 语义：**纯事实，不含控制量**（`LogoOffset.msg:1`）。
→ 新工程：`VisualAlign.action` 的 feedback + `FieldFeature`（logo 作为场地特征）。

#### `msg/ServoVelocity.msg`（39 行）—— **控制量，禁止迁入视觉接口**
`header(6)`、`state:uint8(9)`、`engaged:bool(13)`、`vx_mps:float32(19)`、`vy_mps:float32(20)`、`wz_radps:float32(21)`、`dx_px:float32(24)`、`dy_px:float32(25)`、`yaw_err_rad:float32(26)`、`range_m:float32(27)`、`seq:uint32(30)` + `STATE_*(34-39)`
→ 新工程：**不迁移为事实接口**。AGENTS.md §4「视觉包**不发速度、不发动作**。唯一的 `cmd_vel` 出口是 `nvwa_br/nvwa_br_navigation/velocity_arbiter`」。速度只能由 `velocity_arbiter` 出；视觉侧改发 `VisualAlign.action` **goal（请求）**，由仲裁器决定放行。
→ **必须保留的语义**：`engaged=false` 时速度必须被消费方当作 0，但**速度字段不做清零**（保留最后一帧便于复盘）——这条语义要落成 `VisualAlign` 的 `request_valid` + **禁止**在超时时把速度写成 0 当"事实"。

#### `msg/LogoPoseStatus.msg`（91 行）
`header(15)`（`stamp`=**原始采集时刻**）、`target_id:string(20)`、`age_s:float32(23)`、`fresh:bool(25)`、`measurement_valid:bool(28)`、`reason:string(33)`、`distance_m:float32(38)`、`target_distance_m:float32(39)`、`distance_error_m:float32(41)`、`horizontal_px:float32(45)`、`horizontal_angle_rad:float32(47)`、`usable_keypoints:uint8(50)`、`pnp_inliers:uint8(51)`、`reprojection_error_px:float32(52)`、`coverage:float32(53)`、`planarity:float32(54)`、`pnp_solutions:uint8(56)`、`horizontal_aligned:bool(59)`、`distance_aligned:bool(60)`、`joint_aligned:bool(61)`、`range_loop_active:bool(63)`、`state:uint8(66)` + `STATE_*(67-74)`、`alignment_reason:string(78)`、`x_m/y_m/z_m/yaw_rad:float64(82-85)`、`backend:uint8(89)`、`detector_type:string(91)`
→ 新工程：`VisualAlign.action` feedback + `LocalizationHealth`（`measurement_valid`/`fresh`/`age_s`）。
→ **必须保留**：`horizontal_aligned` / `distance_aligned` / `joint_aligned` **三态分开表达、不合并**（`LogoPoseStatus.msg:58`）；`state=5(HORIZONTAL_ONLY)` ≠ `3(ALIGNED)`；`reprojection_error_px`/`pnp_inliers`/`pnp_solutions` 是 confidence 的残差来源，**不能只发 confidence 不发残差**。

#### `msg/RelativeTargetPose.msg`（58 行）
`header(20)`、`target_id:string(22)`、`x_m/y_m/z_m:float64(31-33)`、`yaw_rad:float64(34)`、`rotation_target:float64[9](45)`、`rotation_valid:bool(46)`、`covariance:float64[3](49)`、`reprojection_error_px:float32(52)`、`valid:bool(56)`、`source_level:uint8(57)`、`reason:string(58)`
→ 新工程：`VisualAlign.action` result + `FieldFeature.pose`。
→ **必须保留**：`frame_id` 与轴语义同源（`RelativeTargetPose.msg:24-30`）；`rotation_valid=false` 时 9 个元素**全 NaN**（禁止发默认单位矩阵）；`valid=true` **不代表**姿态可用（倾角二义时 `valid=true` 而 `rotation_valid=false`）；`source_level` 只是"资格"不是"结论"（`RelativeTargetPose.msg:8-16`）。

### 1.4 五色石类

#### `msg/StoneDetection.msg`（5 行）
`detection_id:int32(1)`、`class_id:uint8(2)`、`confidence:float32(3)`、`bbox_xyxy:float32[4](4)`、`model_id:string(5)`
#### `msg/StoneDetectionArray.msg`（7 行）
`header(1)`、`camera_id:string(2)`、`model_id:string(3)`、`width:uint32(4)`、`height:uint32(5)`、`reason:string(6)`、`items:StoneDetection[<=32](7)`
#### `msg/StoneObservation.msg`（21 行）
`header(1)`、`camera_id:string(2)`、`request_id:string(3)`、`instance_id:string(4)`、`detection_id:int32(5)`、`bbox_xyxy:float32[4](6)`、`center:geometry_msgs/Point(7)`、`camera_center:geometry_msgs/Point(8)`、`center_uv:float32[2](9)`、`projected_radius_px:float32(10)`、`measured_radius_m:float32(11)`、`sphere_rms_m:float32(12)`、`inlier_ratio:float32(13)`、`confidence:float32(14)`、`source_level:uint8(15)`（**带默认值 `3`**）、`geometry_valid:bool(16)`、`pose_valid:bool(17)`、`track_stable:bool(18)`、`grasp_ready:bool(19)`、`geometry_status:string(20)`、`reason:string(21)`
#### `msg/StoneObservationArray.msg`（7 行）
`header(1)`、`rgb_header:std_msgs/Header(2)`（**双 header**：几何时刻与彩色帧时刻分开）、`request_id:string(3)`、`camera_id:string(4)`、`reason:string(5)`、`valid_until:builtin_interfaces/Time(6)`（**显式过期时刻**）、`items:StoneObservation[<=32](7)`
→ 新工程：全部并入 `BallObservation`。
→ **必须保留**：`sphere_rms_m`（球面拟合残差 → confidence 的来源）、`inlier_ratio`、**实测** `measured_radius_m`（对照 V3 207–213 mm 区间，见 `rules_v3_migration.md` C13）、`valid_until`（显式 TTL）、双 header 的**两个时刻分离**。

### 1.5 调试 / 诊断类（**新接口清单里没有对应项，需要显式决策**）

| 文件 | 字段 | 语义 | 新工程对应 |
|---|---|---|---|
| `VisionDiagnostic.msg`(16 行) | `stage:string(6)`、`status:string(9)`（`OK/SKIP/FAIL`）、`reason:string(13)`、`candidate_id:int32(16)` | 单阶段「UNKNOWN 为什么 UNKNOWN」可解释性 | **不建议**进 15 个正式接口；建议保留为 debug topic（若删除 = 失去 UNKNOWN 可解释性，见 §5-R4） |
| `VisionDiagnosticArray.msg`(8 行) | `header(6)`、`request_id:string(7)`、`items[](8)` | 同上数组 | 同上 |
| `ColorCandidateDebug.msg`(81 行) | `candidate_id:int32(6)`、`camera_id:string(7)`、`request_id:string(8)`、`color:uint8(11)`、`bbox:int32[4](14)`、`pixel_count:int32(15)`、`fill_ratio:float64(16)`、`depth_valid_ratio:float64(20)`、`depth_point_count:int32(21)`、`stage:string(25)`、`reason:string(27)`、`segment_status:string(35)`、`instance_count:int32(37)`、`geometry_status:string(39)`、`measured_long_m:float64(41)`、`measured_short_m:float64(42)`、`measured_valid:bool(43)`、`size_evidence:string(45)`、`color_candidate_id:int32(53)`、`instance_id:int32(54)`、`production_candidate_id:int32(55)`、`capture_stamp:float64(56)`、`instance_bbox:int32[4](57)`、`mask_valid:bool(58)`、`instance_mask:uint8[](59)`、`expanded_roi_bbox:int32[4](63)`、`color_mask_pixels:uint64(64)`、`valid_seed_pixels:uint64(65)`、`grown_pixels:uint64(66)`、`stored_points:uint64(67)`、`outside_color_pixels:uint64(68)`、`growth_ratio:float64(69)`、`outside_color_ratio:float64(70)`、`depth_min_m:float64(71)`、`depth_max_m:float64(72)`、`depth_span_m:float64(73)`、`extent_m:float64(74)`、`segment_state:string(75)`、`segment_reason:string(76)`、`instance_inside_roi:bool(77)`、`track_id:string(80)`、`confirmed_kind:uint8(81)` | 单个颜色候选的完整管线证据（三层身份：颜色候选/三维实例/生产候选） | 保留为 debug topic |
| `ColorCandidateDebugArray.msg`(8 行) | `header(6)`、`request_id:string(7)`、`items[](8)` | 同上数组 | 同上 |
| `VisionInputRate.msg`(43 行) | `header(12)`、`rgb_hz:float64(15)`、`depth_hz(16)`、`info_hz(17)`、`points_hz(18)`、`rgb_age_s(21)`、`depth_age_s(22)`、`sync_delta_ms(25)`、`sync_ok:uint32(28)`、`sync_fail:uint32(29)`、`sync_rgb_total:uint64(33)`、`sync_ok_total(34)`、`sync_fail_total(35)`、`sync_timeout_total(36)`、`sync_overflow_total(37)`、`sync_invalid_total(38)`、`sync_pending:uint32(39)`、`summary:string(43)` | 节点侧回调频率（≠相机侧帧率），带不变量 `rgb_total = ok_total + fail_total + pending`(`:32`) | **建议**映射进 `LocalizationHealth.input_rate` 或保留独立 debug topic（这是"相机有画面、视觉没结果"的头号诊断） |

### 1.6 服务与动作

#### `srv/RequestScan.srv`（11 行）
| 段 | 字段 | 语义 |
|---|---|---|
| request | `kind:string(6)` | `TRANSFER / BOX / SLOT / TOP / HOLE / BALL`（`docs/ros_interfaces.md:41` 另列 `TAG`） |
| request | `zone:string(7)` | 目标槽位 id（`transfer_01` / `l1_public_1` / `central_base`）——**必须给已知槽位**，不允许"找最近的物体" |
| request | `timeout_ms:float64(8)` | 请求有效期，超时自动作废（**一次性消费**） |
| response | `accepted:bool(10)`、`message:string(11)` | 是否受理 + 原因 |

→ 新工程 `RequestScan.srv`：**建议直接对应，但需补**：`priority`（AGENTS.md §7 优先级上限）、`request_id`（去重窗口）、`NaN` 拒绝语义（`docs/ros_interfaces.md:48` 记录 `NaN < x` 恒 False 能绕过区间检查）。

#### `action/AlignToTarget.action`（19 行）
goal：`target_id:string(5)`、`target_pose:geometry_msgs/Pose2D(6)`（x前 y左 yaw，`base_link`）、`tolerances:float64[3](7)`（x,y,yaw 米/弧度）、`timeout_s:float64(8)`
result：`status:uint8(12)`（`0=SUCCESS 1=TIMEOUT 2=UNOBSERVABLE 3=COLLISION_RISK 4=TF_UNAVAILABLE 5=PREEMPTED`）、`message:string(13)`
feedback：`error_x_m:float64(16)`、`error_y_m:float64(17)`、`error_yaw_rad:float64(18)`、`phase:uint8(19)`（`0=ROTATE 1=TRANSLATE 2=FINE 3=DONE`）
→ 新工程 `VisualAlign.action`。

#### `action/PlaceLayer.action`（21 行）
goal：`tower_slot:string(7)`、`layer:uint8(8)`（`0=底层 1=中层 2=顶层`）、`target_pose:geometry_msgs/Pose2D(9)`、`tolerances:float64[3](10)`、`timeout_s:float64(11)`
result：`status:uint8(15)`（**与 `AlignToTarget` 同一套 status 编码**，`PlaceLayer.action:4` 明确此设计意图）、`message:string(16)`
feedback：`arm_phase:uint8(20)`（`0=APPROACH 1=DESCEND 2=RELEASE 3=RETREAT 4=DONE`）、`remaining_m:float64(21)`
→ 新工程 `ExecuteOperation.action`。

---

## 2. 新接口设计对照（8 msg + 2 srv + 3 action）

**共同事实外壳（每个 `*Observation` / `TowerState` 都必须内嵌同一套，不得各自发明）**

| 字段 | 类型 | 单位 | 可 UNKNOWN | 来源（旧字段） |
|---|---|---|---|---|
| `observed_at_s` | `builtin_interfaces/Time` | s | 否（无观测就不发） | `SlotRecord.observed_at_s(19)`、`LogoPoseStatus.header.stamp` |
| `received_at_s` | `builtin_interfaces/Time` | s | 否 | 新增（AGENTS.md §3.2 三分离） |
| `processed_at_s` | `builtin_interfaces/Time` | s | 否 | 新增 |
| `source_level` | `uint8`（`0=L0_ROI_3D,1=L1_2D_DEPTH,2=L2_SINGLE_3D,3=L3_PRIOR`） | — | **是**，`UNKNOWN` 用专门值 | `Block.source_level(25)`、`SlotRecord.source_level(20)`、`RelativeTargetPose.source_level(57)` |
| `confidence` | `float32` | 0–1 | 是（`NaN`=无法估计） | `Block.confidence(27)` 等 |
| `ttl_s` | `float64` | s | 是 | `SlotRecord.ttl_s(21)`、`StoneObservationArray.valid_until(6)` |
| `reason` | `uint8` 枚举（**不是 string**） | — | **是**（`REASON_NONE`） | `Tower.alignment_reason(43)`、`LogoPoseStatus.reason(33)`、`SlotRecord.detail(22)` |
| `reason_text` | `string` | — | 是 | 仅人读兜底（禁止机器判据依赖它） |

> 为什么 `reason` 必须枚举：旧接口里 `detail` / `reason` 全是自由字符串（`SlotRecord.detail(22)` 甚至把残差和算子名混在一起），
> 新工程的行为树要按原因码做分支（AGENTS.md §7「四个保护」需要可判定的原因），字符串无法可靠分支。

### 2.1 `BlockObservation`（替代 `Block` + `BlockArray` + `StoneObservation` 的部分）

| 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留项 |
|---|---|---|---|---|
| 共同外壳 | — | — | — | 见上表 |
| `site_id` | `string` | — | 否 | `Block.slot_id(9)` **与** `Block.track_id(12)` 是两件事：`site_id` = 槽位，另设 `track_id` |
| `track_id` | `string` | — | 是（未关联=空） | `Block.track_id(12)` |
| `kind` | `uint8` (`UNKNOWN/HEAVY_350/TOP_200`) | — | **是** | `Block.kind(15)`，编码原样 |
| `team_color` | `uint8` (`UNKNOWN/RED/BLUE`) | — | **是** | `Block.color(18)` |
| `up_face` | `uint8` (`UNKNOWN/PURE_RED/PURE_BLUE/MIXED`) | — | **是** | `Block.up_face(22)`——**MIXED 与 UNKNOWN 绝不可合并**（MIXED 是"看清了但半红半蓝"，UNKNOWN 是"没看清"） |
| `pose` | `geometry_msgs/Pose` | m, rad | 是（`pose_valid=false`） | `Block.pose(34)`；**必须带 `frame_id`**，禁止再出现"标签撒谎"（`RelativeTargetPose.msg:27-28`） |
| `pose_frame` | `string` | — | 否 | 新增（`base_link` / `<cam>_optical_frame` 必须显式，AGENTS.md §5） |
| `top_pose` | `geometry_msgs/Pose` | m, rad | 是 | `Block.top_pose(37)` |
| `dimensions` | `geometry_msgs/Vector3` | m | 是 | `Block.dimensions(39)`；**须标 `INFERRED`**（由 kind 推导，非实测） |
| `size_evidence` | `uint8` (`NONE/PARTIAL/MEASURED/INFERRED`) | — | 是 | `ColorCandidateDebug.size_evidence(45)` 的语义**必须保留**（实测与推断不许混用） |
| `geometry` | `CuboidGeometry`（嵌套） | — | 是 | `CuboidObservation` 整条 + `CuboidEdge3D[]` + `pose_covariance(float64[6], NaN 表不可估)` |
| `flip` | `FlipPlanV2`（嵌套） | — | 是 | `Block.flip(42)` + `FlipPlan.msg` 全 7 字段 + `TopOrientation` 的 `orientation_valid(24)` / `flip_plan_valid(27)` |
| `stack_index` | `uint8` | — | 是 | `Block.stack_index(31)` |
| `grasp_ready` | `bool`（**派生，不入事实主线**） | — | 否 | `Block.graspable(28)`——保留但标 `DERIVED` |

**必须保留不能丢的旧字段**：`kind` / `color` / `up_face` / `source_level` / `confidence` / `stack_index` / `pose` / `top_pose` / `flip.needed|flip_required` / `flip.flip_plan_valid` / `flip.orientation_observable` / `track_id` 与 `slot_id` 的分离 / `CuboidEdge3D.edge_index` / `pose_covariance` 的 `NaN` 语义。

### 2.2 `TowerObservation`（替代 `Tower` 的**观测**部分）

| 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留项 |
|---|---|---|---|---|
| 共同外壳 | — | — | — | 见上 |
| `site_id` | `string` | — | 否 | `Tower.slot_id(7)` |
| `level` | `uint8` (`L1/L2/UNKNOWN`) | — | **是** | `Tower.level(8)`——**字符串改枚举** |
| `is_public_build_zone` | `bool` | — | 否 | `Tower.is_public_build_zone(9)`（3.6.1 判据；来自静态配置而非观测，建议标 `STATIC`) |
| `measured_height_m` | `float32` | m | 是 | `Tower.height_m(16)`（**实测总高，不是 Δz 之和**——这条注释必须随字段迁移） |
| `top_edge_m` | `float32` | m | 是 | `Tower.top_edge_m(17)`（0.20/0.35 两档） |
| `footprint_m` | `float32` | m | 是 | `Tower.footprint_m(18)`（3.5.1） |
| `verticality_deg` | `float64` | ° | 是 | `Tower.verticality_deg(20)` |
| `verticality_truth` | `uint8` (`UNKNOWN/TRUE/FALSE`) | — | **是** | `Tower.verticality_valid(21)` 的语义升级：**「层数<2 测不出」必须是 UNKNOWN 而非 false** |
| `top_face` | `uint8`（同 `BlockObservation.up_face` 枚举） | — | 是 | `Tower.top_face(24)` |
| `layers` | `uint8[]` | — | 是 | `Tower.layers(29)`（字符串数组改枚举） |
| `alignment` | `TowerAlignment`（嵌套） | — | 是 | `Tower.alignment_verified(39)` / `alignment_reason(43)` / `alignment_pair_count(57)` / `alignment_pair_verified(60)` / `alignment_precise(65)` / `alignment_requires_edges(70)` + `LayerAlignment` 全字段 |
| `measured_*` 残差 | `float64` | m | 是 | `LayerAlignment.dx_m/dy_m/delta_yaw_rad/tilt_deg/support_overlap_ratio/max_extent_m/center_uncertainty_m` |

**必须保留不能丢**：`height_m` 的「实测而非求和」语义 / `top_edge_m` 的两档区分 / `verticality_valid` 的三值性 / `alignment_verified` 与 `alignment_precise` 的**两个层次**（粗判 vs 棱线验证）/ `alignment_requires_edges`（区分「换角度重测」与「该纠错」）/ `alignment_pair_count` 与 `alignment_pair_verified` 的**分母/分子**关系。

### 2.3 `TowerState`（替代 `Tower` 的**判定/归属**部分 + `TowerAffiliation`）

| 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留项 |
|---|---|---|---|---|
| 共同外壳（可省 `ttl_s` 之外的观测字段，但**必须保留 `observed_at_s`**——状态判定也来自某次观测） | — | — | — | — |
| `site_id` | `string` | — | 否 | `Tower.slot_id(7)` |
| `structure_state` | `uint8`（8 档：`UNKNOWN/EMPTY/FOUNDATION_PLACED/STACK_READY/COMPLETE/WRONG_ORDER/OCCUPIED_OR_INVALID/LEANING`） | — | **是** | `Tower.state(14)`——**8 个值全保留，一个都不能合并** |
| `structurally_complete` | `uint8` 三值 | — | **是** | `Tower.structurally_complete(35)` |
| `scoring_team` | `uint8` (`UNKNOWN/RED/BLUE`) | — | **是** | `Tower.scoring_team(27)` + `TowerAffiliation.scoring_team(14)`（两处必须同源） |
| `foundation_team` | `uint8` | — | 是 | `Tower.foundation_team(47)` / `TowerAffiliation.foundation_team(11)` |
| `middle_team` | `uint8` | — | 是 | `Tower.middle_team(50)` / `TowerAffiliation.middle_team(12)` |
| `top_face_team` | `uint8` | — | 是 | `Tower.top_face_team(53)` / `TowerAffiliation.top_face_team(13)` |
| `is_opponent_base` | `uint8` 三值 | — | **是** | `TowerAffiliation.is_opponent_base(16)`（事实，非得分） |
| `is_opponent_scoring` | `uint8` 三值 | — | **是** | `TowerAffiliation.is_opponent_scoring(17)`——**不得与 `is_opponent_base` 合并** |
| `affiliation_valid` | `uint8` 三值 | — | **是** | `TowerAffiliation.valid(19)` |

**必须保留不能丢**：`structure_state` 的 8 档 / 四个颜色字段（塔基/中段/顶面/得分）**各自独立** / `is_opponent_base` 与 `is_opponent_scoring` 分离 / `scoring_team` 只能由**已确认合法纯色顶面**决定（`TowerAffiliation.msg:3-5`）。

### 2.4 `TowerEvent`（替代 `VisionEvent` + `VisionEventArray`）

| 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留项 |
|---|---|---|---|---|
| 共同外壳（时间戳 + confidence + reason） | — | — | — | `VisionEvent.confidence(15)` |
| `event_type` | `uint8`（11 值：`LAYER_OK/TOWER_OK/TOWER_WRONG_ORDER/SLOT_OCCUPIED/TOP_NEEDS_FLIP/TOP_FACE_MISMATCH/NO_PIECE_IN_TRANSFER/NO_TOP_AVAILABLE/LOW_CONFIDENCE/PREDICTION_MISMATCH/STONE_SEATED`） | — | **是**（未知码不得静默丢弃，用 `UNKNOWN_EVENT`+`raw_code`） | `VisionEvent.code(12)`——**11 个码全保留** |
| `source_id` | `string` | — | 否 | `VisionEvent.source_id(14)` |
| `clause` | `string` | — | **是** | `VisionEvent.detail(16)` 中「含规则条号」的部分**必须独立成字段**（赛后复盘要按条号检索） |
| `evidence` | `float64[]` | 混合 | 是 | `detail` 中的残差数值部分 |
| `edge_triggered` | `bool` | — | 否 | `VisionEvent.msg:3`「边沿触发，同一状态变化只发一次」——**语义必须保留**，建议同时给 `event_uid` 供去重窗口 |

**必须保留不能丢**：11 个事件码 / **只允许事实码、不允许意图码**（`VisionEvent.msg:4`）——新工程不得把 `PICK/PLACE` 之类塞进事件 / 边沿触发语义。

### 2.5 `FieldFeature`（新概念，无直接旧对应）

用途：承载「场地特征」——logo（对齐靶）、桌沿/夹具边（R8 定案的参考系，见 R8 HEAD 提交说明）、场地结构线。
这些在旧工程里分散在 `LogoOffset` / `RelativeTargetPose` / `LogoPoseStatus` / `Tag`（`RequestScan.kind` 中的 `TAG`）。

| 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 |
|---|---|---|---|---|
| 共同外壳 | — | — | — | — |
| `feature_type` | `uint8` (`LOGO/TABLE_EDGE/JIG_EDGE/FIELD_LINE/UNKNOWN`) | — | **是** | `LogoOffset.class_name(13)` + `RequestScan.kind` 的 `TAG` |
| `feature_id` | `string` | — | 是 | `RelativeTargetPose.target_id(22)` / `LogoPoseStatus.target_id(20)` |
| `pose` / `pose_frame` | `geometry_msgs/Pose` + `string` | m, rad | 是 | `RelativeTargetPose.x_m/y_m/z_m/yaw_rad(31-34)` + `rotation_target(45)` |
| `rotation_valid` | `uint8` 三值 | — | **是** | `RelativeTargetPose.rotation_valid(46)`——**严禁默认单位矩阵** |
| `covariance` | `float64[6]` | m²/rad² | 是（NaN） | `RelativeTargetPose.covariance(49)`（旧为 3 维，新工程应升 6 维） |
| `reprojection_error_px` | `float32` | px | 是 | `RelativeTargetPose.reprojection_error_px(52)` / `LogoPoseStatus.reprojection_error_px(52)` |
| `pnp_inliers` / `pnp_solutions` / `usable_keypoints` / `coverage` / `planarity` | `uint8`/`float32` | 计数 / 无量纲 | 是 | `LogoPoseStatus(50-56)`——**残差证据链必须随 confidence 一起发** |
| `corners` | `geometry_msgs/Point[]` | px | 是 | `LogoOffset.corners(19)`（顺序固定：左上/右上/右下/左下） |

### 2.6 `LocalizationHealth`（替代 `VisionInputRate` + `LogoPoseStatus` 的健康位 + `SlotRecord(group=robot_pose)`）

| 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留项 |
|---|---|---|---|---|
| 共同外壳 | — | — | — | — |
| `localization_ok` | `uint8` 三值 | — | **是** | 新增；`SlotRecord(group="robot_pose")` 的 `state(16)` |
| `age_s` | `float32` | s | **是**（`NaN`=时间基准不可用） | `LogoPoseStatus.age_s(23)` |
| `fresh` | `bool` | — | 否 | `LogoPoseStatus.fresh(25)` |
| `measurement_valid` | `bool` | — | 否 | `LogoPoseStatus.measurement_valid(28)` |
| `input_rate` | `VisionInputRateV2`（嵌套） | Hz / s / 计数 | 是 | `VisionInputRate` 全 18 字段——**必须保留 `rgb_total = ok_total + fail_total + pending` 不变量**（`VisionInputRate.msg:32`） |
| `frame_budget_ok` | `uint8` 三值 | — | **是** | 新增（R7 只有 `rgb_hz` 等原始量，没有"够不够"的判定） |

### 2.7 `BallObservation`（替代 `StoneObservation` + `StoneDetection` + `SlotRecord(group=pedestal)`）

| 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留项 |
|---|---|---|---|---|
| 共同外壳 | — | — | — | — |
| `site_id` | `string` | — | 否 | `SlotRecord.slot_id(13)`（`stone_base` / `central_base`） |
| `detections` | `StoneDetectionV2[]` | — | 是 | `StoneDetection(1-5)` + `StoneDetectionArray(1-7)` |
| `center_m` | `geometry_msgs/Point` | m | 是 | `StoneObservation.center(7)` |
| `camera_center_m` | `geometry_msgs/Point` | m | 是 | `StoneObservation.camera_center(8)` |
| `center_uv` | `float32[2]` | px | 是 | `StoneObservation.center_uv(9)` |
| `measured_radius_m` | `float32` | m | 是 | `StoneObservation.measured_radius_m(11)`——**实测值**，须与 V3 207–213 mm 区间比对（`rules_v3_migration.md` C13/C14） |
| `sphere_rms_m` | `float32` | m | 是 | `StoneObservation.sphere_rms_m(12)`——**confidence 的残差来源** |
| `inlier_ratio` | `float32` | 0–1 | 是 | `StoneObservation.inlier_ratio(13)` |
| `geometry_valid` / `pose_valid` / `track_stable` / `grasp_ready` | `bool` 各自独立 | — | 否 | `StoneObservation(16-19)`——**四个布尔不得合并成一个 `valid`** |
| `geometry_status` | `uint8` 枚举 | — | 是 | `StoneObservation.geometry_status(20)`（字符串→枚举） |
| `seated_in_socket` | `uint8` 三值 | — | **是** | 新增（V3 3.6.9「稳定安放在托座中」的判据；旧工程只在事件码 `STONE_SEATED` 里隐含） |
| `dual_stamp` | `observed_at_s` + `rgb_observed_at_s` | s | 否 | `StoneObservationArray.header(1)` + `rgb_header(2)` 的**双 header 语义必须保留** |
| `valid_until` | `builtin_interfaces/Time` | s | 是 | `StoneObservationArray.valid_until(6)`——**显式过期时刻不丢** |

### 2.8 `OperationStatus`（新概念，替代旧工程的"状态回显"零散做法）

用途：统一的"这次操作进展到哪、为什么停"。

| 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留项 |
|---|---|---|---|---|
| 共同外壳 | — | — | — | — |
| `operation_id` | `string` | — | 否 | 新增（对齐 `ServoVelocity.seq(30)` 的日志对账用途） |
| `phase` | `uint8` | — | 是 | `PlaceLayer.arm_phase(20)` / `AlignToTarget.phase(19)`——**两套 phase 编码必须统一**（旧接口已声明"共用同一套 status 编码"，`PlaceLayer.action:4`） |
| `status` | `uint8`（`SUCCESS/TIMEOUT/UNOBSERVABLE/COLLISION_RISK/TF_UNAVAILABLE/PREEMPTED`） | — | **是** | `AlignToTarget.status(12)` / `PlaceLayer.status(15)`——**6 个码全保留** |
| `remaining_m` | `float64` | m | 是 | `PlaceLayer.remaining_m(21)` |
| `engaged` | `bool` | — | 否 | `ServoVelocity.engaged(13)`——语义：false 时消费方把控制量当 0，但**不覆写字段值** |
| `preempt_state` | `uint8`（AGENTS.md §7 六态状态机） | — | 是 | 新增（旧接口无，属**能力缺口**，见 §5-R5） |

### 2.9 `RequestScan.srv`（新）

| 段 | 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留 |
|---|---|---|---|---|---|
| req | `kind` | `uint8` 枚举（`TRANSFER/BOX/SLOT/TOP/HOLE/BALL/TAG/UNKNOWN`） | — | 是 | `RequestScan.kind(6)`——**字符串改枚举**，`TAG` 保留（R8 已定案不用 AprilTag，但字段位不要删，删除会破坏兼容） |
| req | `zone` | `string` | — | 否 | `RequestScan.zone(7)`——**必须保留"只给已知槽位"的准入规则**（`RequestScan.srv:3-4`） |
| req | `timeout_ms` | `float64` | ms | 否（`NaN/Inf` 必须拒绝） | `RequestScan.timeout_ms(8)` |
| req | `request_id` | `string` | — | 否 | 新增（去重窗口，AGENTS.md §7） |
| req | `priority` | `uint8` | — | 否 | 新增（优先级上限，AGENTS.md §7） |
| resp | `accepted` | `bool` | — | 否 | `RequestScan.accepted(10)` |
| resp | `message` | `string` | — | 是 | `RequestScan.message(11)` |
| resp | `reject_reason` | `uint8` 枚举 | — | 是 | 新增（旧接口只能靠 `message` 字符串） |

### 2.10 `Relocalize.srv`（新，**无旧对应**）

| 段 | 字段 | 类型 | 单位 | 可 UNKNOWN | 说明 |
|---|---|---|---|---|---|
| req | `reason_code` | `uint8` | — | 是 | 触发原因（对齐失败/低置信/TF 断） |
| req | `hint_pose` | `geometry_msgs/PoseWithCovariance` | m, rad | **是**（无先验=全 NaN 协方差） | 无旧对应；**禁止**用全 0 协方差冒充"很准" |
| req | `timeout_s` | `float64` | s | 否 | — |
| resp | `accepted` / `done` / `result_confidence` / `source_level` / `reason` | `bool`/`bool`/`float32`/`uint8`/`uint8` | — | 是 | 结果必须带 `source_level`：只有 `L0_ROI_3D` 才允许用于精放（AGENTS.md §3.4） |

### 2.11 `VisualAlign.action`（替代 `AlignToTarget.action` + `LogoOffset` + `LogoPoseStatus` + `RelativeTargetPose`）

| 段 | 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留 |
|---|---|---|---|---|---|
| goal | `target_id` | `string` | — | 否 | `AlignToTarget.target_id(5)` |
| goal | `target_pose` | `geometry_msgs/Pose2D` | m, rad | 是 | `AlignToTarget.target_pose(6)` |
| goal | `tolerances` | `float64[3]` | m/rad | 否 | `AlignToTarget.tolerances(7)` |
| goal | `timeout_s` | `float64` | s | 否 | `AlignToTarget.timeout_s(8)` |
| result | `status` | `uint8`（6 码） | — | 是 | `AlignToTarget.status(12)` |
| result | `source_level` | `uint8` | — | 是 | `RelativeTargetPose.source_level(57)`——**"资格"不是"结论"** |
| result | `reason` | `uint8` 枚举 | — | 是 | `LogoPoseStatus.alignment_reason(78)` / `RelativeTargetPose.reason(58)` |
| feedback | `error_x_m` / `error_y_m` / `error_yaw_rad` | `float64` | m / rad | 是 | `AlignToTarget(16-18)` |
| feedback | `phase` | `uint8`（`ROTATE/TRANSLATE/FINE/DONE`） | — | 是 | `AlignToTarget.phase(19)` |
| feedback | `horizontal_aligned` / `distance_aligned` / `joint_aligned` | `bool`×3（**分开**） | — | 否 | `LogoPoseStatus(59-61)`——**三态不合并** |
| feedback | `range_loop_active` | `bool` | — | 否 | `LogoPoseStatus.range_loop_active(63)` |
| feedback | `alignment_state` | `uint8`（`IDLE/ACQUIRING/TRACKING/ALIGNED/LOST/HORIZONTAL_ONLY`） | — | 是 | `LogoOffset.state(46)` + `STATE_*` 常量（6 值全保留） |
| feedback | `residuals` | 嵌套（`reprojection_error_px`/`pnp_inliers`/`pnp_solutions`/`coverage`/`planarity`/`usable_keypoints`） | px/计数 | 是 | `LogoPoseStatus(50-56)`——**必须随 confidence 发出** |

**明确不在 `VisualAlign` 里出现的**：`vx_mps` / `vy_mps` / `wz_radps`（原 `ServoVelocity.msg:19-21`）。速度只能由 `velocity_arbiter` 产生（AGENTS.md §4）。

### 2.12 `NavigateRegion.action`（新，**无旧对应**）

| 段 | 字段 | 类型 | 单位 | 可 UNKNOWN | 说明 |
|---|---|---|---|---|---|
| goal | `region_id` | `string`（`transfer_01` / `tower_site_NN` / `central_base`） | — | 否 | 新概念：粗导航到"区域"而非位姿 |
| goal | `level` | `uint8`（`L1/L2/GROUND`） | — | 是 | 需 V3 术语 16（L1↔L2 无阶梯）与 3.2.2 的区域约束 |
| goal | `arrival_tolerance_m` | `float64` | m | 否 | — |
| goal | `timeout_s` | `float64` | s | 否 | — |
| result | `status` / `reason` | `uint8` | — | 是 | 与 `VisualAlign` 共用 6 码 status |
| feedback | `distance_remaining_m` / `eta_s` / `blocked_reason` | `float64`/`float64`/`uint8` | m/s/— | 是 | — |

> **能力缺口**：旧工程**没有**导航动作，粗导航依赖 Nav2 + 上位机。新工程若把 `NavigateRegion` 定义成 action，必须同时明确"谁持有导航权"（AGENTS.md §4 粗导航与精操作分离）。

### 2.13 `ExecuteOperation.action`（替代 `PlaceLayer.action`）

| 段 | 字段 | 类型 | 单位 | 可 UNKNOWN | 迁移来源 / 必须保留 |
|---|---|---|---|---|---|
| goal | `site_id` | `string` | — | 否 | `PlaceLayer.tower_slot(7)` |
| goal | `layer` | `uint8`（`0/1/2`） | — | 是 | `PlaceLayer.layer(8)` |
| goal | `target_pose` | `geometry_msgs/Pose2D` | m, rad | 是 | `PlaceLayer.target_pose(9)` |
| goal | `tolerances` | `float64[3]` | m/rad | 否 | `PlaceLayer.tolerances(10)` |
| goal | `timeout_s` | `float64` | s | 否 | `PlaceLayer.timeout_s(11)` |
| goal | `measurement_ref` | `string`（本次用的观测 id） | — | **否** | 新增：AGENTS.md §4「最后抓取/交接/放置必须用**当前**视觉测量，禁止回放缓存位姿」——用 `measurement_ref` 强制指向当次观测 |
| result | `status` / `message` | `uint8` / `string` | — | 是 | `PlaceLayer.status(15)` / `message(16)` |
| feedback | `arm_phase` | `uint8`（`APPROACH/DESCEND/RELEASE/RETREAT/DONE`） | — | 是 | `PlaceLayer.arm_phase(20)` |
| feedback | `remaining_m` | `float64` | m | 是 | `PlaceLayer.remaining_m(21)` |
| feedback | `preempt_state` | `uint8` | — | 是 | 新增（六态抢占状态机） |

---

## 3. 必须保留的旧语义（逐条 → 落到新接口哪一字段）

### A. 三值真相（`TruthValue`）

| 旧语义出处 | 内容 | 新接口落点 |
|---|---|---|
| `SlotRecord.msg:7`「UNKNOWN ≠ FALSE：前者是"没看清"，后者是"看清了但不合格"」 | UNKNOWN 是一等输出 | 每条事实的 `truth:uint8 (UNKNOWN/TRUE/FALSE)`；**禁止** `bool` 承载三值 |
| `Tower.verticality_valid(21)` 注释「层数<2 时为 false（测不出 ≠ 很直）」 | "测不出"必须是 UNKNOWN | `TowerObservation.verticality_truth` |
| `Tower.alignment_verified(39)` 注释「false=无有效证据或超限」 | 两种失败必须能分开 | `TowerObservation.alignment_truth` + `alignment.reason` |
| `LayerAlignment.edge_alignment_valid(38)` 注释「false 表示"边线看不出来"……消费方**不得**把它理解成"棱线也对齐了"」 | 证据缺失 ≠ 合格 | `TowerAlignment.edge_truth` 三值 |
| `FlipPlan.needed(13)` 注释「`up_face=3` 但本帧看不到纯色侧面时也报 `false`」 | 旧实现把"未知"塞进 `false`（**已知缺陷**） | `FlipPlanV2.required:uint8` 三值 + `plan_valid` 分离 |
| `Block.up_face` 的 `0=UNKNOWN` 与 `3=MIXED` | 混色是"看清了"的结果 | 枚举保留 4 值，**绝不合并** |
| `AGENTS.md §3.1`：`to_bool(TruthValue)` 已 `= delete` | 编译期禁止降级 | 新接口 `TruthValue` 字段只出现在 `nvwa_facts` 纯库；ROS 层做显式 `switch` 适配，不得 `bool(v)` |

### B. `source_level`

| 旧语义出处 | 内容 | 新接口落点 |
|---|---|---|
| `Block.source_level(25)`：`0=L0_ROI_3D（允许精放）,1=L1_2D_DEPTH（粗抓）,2=L2_SINGLE_3D,3=L3_PRIOR（只够走近）` | 4 档 | 共同外壳 `source_level:uint8`，**4 档编码原样** |
| `SlotRecord.msg:5`：TTL 到期 `source_level` **降到 `L3_PRIOR`** | 过期要降级 | TTL 处理逻辑必须**同时**改 `source_level`+`confidence`（不新建字段） |
| `RelativeTargetPose.msg:8-16`：`source_level` 只是"资格"，**不**等于"允许精放"；真正授权需 `allows_precise_placement()` + 误差预算 + TTL + 坐标系门控 | 二级门控 | `VisualAlign.result.source_level` + 独立 `grasp_eligible:bool`（派生，且必须在 `nvwa_facts/contracts` 里算） |
| `AGENTS.md §3.4`：只有 `L0_ROI_3D` 允许用于精放/抓取 | 硬约束 | 测试断言：`source_level != L0_ROI_3D` 时 `ExecuteOperation.goal` 校验必须拒绝 |

### C. `ttl`

| 旧语义出处 | 内容 | 新接口落点 |
|---|---|---|
| `SlotRecord.ttl_s(21)` | 每条记录带 TTL | 共同外壳 `ttl_s:float64` |
| `SlotRecord.msg:5`：TTL 到期 → `state` 变 UNKNOWN、`confidence` 归零、`source_level` 降到 L3 | 三件事同时做 | TTL 过期处理函数一个出口，禁止各处自行实现 |
| `SlotRecord.detail(22)`：过期时含 `TTL_EXPIRED(was=…)` | 过期要保留原值 | `reason=TTL_EXPIRED` + `expired_was:uint8`（原状态必须保留，不能只写"过期了"） |
| `StoneObservationArray.valid_until(6)` | 显式绝对过期时刻 | `BallObservation.valid_until` |
| `AGENTS.md §3.5`：过期是常态；过期后**同时**降 `source_level` 与 `confidence`，并**保留原始观测时刻** | 不覆写 `observed_at_s` | `observed_at_s` 只写一次、永不改写；过期只改 `truth/source_level/confidence/reason` |

### D. `stamp`（观测时刻 vs 处理时刻）

| 旧语义出处 | 内容 | 新接口落点 |
|---|---|---|
| `SlotRecord.observed_at_s(19)` 注释「**观测时刻（不是写入时刻）**」 | 明确区分 | 共同外壳 `observed_at_s` |
| `LogoPoseStatus.msg:17`：`header.stamp` = **原始采集时刻**（不是处理时刻、不是发布时间） | 同上 | `observed_at_s` = 采集；`received_at_s` = 回调；`processed_at_s` = 算完 |
| `ColorCandidateDebugArray.msg:3-4`：`header.stamp` 是**采集时刻**；GUI 必须按 stamp 与当前图像配对，失配显示 `STALE_OVERLAY` | 消费方按观测时刻配对 | 每个 `*Observation` 必须能被 `observed_at_s` 唯一配对到图像 |
| `StoneObservationArray` 的**双 header**（`header(1)` + `rgb_header(2)`） | 几何时刻与彩色帧时刻**可能不同** | `BallObservation.observed_at_s` + `rgb_observed_at_s`（两个都必须留） |
| `VisionInputRate.rgb_age_s(21)/depth_age_s(22)` 与 `sync_delta_ms(25)` | 龄期必须可观测 | `LocalizationHealth.age_s` + `input_rate.sync_delta_ms` |
| `AGENTS.md §3.2`：禁止用处理时刻冒充观测时刻；追踪器禁止输出冻结时间戳 | 硬约束 | 测试断言：`processed_at_s >= observed_at_s` 且追踪输出中同一 `track_id` 的 `observed_at_s` 必须随帧推进（非冻结） |

### E. `confidence` 由残差导出

| 旧语义出处 | 内容 | 新接口落点 |
|---|---|---|
| `CuboidEdge3D.confidence(13)` 注释「0–1，由两侧平面拟合残差归一」 | 残差 → 置信度 | `confidence` + **同帧残差字段**（`obb_residual_m`）必须同发 |
| `LayerAlignment.center_uncertainty_m(51)`「1σ 合成不确定度；**判定必须用它**：点估计 9.9 mm 且 σ=6 mm 时不能宣布合格」 | 必须发不确定度 | `TowerAlignment.center_uncertainty_m` + 判定函数签名强制带 σ |
| `LogoPoseStatus.reprojection_error_px(52)` / `pnp_inliers(51)` / `pnp_solutions(56)` | PnP 残差证据链 | `VisualAlign.feedback.residuals` |
| `StoneObservation.sphere_rms_m(12)` / `inlier_ratio(13)` | 球拟合残差 | `BallObservation.sphere_rms_m` / `inlier_ratio` |
| `CuboidObservation.measured_edge_*(42-43)` vs `dimensions(25)` | 实测与先验分离，差值即证据 | `BlockObservation.geometry` 内两者都保留 |
| `AGENTS.md §3.3`：`conf = exp(-(r/r0)^2)`，禁止手写 `confidence = 0.8` | 硬约束 | 新接口**只发** `confidence` 与 `r`/`r0`；`r0` 必须来自标定配置而非代码常量 |

### F. `reason` 码

| 旧语义出处 | 内容 | 新接口落点 |
|---|---|---|
| `Tower.alignment_reason(43)`：`VERTICALITY_UNOBSERVABLE / LAYER_OFFSET_EXCEEDED / VERTICALITY_EXCEEDED` | 3 个可判定原因 | `TowerObservation.alignment.reason`(枚举)，**3 值全保留 + 增 UNKNOWN_REASON** |
| `LogoPoseStatus.reason(33)`：`INSUFFICIENT_POINTS / DEGENERATE_COLLINEAR / LOW_COVERAGE / RANSAC_INLIERS_LOW / REPROJECTION_EXCEEDED / DEPTH_NEGATIVE / PLANAR_AMBIGUOUS / JUMP_EXCEEDED / INVALID_INTRINSICS / POSE_MODEL_MISMATCH / DETECTOR_MISMATCH / NO_POSE_DETECTION` | **12 个原因码** | `VisualAlign.reason`(枚举)——**12 个一个都不能丢** |
| `LogoPoseStatus.alignment_reason(78)`：`ALIGNED / DISTANCE_UNKNOWN / DISTANCE_OFFSET / RANGE_LOOP_DISABLED / METRIC_NOT_READY / TRACKING / NO_MEASUREMENT` | **7 个闭环原因** | `VisualAlign.feedback.alignment_reason`(枚举) |
| `VisionDiagnostic.reason(13)`：`NO_IMAGE / NO_COLOR_COMPONENT / NO_ROI_DEPTH / NO_TF / GEOMETRY_UNOBSERVABLE / SEMANTIC_REJECTED / ...` | 管线阶段原因 | 保留在 debug 流（若删除见 §5-R4） |
| `ColorCandidateDebug.geometry_status(39)`：`OK / SINGLE_FACE_ONLY / NO_PLANE / DEGENERATE / INSUFFICIENT_DEPTH` | 几何证据状态 | `BlockObservation.geometry.status`(枚举) |
| `ColorCandidateDebug.segment_status(35)`：`OK / MULTIPLE_DEPTH_LAYERS / DEPTH_DISCONTINUITY / NO_SEED / NO_INSTANCE` | 分割状态 | `BlockObservation.geometry.segment_status` |
| `Tower.alignment_requires_edges(70)`: `EDGE_EVIDENCE_MISSING`（换角度重测）vs `EDGE_DISTANCE_EXCEEDED`（该纠错） | 同 | 原因码**必须能区分"该重测"与"该纠错"** |
| `RelativeTargetPose.reason(58)`「空串=有效且无保留；否则必为具体原因码」 | 空串不是合法原因码 | 新接口用枚举 `REASON_NONE`，**禁止**用空字符串表示"无原因" |

---

## 4. 禁止的迁移方式

| 编号 | 禁止做法 | 为什么（证据） | 正确做法 |
|---|---|---|---|
| **F1** | 把旧字段扁平化、**丢掉 `reason`**（只留 `valid:bool`） | 旧接口的 `reason` 承载"该重测"vs"该纠错"的区分（`Tower.msg:41-43`、`LogoPoseStatus.msg:33`、`Alignment.reason`）；丢掉后行为树只能笼统"失败重试"，违反 AGENTS.md §7 的修复冷却与滞回设计 | `reason` 独立成**枚举字段**，且每个 `*_EXCEEDED` 与 `*_UNOBSERVABLE` 必须能区分 |
| **F2** | 把 `UNKNOWN` 编码成 `0`／`false`／`0.0` | `SlotRecord.msg:7` 明确「UNKNOWN ≠ FALSE」；`Tower.msg:21` 注释指出"测不出 ≠ 很直"；未知量用 `NaN` 而非 0 是旧工程既有纪律（`CuboidObservation.msg:8`「无法估计的自由度用 NaN（不是 0，0 = 假装很准）」） | 三值枚举 + 数值型用 `NaN`；`to_bool` 保持 `= delete` |
| **F3** | 把观测时刻换成处理时刻（或发 `now()`） | `SlotRecord.observed_at_s` 注释、`LogoPoseStatus.msg:17`、`AGENTS.md §3.2` 均明确禁止；`ColorCandidateDebugArray.msg:3-4` 说明失配会导致 GUI 拿旧候选贴新图（`STALE_OVERLAY`） | 三时间戳分离；`observed_at_s` 只写一次、不可覆写 |
| **F4** | 把 `ServoVelocity`（`vx_mps/vy_mps/wz_radps`）整体搬进视觉接口 | `AGENTS.md §4`「视觉包**不发速度、不发动作**。唯一的 `cmd_vel` 出口是 `velocity_arbiter`」；`AlignToTarget.action:2` 已声明「视觉节点**不直接**发底盘速度」 | 视觉只发 `VisualAlign` 请求；速度由 `velocity_arbiter` 出 |
| **F5** | 把 `bool` 合并掉多个独立布尔（如把 `geometry_valid`/`pose_valid`/`track_stable`/`grasp_ready` 合成一个 `valid`；把 `horizontal_aligned`/`distance_aligned`/`joint_aligned` 合成 `aligned`） | `StoneObservation.msg:16-19` 四者语义不同；`LogoPoseStatus.msg:58`「闭环状态：分开表达，不合并」；`RelativeTargetPose.msg:54-56`「valid=true 不代表姿态可用」 | 逐字段保留，消费者自行组合 |
| **F6** | 把 `alignment_verified=false` 当成"不合格" | `Tower.msg:37-39`：`false` = 无有效证据**或**超限，是两件不同的事 | 三值 + 原因码；"无证据"必须可触发"换角度重测" |
| **F7** | 只发 `confidence` 不发残差（`reprojection_error_px` / `sphere_rms_m` / `obb_residual_m` / `center_uncertainty_m` / `pnp_inliers`） | AGENTS.md §3.3 要求 `conf = exp(-(r/r0)^2)`；没有残差就无法复算，赛后无法判"这个 0.8 是怎么来的"；`LayerAlignment.msg:49-51` 明确"判定必须用不确定度" | 残差与 confidence 同帧同消息发出 |
| **F8** | 把"塔基是对手色"与"得分归属是对手"共用一个字段 | `TowerAffiliation.msg:16-17` 是两个独立事实；`TowerAffiliation.msg:3-5`「`scoring_team` 必须由已确认的合法顶面决定，不能用塔基颜色代替」；V3 3.5.8 允许翻转夺取 | 两字段保留，且 `scoring_team` 只能由纯色顶面推出 |
| **F9** | 用空字符串表示"无原因"／用自由文本承载判定 | `RelativeTargetPose.reason(58)`「空串=有效」在旧工程是例外而非常态，跨包消费极易把空串与"忘了填"混淆；`SlotRecord.detail(22)` 把原因码、残差、算子名混在一个字符串里，机器无法分支 | 枚举 `REASON_NONE` + 独立 `evidence` 数值字段 |
| **F10** | 丢掉 `slot_id` 与 `track_id` 的双身份（只留一个） | `Block.msg:11-12`「跨帧稳定轨迹 id（track_id）。与 slot_id 分开保存：**前者管身份，后者管位置**」；`CuboidEdge3D` 靠 `edge_index`+`cuboid_id` 才可做层间对应 | 两个字段都保留；`edge_index` 的 0–11 身份不丢 |
| **F11** | 丢掉 `pose_covariance` / `covariance` 的 `NaN` 语义（改成默认 0 或默认单位矩阵） | `CuboidObservation.msg:8`（NaN≠0）；`RelativeTargetPose.msg:42-44`「改造前这里是默认单位矩阵……默认值不是测量值，不许冒充」 | 不可估时发 `NaN`；配 `rotation_valid` 等显式有效性位 |
| **F12** | 把 `frame_id` 与坐标轴语义拆开（填了 `base_link` 却塞光轴系数值） | `RelativeTargetPose.msg:24-30` 记录了 R7 踩过的坑（"右"被当"前"、"下"被当"左"）；`AGENTS.md §5` 禁止把 `<cam>_optical_frame` 当车体帧 | 每个位姿字段强制带 `pose_frame`，且 `frame_id` 与实际轴语义同源；不声明安装标定时只允许发光学系 |
| **F13** | 丢失事件的"边沿触发 + 只允许事实码"语义 | `VisionEvent.msg:3-4`：边沿触发（同状态变化只发一次）；事件码**只允许事实**，不允许 `PICK/PLACE` 之类意图 | 保留边沿触发 + `event_uid` 去重窗口；事件码枚举不得混入意图 |
| **F14** | 把 `TTL_EXPIRED(was=…)` 简化为只发 `state=UNKNOWN` | `SlotRecord.detail(22)` 要求保留原值；AGENTS.md §3.5「过期后同时降 source_level 与 confidence，并**保留原始观测时刻**」 | `reason=TTL_EXPIRED` + `expired_was` + `observed_at_s` 不变 |
| **F15** | 把 `RequestScan` 的 `zone` 放宽成"任意字符串/可省略" | `RequestScan.srv:3-4`：必须给已知槽位，否则 2D 连通域无法关联到世界状态表；`docs/ros_interfaces.md:42-48` 记录了 zone 白名单与 `NaN` 拒绝的理由 | `zone` 白名单校验 + `NaN/Inf` 直接拒绝 |
| **F16** | 删除 debug 流（`VisionDiagnostic` / `ColorCandidateDebug` / `VisionInputRate`）后声称"UNKNOWN 可解释" | `VisionDiagnostic.msg:3`「让"UNKNOWN 为什么 UNKNOWN"可解释」；`VisionInputRate.msg:4-8`「`ros2 topic hz` 不能证明视觉节点自己收到了多少帧」 | 若不进 15 个正式接口，必须**显式保留为 debug topic** 并在 `docs/interfaces/` 记录（见 §5-R4） |

---

## 5. 未核实项与已知缺口

| ID | 事项 | 现状证据 | 缺什么 |
|---|---|---|---|
| **R1** | 新工程 15 个接口的**最终字段集**尚未定稿 | `nvwa_common/nvwa_interfaces/` 为空（`find` 无输出）；`docs/interfaces/` 为空目录（`find docs -type f` 返回 0） | 本文件 §2 是**建议**而非既有契约；需在新工程写完 `.msg` 后回填「实际字段 → 旧字段」对照，否则本表格会漂 |
| **R2** | `BlockObservation` / `TowerObservation` / `TowerEvent` 是否需要 `*Array` 容器 | 旧接口有 5 个 `*Array`（`BlockArray`/`TowerArray`/`SlotRecordArray`/`VisionEventArray`/`StoneObservationArray`/`ColorCandidateDebugArray`/`VisionDiagnosticArray`/`StoneDetectionArray`，实为 8 个） | 新接口清单只有 8 个单条 msg，**没有 array 容器**。需决定：①每帧发多条单条消息；②在 `nvwa_interfaces` 内补 array。**未决 = 未核实** |
| **R3** | `SlotRecord`（通用槽位表）的迁移**没有一一对应的新消息** | `SlotRecord.msg:11` 的 `group` 有 4 组（`transfer/tower/pedestal/robot_pose`） | 需明确"槽位表"这个概念在新工程是否还存在。若消失，则"启动时全部预注册为 UNKNOWN、状态空间可穷举"（`SlotRecord.msg:4`）这一**可穷举性保证**会一并丢失 —— 这是新架构最大的语义风险，`NOT_VERIFIED` |
| **R4** | 4 个 debug 接口（`VisionDiagnostic`、`ColorCandidateDebug`、`VisionInputRate`、`ColorCandidateDebugArray`/`VisionDiagnosticArray`）在新工程的归属 | 15 个正式接口里没有它们 | 需决定是否保留 debug topic。删除将失去：①UNKNOWN 可解释性；②"相机有画面但视觉没结果"的首因诊断（`VisionInputRate.msg:4-8`）。**建议保留但降级为非正式接口**，需人工确认 |
| **R5** | 抢占状态机（`RUNNING → PREEMPT_REQUESTED → CANCELLING → INTERRUPTED → RESUMING → RUNNING`）在旧接口中**完全不存在** | 旧 31 个接口中无任何 preempt/state-machine 字段；`AlignToTarget.status=5(PREEMPTED)` 只是终态码 | AGENTS.md §7 要求的状态机是**新增能力**，无旧字段可迁。`OperationStatus.preempt_state` 是设计建议，不是迁移 |
| **R6** | `NavigateRegion` 无旧对应 | 旧工程粗导航依赖 Nav2 + 上位机（`docs/ros_interfaces.md` 输入表只有相机/odom/request） | 需确认新工程导航权归属（action 的 server 是 `nvwa_br_navigation` 还是 Nav2 桥）；未确认前该 action 的 goal/result 字段属**设计草案** |
| **R7** | 旧接口的 **topic 名 ↔ 消息** 映射未在本次逐条核实 | 我只核实了 `docs/ros_interfaces.md` 中的部分 topic（如 `/nuwa/vision/blocks`、`/nuwa/vision/towers`、`/nuwa/vision/events`、`/nuwa/vision/world_state`、`/nuwa/vision/logo_offset`、`/nuwa/vision/request_scan`） | 未逐条把 31 个接口全部映射到 topic（`docs/ros_interfaces.md` 只覆盖了一部分；其余在代码里 `create_publisher` 处）。若需要 topic 级映射，需另做一次 grep 全仓 `create_publisher`/`create_subscription` |
| **R8** | `StoneObservation.msg:15` 的 `uint8 source_level 3` **带默认值 `3`**（L3_PRIOR） | 逐字可见 | ROS 2 消息字段默认值语义需确认（`3` 是默认值还是常量声明）。若真是默认值，则「未赋值 = L3_PRIOR」是隐式约定，迁移时**必须显式化**，否则新工程可能默认成 `0=L0_ROI_3D` —— 这会把"只够走近"升格成"允许精放"，是**安全性缺陷**。标 `NOT_VERIFIED`（需查 ROS 2 接口默认值支持） |
| **R9** | `LogoOffset`/`ServoVelocity`/`LogoPoseStatus` 的 `state` 语义**收紧**（`state>=3` 判完成的消费方必须改 `state==3`） | `LogoOffset.msg:52-55`、`ServoVelocity.msg:32-33`、`LogoPoseStatus.msg:8-11` 三处都写了这条迁移警告 | 这是**旧接口内部的破坏性变更**，新工程若沿用 `state` 数值语义，必须同时保留 `HORIZONTAL_ONLY=5` 这个值，否则"水平对准但距离未知"会被误读成"完成" |
| **R10** | `RequestScan.kind` 的合法值集合在旧工程**三处不一致** | `RequestScan.srv:6` 注释列 `TRANSFER/BOX/SLOT/TOP/HOLE/BALL`（6 值）；`docs/ros_interfaces.md:41` 列 `TRANSFER,BOX,SLOT,TOP,HOLE,BALL,TAG`（7 值） | 需确认 `TAG` 是否仍有效（R8 HEAD 已定案「不用 AprilTag」，见 R8 提交说明）。新接口建议保留 `TAG` 枚举位但标注 `DEPRECATED`，避免编号错位 |
