# 配准证据接口契约（A-05 解除阻塞）

> **状态**：契约已定，**实现方未定**。A 线只能做外围代理指标，真正的
> 配准质量在配准器内部——外围拿不到，改上游又违反项目规则。

## 一、为什么需要这份契约

A-05 的问题不是"代码写错了"，而是**判据不可能从外部算对**。

现在的判据是：

> `map->odom` 连续 40 帧恰好等于单位变换 ⇒ 判为"没有全局修正"。

这是**代理指标**，它有两种误判：

| 情况 | 代理指标的判断 | 实际 |
|---|---|---|
| 机器人恰好停在初始位姿，GICP 成功 | 单位阵 → "没配准" | **配准成功了** |
| GICP 从未运行，只把 `init_pose` 原样发出 | 单位阵 → "没配准" | 判断正确 |

两种情况观测到的 `map->odom` **完全一样**。除非配准器告诉我们"这次配准的
inlier 有多少、协方差多大、H 矩阵退化到什么程度"，否则**没有任何外部信号**
能把它们分开。

这三样东西只在配准器内部。而按 `AGENTS.md`：

> Upstream pb2025_sentry_nav is the reference implementation: if it works, use it as-is.
> Do NOT edit vendored upstream package sources.

所以 A 线的正确做法不是继续加代理指标，而是**把需要的东西定成契约**，
交给负责集成的一方（C 线）去推动。

## 二、需要上游发布什么

建议新增话题 `/br/localization/registration_evidence`，消息类型
`nvwa_interfaces/msg/RegistrationEvidence`：

```
# 配准证据：一次配准尝试的结果。**不是**位姿，位姿仍然走 TF。
std_msgs/Header header

# ---- 结果 ----
bool   converged              # 优化是否收敛（迭代是否正常退出）
uint16 iterations             # 实际迭代次数
float32 fitness_score         # 配准残差（越小越好；量纲由配准器定义，需注明）
float32 processing_time_ms    # 本次配准耗时

# ---- 有效性 ----
uint32 correspondences        # 找到的对应点对数量
uint32 inliers                # 通过距离阈值的对应点对数量
float32 inlier_ratio          # inliers / correspondences
uint32 source_points          # 参与配准的源点云点数
uint32 target_points          # 参与配准的目标（先验）点数

# ---- 退化程度 ----
# 位姿协方差（6x6，行优先，米/弧度²）。退化方向上数值会明显变大。
float64[36] pose_covariance

# ---- 先验图身份 ----
string prior_map_id           # 先验点云的版本/文件校验和
```

### 为什么每个字段都要

| 字段 | 没有它会怎样 |
|---|---|
| `converged` | 无法区分"收敛到正确解"和"迭代用完被迫退出" |
| `inliers` / `inlier_ratio` | 重叠区太小时配准会"成功"地给出错误位姿 |
| `correspondences` | 对应点太少（稀疏/遮挡）时结果不可信 |
| `pose_covariance` | 走廊/空旷场地存在退化方向，位姿在退化方向上完全是猜的 |
| `fitness_score` | 无法判断"收敛"是收敛到了真解还是局部极小 |
| `processing_time_ms` | A-06 的配准耗时只能靠 TF 周期间接推，不准确 |
| `prior_map_id` | 无法确认用的先验图和场地版本一致（用错图 = 定位到错误位置） |

## 三、拿到之后怎么用（本侧的验收规则）

一旦有了上面的证据，A 线会在 `nvwa_localization_health` 聚合器里加一层
**证据门**，规则草案：

| 条件 | 健康状态 | reason |
|---|---|---|
| `!converged` 连续 3 次 | LOST | `REGISTRATION_NOT_CONVERGED` |
| `inlier_ratio < 0.3` | DEGRADED | `LOW_INLIER_RATIO` |
| `correspondences < 100` | DEGRADED | `TOO_FEW_CORRESPONDENCES` |
| `pose_covariance` 任一位移方向方差 > 0.01 m² | DEGRADED | `POSITION_DEGENERATE` |
| 偏航方差 > 0.003 rad² | DEGRADED | `YAW_DEGENERATE` |
| `prior_map_id` 与场地版本不符 | UNINITIALIZED | `PRIOR_MAP_MISMATCH` |
| 上述全部通过 | GLOBAL_TRACKING | `OK` |

这些阈值是**起点**，必须用真实场地数据标定——现在写死数字只是为了让
"证据缺失时不能声明成功"这条规则先成立。

## 四、在那之前：我们有什么、没有什么

### 已有的代理指标（`nvwa_localization_watchdog`）

| 指标 | 能发现 | **不能**发现 |
|---|---|---|
| `identity_frames`（精确单位阵） | 配准器只回放 `init_pose` | 恰好在初始位姿的真配准 |
| `consecutive_bad`（连续突跳） | 配准在锁错误解 | 平滑的持续漂移 |
| `static_drift_m`（静止漂移） | 车没动但修正量在涨 | 运动中同向漂移 |
| `mean_period_s`（更新周期） | 配准变慢（A-06 症状） | 配准变快但算错 |
| `tf_age_s`（陈旧） | 完全停发 | 发得很勤但都是错的 |

### 明确做不到的

- **无法证明定位精度**：没有真值（`ground truth`）就没有误差，只有
  "和上一帧一致"；
- **无法证明先验图正确**：用错先验图会得到自洽但错误的位姿；
- **无法区分"定位好"和"定位错得很稳定"**。

`docs/acceptance/acceptance_matrix.md` 里 A12 的定位精度项必须保持
**UNKNOWN**，直到有真实场地 + 真值数据。

## 五、责任划分

| 事项 | 负责 |
|---|---|
| 定义契约（本文档） | A 线 ✅ |
| 实现上游发布（改 vendored 源码 / 提 PR / 打补丁文件） | **C 线**（需明确授权） |
| 消费证据并做健康门 | A 线（拿到消息类型后） |
| 阈值标定 | A 线 + 现场数据 |
| 先验图版本管理 | C 线 |

## 六、如果没有配准证据（当前状态）

如果 C 线决定**不**修改上游配准器，不引入真实配准证据接口，那么：

**配准是否成功在系统层面不可判定。**

现有 Watchdog 只能通过 TF 更新、时间戳、修正量突变和静止漂移等外围指标发现部分异常。

这些指标只能证明：

- 没有发现明显的 TF 停发。
- 没有发现超过阈值的位姿突跳。
- 没有发现已观测到的静止漂移。
- TF 更新周期没有超过当前诊断阈值。

这些指标不能证明：

- GICP 确实执行并成功收敛。
- 当前配准结果具有足够的有效对应点。
- 当前位姿不存在退化方向。
- 使用的是正确版本的场地先验地图。
- 当前全局位姿符合真实场地坐标。

因此，在没有真实 RegistrationEvidence 的情况下：

1. 不得仅凭 map->odom 持续更新声明 GLOBAL_TRACKING。
2. 不得仅凭 map->odom 为单位阵认定配准失败。
3. 不得将没有发现异常等价为定位可信。
4. 健康状态最多只能表达为未发现外围异常，但配准可信度仍为 UNKNOWN。
5. 不得允许依赖 GLOBAL_TRACKING 认证的高风险任务仅凭外围代理指标放行。
6. A12 真实定位精度必须保持 UNKNOWN，直到获得真实场地真值数据。

该限制属于系统能力边界，不得通过修改阈值、增加代理指标或调整状态名称绕过。

**代码落点**：`RegistrationEvidenceGate`（见第七节）。
未接入配准证据时，监视器天花板是 `DEGRADED` + `REGISTRATION_EVIDENCE_MISSING`，
`GLOBAL_TRACKING` **不可达**。

同一段结论已原样写入 `docs/acceptance/acceptance_matrix.md` 第 I 节。

## 七、A53-01 落地情况（本轮实现）

本节替换了此前"等消息类型到了再消费"的等待状态。

### 消息已落地

`nvwa_interfaces/msg/RegistrationEvidence.msg` —— 字段与第二节一致。
**这是新增消息文件，不改动任何既有消息**，因此不会影响 B/C 线的现有接口。

### 消费侧已实现

`nvwa_localization_watchdog`：

| 文件 | 作用 |
|---|---|
| `include/.../registration_evidence_gate.hpp` | 证据门声明与策略参数 |
| `src/registration_evidence_gate.cpp` | 逐项拒绝逻辑 |
| `src/watchdog_core.cpp` | 状态次第改为由证据门驱动 |
| `src/watchdog_node.cpp` | 订阅 `/br/localization/registration_evidence`，参数 `prior_map_id` |
| `test/test_registration_evidence_gate.cpp` | 36 用例（含 F01～F04 反例） |
| `test/test_watchdog_core.cpp` | 37 用例（含证据路径、F07/F09） |

数学判据不在本包重复实现：

| 包 | 作用 |
|---|---|
| `nvwa_registration_health/degeneracy.hpp` | 信息矩阵分析：非有限、非对称、负特征值、有效秩、退化方向 |
| `nvwa_registration_health/covariance.hpp` | 协方差完整性校验 + H→ROS 协方差换算（含轴序重排） |
| `test/test_covariance.cpp` | 20 用例 |
| `test/test_degeneracy.cpp` | 16 用例 |

### 拒绝顺序与原因码

| 顺序 | 判据 | reason | 状态 |
|---|---|---|---|
| 1 | 从未收到证据 | `REGISTRATION_EVIDENCE_MISSING` | DEGRADED |
| 2 | 采集时间非法 / 超前 | `REGISTRATION_EVIDENCE_TIMESTAMP_INVALID` | DEGRADED |
| 3 | 证据过期（按**采集时间**） | `REGISTRATION_EVIDENCE_STALE` | DEGRADED |
| 4 | 先验图身份不符或未配置 | `PRIOR_MAP_MISMATCH` | DEGRADED |
| 5 | 未收敛 | `REGISTRATION_NOT_CONVERGED` | DEGRADED |
| 6 | 对应点太少 | `TOO_FEW_CORRESPONDENCES` | DEGRADED |
| 7 | 内点数**大于**对应点数 | `INCONSISTENT_INLIER_COUNTS` | DEGRADED |
| 8 | 绝对内点数不足 | `TOO_FEW_INLIERS` | DEGRADED |
| 9 | 声称比例与实际计数矛盾 | `INLIER_RATIO_MISMATCH` | DEGRADED |
| 10 | 实际有效比例过低 | `LOW_INLIER_RATIO` | DEGRADED |
| 11 | 协方差非法/退化（数学库具体原因） | `COV_NOT_FINITE` / `COV_NEGATIVE_VARIANCE` / `COV_ASYMMETRIC` / `COV_NOT_PSD` / `COV_POSITION_VARIANCE_HIGH` / `COV_TILT_VARIANCE_HIGH` / `COV_YAW_VARIANCE_HIGH` / `COV_POSITION_DEGENERATE` / `COV_ROTATION_DEGENERATE` | DEGRADED |
| 12 | 与上一条完全相同的配准结果 | `REGISTRATION_EVIDENCE_DUPLICATE` | DEGRADED |
| 13 | 序号倒退（配准器重启/乱序） | `REGISTRATION_SEQUENCE_REGRESSION` | DEGRADED |
| 13b | 配准器会话变了（epoch 变化） | `REGISTRATION_EPOCH_CHANGED` | DEGRADED |
| 14 | 证据与实际使用的 TF 不是同一帧 | `EVIDENCE_TF_MISMATCH` | DEGRADED |
| 15 | 合格帧数不足（滞回） | `REGISTRATION_ACQUIRING` | DEGRADED |
| 16 | 全部通过 | `OK` | **GLOBAL_TRACKING** |

### 三个刻意的设计选择

**1. 删掉了人工开关。**
此前有一个 `WatchdogParams::registration_evidence_available` 布尔量，
置 true 就能放行 TRACKING。那等于凭"我说它可信"认证可信，
和"没发现异常"一样不构成证据。第六节第 5 条与任务书都禁止这种绕法，
所以该参数**已删除**，唯一途径是真采样。

**2. 未知协方差必须拒绝，不能当成 0。**
协方差矩阵全 NaN 时无法证明任何方向未退化。填 0 的语义是"完美精度"，
下游会直接放行。因此 `has_covariance == false` 判 `POSE_COVARIANCE_UNKNOWN`。

**3. 证据必须绑定到实际使用的 TF。**
`verdict(now_s, last_correction_source_s_)` 传入当前使用的 map->odom 源时间戳，
与证据里的 `tf_source_stamp` 比对。「这次配准很好」和「位姿来自哪一帧」
必须是同一帧，否则证据证明的是另一次配准。

两个时间戳都显式做有限性检查：`std::abs(NaN - x) > tol` 恒为 false，
不先判 NaN 的话这个比较会**静默通过**，绑定检查形同虚设。

**4. 内点比例必须自己算。**
曾经优先相信消息里的 `inlier_ratio`：1000 个对应点里只有 1 个内点、
却声称 `ratio=0.95`，照样能过。计数是事实，比例是可能填错的结论，
所以按 `inliers / correspondences` 现算，消息值只用于交叉核对。

**4b. `registration_sequence` 与 `registration_epoch` 的关系。**

- `registration_sequence` = **配准尝试**序号，每次尝试递增（成功、失败、丢弃都占号）。
  它**不是**成功次数：失败不占号的话，"连续失败"在消费端看起来和
  "什么都没发生"一样，会被错当成一次长间隔的成功。
- `registration_epoch` = **会话身份**，每次配准器启动换一个新值，进程内不变。
- 两者缺一不可：只比序号大小，重启后的 `seq=1` 会被判"倒退"；
  而如果旧证据还没过期，上一个进程的证据可能被误认成当前证据。
- 判据：epoch 变化 → `REGISTRATION_EPOCH_CHANGED`，计数清零、序号重新起算
  （新会话的第一个序号不论多小都合法）；epoch 相同 → 序号必须严格递增。

**5. 同一条证据重发不得累加可信帧数。**
这是证据链上最危险的一条：没查序号的话，把同一条合格结果连发三次，
就等于"三次独立配准成功"，滞回被直接绕过。
- 消息新增 `registration_sequence`，每次**尝试**递增（不论成败）；
- 序号相同 → 判重放，不累加，也不重置计数（重置会让重发变成从头开始）；
- 序号倒退 → 判重启/乱序，计数清零，必须重新累积；
- 没有序号时退化为"采集时间完全没变即视为同一条"；
- 过期、错图、TF 不匹配、序号倒退、换图之后，连续可信计数**立即清零**。

**6. 协方差要整体校验，不能只比几个对角元。**
旧写法只判断 x/y/z/yaw 四个方差是否超过上限，于是
`var_x = var_y = var_z = -100` 因为"没有超过上限"而通过。
现在检查：36 个元素全有限 → 6 个方差非负 → 对称 → 半正定 →
单轴上限 → 平移/旋转子块最大特征值上限（强相关造成的组合退化）。

### 仍然阻塞的部分

**上游不发布这条消息。** `small_gicp_relocalization` 是 vendored 源码，
按 AGENTS.md 不得擅改；发布实现归 C 线（第五节责任划分）。
在 C 交付之前，这个节点会一直报 `REGISTRATION_EVIDENCE_MISSING`，
状态上限 DEGRADED —— 这是设计意图，不是缺陷。

也就是说：**消费侧已经就绪并经过测试，生产侧仍然缺件。**
真实的 A06 配准耗时、真实阈值标定，都要等 C 上线后才可能产生。
