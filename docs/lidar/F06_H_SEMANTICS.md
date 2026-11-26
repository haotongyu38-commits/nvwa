# F06：小 GICP 信息矩阵的真实数学语义

本轮按裁决要求，不再只证明"轴序转换正确"，而是回到源码确认
`RegistrationResult::H` 究竟代表什么物理量。

**结论先说：轴序转换是对的，但 `σ²H⁻¹` 里的 `σ` 在我的上一版说明里写得不准确。**
下面每一条都附源码位置，可直接复核。

源码位置：`/usr/local/include/small_gicp/`（系统安装的 small_gicp，非本仓库 vendored）。

---

## 1. 扰动模型：**右扰动**

`registration/optimizer.hpp:53`

```cpp
result.T_target_source = result.T_target_source * se3_exp(delta);
```

更新量是**右乘**，即 `T ← T · exp(δ)`，所以 δ 是**右扰动**（body / local 参数化），
不是 `exp(δ) · T` 的左扰动。

**这条直接决定 H 在哪个坐标系**：右扰动下 δ 表达在 **source（点云自身）坐标系**，
不是 map/target 坐标系。

佐证：`factors/gicp_factor.hpp:65-66`

```cpp
J.block<3, 3>(0, 0) =  T.linear() * skew(p_source);
J.block<3, 3>(0, 3) = -T.linear();
```

平移块是 `−T.linear()`，说明 δ 的平移分量是**源系**下的量；
旋转块带 `T.linear()` 前置，也正是右扰动链式法则的结果
（`∂(R_δ p)/∂δω = −skew(p)`，与 `residual = q − T·exp(δ)·p` 一致）。

## 2. 切空间顺序：`[rx, ry, rz, tx, ty, tz]`

`util/lie.hpp:77-78`：`se3_exp(a)` 取 `a.head<3>()` 作为 `omega`（旋转），
`a.tail<3>()` 作为平移。`gicp_factor.hpp` 的 J 也是 0..2 列旋转、3..5 列平移。

因此"旋转在前"是对的，`nvwa_registration_health` 里的
`rosAxisPermutation() = {3,4,5,0,1,2}` 与之相符。

## 3. 残差与权重：Mahalanobis，**没有额外归一化**

`factors/gicp_factor.hpp:58-70`

```cpp
const Eigen::Matrix4d RCR = cov(target) + T.matrix() * cov(source) * T.matrix().transpose();
mahalanobis.block<3,3>(0,0) = RCR.block<3,3>(0,0).inverse();
const Eigen::Vector4d residual = point(target) - transed_source_pt;   // q - T p
*H = J.transpose() * mahalanobis * J;
*b = J.transpose() * mahalanobis * residual;
```

残差是 `q_target − T·p_source`，权重是点协方差之和的**逆**
（`(Σ_t + T Σ_s Tᵀ)⁻¹`），**没有**再除以任何标量残差尺度。

## 4. 上一版说法需要修正的地方

上一版我写的是"`Σ ≈ σ²H⁻¹`，σ 必须显式给出"。源码看下来，准确的表述是：

> **`Ω = (Σ_t + T Σ_s Tᵀ)⁻¹` 本身就已经是噪声协方差的逆。**
> 加权最小二乘的估计协方差是 `(Jᵀ Ω J)⁻¹ = H⁻¹`，
> **只有在 Σ 确实是真实噪声协方差时**这个等式才成立，而这时再乘一个 σ²
> 就是**重复计入**了同一份噪声。

所以：

- 对**原版 GICP 因子**，理论上自洽的取值是 **`residual_scale = 1.0`**；
- 传其它值等于断言"实际残差协方差是 `σ²Ω⁻¹`"，即认为 Σ 的尺度不准。
  这是一个**建模判断**，必须由 C 线依据真实数据给出，不能默认。

代码行为保持不变（仍然强制显式传 σ，不给就 UNKNOWN），
但文档与注释按上面这条改正，避免有人以为"乘个 σ 更保险"。

## 5. H 的量纲与随点数的缩放

J 的旋转块量纲是米、平移块无量纲；Ω 量纲是 1/m²。于是：

| 块 | 量纲 |
|---|---|
| `H[rot,rot]` | 无量纲 |
| `H[rot,trans]` | 1/m |
| `H[trans,trans]` | 1/m² |

`H` 是**逐点累加**的（`H = Σ Jᵀ Ω J`），所以 `H ∝ N`（对应点数）。
这意味着 `H⁻¹` 的绝对值会随内点数变化：点数越多，同一个位姿看起来"越准"。
**这不是精度提升，只是统计样本变多。** 因此：

- 不允许把 `H⁻¹` 的对角元直接当作"米"报给下游而不说明前提；
- 用它做**相对**判据（退化方向、块间比例）是合适的；
- 用它做**绝对**精度声明不合适，真实精度仍需 A53-05 的实车轨迹评估。

## 6. 坐标系带来的一个实际限制

因为 δ 在**源系**，`H⁻¹` 得到的协方差也在源系。
旋转坐标系不改变特征值，但**改变对角元**。所以：

- `max_translation_eigenvalue_m2`（子块最大特征值）**旋转不变**，是有原则的判据；
- `max_position_var_m2` 作用在 x/y/z 对角元上，**随车体朝向变化**，
  只能作为辅助提示，不能当成硬性物理界限。

这条已写进 `covariance.hpp` 的注释。若将来要对"某一具体方向"设限，
必须先把它旋转到该方向再判断，而不是直接读对角元。

## 7. 仍然没有验证的部分（不能声称已完成）

1. **Σ 的来源**：部署里 `traits::cov()` 给出的是平面/线特征协方差还是体素近似，
   取决于 `small_gicp_relocalization` 的配置，本轮没有逐项核对。
   这直接影响 `H⁻¹` 的绝对值是否有物理意义。
2. **σ 的真实取值**：没有任何实测残差统计，`residual_scale` 目前无实验依据。
3. **与真值的对照**：没有任何一次"协方差预测 vs 实际误差"的比对。
   在校准之前，"这是不是真实定位精度"的答案仍然是 **UNKNOWN**。

第 1、2 项属于 C 线（证据生产端）与实车数据，第 3 项属于 A53-05。
在它们完成之前，本模块只能保证"**已知约束不足时拒绝**"，
不能保证"**已知约束充分时数值正确**"。
