# 先验点云的来源登记

这个目录回答一个问题：**我们现在用的这张图，是从哪来的？**

答案不是可有可无的元数据。先验图错了，GICP 依然会收敛得很好，依然会给出
漂亮的 inlier、协方差和 fitness —— 只是位姿对的不是真实场地。
下游没有任何指标会报警，因为从系统的角度看一切都正常。

所以每张允许使用的先验点云必须在这里登记。

## 当前状态

**本目录目前为空 —— 即没有任何已登记的先验图。**

这不是遗漏，是事实：仓库里 `data/prior_maps/pcd/reality/*.pcd` 与上游
pb2025 示例（实验室楼）md5 一致，**不是比赛场地**。我们没有赛场数据，
就不登记任何赛场图。

后果：`scripts/check_prior_map.py --purpose competition` 对任何现有文件都会拒绝。
这是正确的行为——没有可证明来源的图，本来就不该被拿去定位比赛场地。

## 命名

文件名 = PCD 的 sha256 前 16 位：

    field/prior_map_manifests/3f2a9c1e5b7d4086.yaml

校验脚本据此查找，所以文件名和内容里的 `sha256` 必须一致，
不一致会被判 `PRIOR_MAP_SHA_MISMATCH`。

## 格式

```yaml
# source_class 决定这张图能用于什么用途
source_class: field_survey      # field_survey | lab_scan | synthetic | upstream_sample
sha256: 3f2a9c1e5b7d4086...      # 完整 64 位
frame_id: map
captured_at: '2026-11-20T10:00:00+08:00'
sensor: MID360
operator: 谁采的
notes: 可选的补充说明
```

`source_class` 的含义：

| 值 | 含义 | competition | lab | offline |
|---|---|---|---|---|
| `field_survey` | 在真实赛场实地扫描 | 允许 | 允许 | 允许 |
| `lab_scan` | 实验室扫描 | **拒绝** | 允许 | 允许 |
| `synthetic` | 合成/仿真生成 | **拒绝** | 允许 | 允许 |
| `upstream_sample` | 上游示例（别人的实验室） | **拒绝** | **拒绝** | **拒绝** |

`upstream_sample` 在任何用途下都拒绝：它连"我们的实验室"都不是，
只是别人的一套示例数据。它唯一的价值是做格式验证和算法冒烟测试，
不能出现在任何有定位语义的路径上。

## 校验

```bash
python3 scripts/check_prior_map.py --list
python3 scripts/check_prior_map.py --pcd data/prior_maps/pcd/reality/slam.pcd
python3 scripts/check_prior_map.py --pcd <赛场图.pcd> --purpose competition
```

退出码 0 = 通过，1 = 拒绝。

## 还没有的东西

以下都要等真实赛场数据，**不要先填**：

- 赛场的先验 PCD；
- 2D costmap / keepout 区域；
- 多层拓扑（楼上/楼下、坡道、台阶）；
- MID360 实际安装外参的实测值。

`docs/lidar/A_LINE_STATUS.md` 里这些项的状态是 UNKNOWN，与本目录为空一致。
