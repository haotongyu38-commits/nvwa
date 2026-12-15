# B131 双实例 RGB-D 复测

运行 `bash scripts/b131.sh debug shadow`。在目标处按 M 标记，Q 退出后等待打包。
使用 `bash scripts/b131.sh debug preview` 时，验证通过的双层结果进入当前塔列表，标记为两层待查。每帧最多调度一个裁剪，优先选择同帧两块独立 Seg。
两块候选须通过深度、投影高度、间距和水平对齐检查。缺少可用配对时，借鉴 [SAHI](https://github.com/obss/sahi) 在原图裁片中重新推理。两块都可由裁片模型重新检出，仍需通过当帧 RGB-D 验证。
候选多于一对时只选得分最高的一对。红蓝配对额外检查每层掩膜内真实颜色及实测层缝。
高置信配对失败时，借鉴 ByteTrack 的两阶段关联，让一个高置信方块和一个当前帧低置信候选联合触发 ROI。低置信掩膜须经过完整验证。设置 B131_LOW_CONF_PROPOSALS=0 可对比关闭该路。
B131 启动时会等待 RGB 与对齐深度首帧。超时后退出本次启动的进程组，使用 RealSense 驱动的 initial_reset 选项重试一次。
裁剪使用两框的外接区域加上下文。沿用 640 Detect、Seg 和 384 KPT8。
局部 Seg 与各自的全图掩膜一对一匹配。某层的局部掩膜缺失或对应关系不唯一时，该层从本帧全图 Seg 裁出 384 KPT8 输入。局部 Detect 双匹配仍记录在报告中。每层需要至少四个角点和独立几何证据。

## 读报告

用 report/frames.csv 的 sequence 对应原始帧。双实例请求的 b131_parent 保持 -1。

- b131_proposal 为 RAW_SEG_PAIR 时，b131_pair_indices 给出下、上两个全局 Seg 下标。RAW_WEAK_SEG_PAIR 的低置信索引从全局 Seg 数量之后起算。CROP_SEG_PAIR 记录两个裁片 Seg 的索引。
- b131_crop_pass 表示已调度。用 b131_crop_detect、b131_crop_seg 判断重推是否完成。
- b131_children 为 PAIR_DET_SEG 表示两个局部实例各自匹配到不同 Detect。b131_pair_masks_source 和 b131_pair_roi 按下、上的顺序记录掩膜来源与 ROI 阶段。b131_kpts 是每层解码角点数，b131_pair_corners 是与独立 CAD 投影一致的不同顶点数。
- b131_pair_train、b131_pair_held、b131_pair_support 分别记录拟合点数、留出点数和留出点表面支持率。共享像素被剔除。b131_pair_single、b131_pair_top 是单块及 200 mm 竞争支持率，-1 表示没有可评分假设或尚未评估。
- b131_result 给出首个拒绝原因或 SHADOW_PAIR_SUPPORTED。两层独立拟合失败或接触不成立时，允许从同帧点云联合拟合。联合结果必须通过逐层留出点、角点、接触、体积和两侧实测层缝跨度验证。短路后的计数和布尔值不代表后续阶段已运行。
- Shadow 记录验证结果，Preview 可以生成当帧两层塔卡。用 b131_pair_admitted 确认结果进入列表，用 tower_current_cards 区分当帧塔数与含历史的卡片数。两层只能作为待查结构。

## 验证范围

`bash scripts/b131.sh check` 覆盖触发、关联及报告。开启 BUILD_TESTING 后运行 nvwa_b131_pair_geometry_tests 验证合成几何。
12 月 14 日 21:18 和 22:28 两包中，使用保存的原始 Seg 和原生深度离线重算，分别有 35/40 和 10/23 帧通过双实例触发，触发时两实例平均深度约 1.61 至 1.92 米。
旧包没有本路径的局部网络输出，无法据此统计二次推理成功率、2.5 至 3 米召回率或 ID 改善幅度。
