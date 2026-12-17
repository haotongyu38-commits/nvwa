# B132 当帧观测恢复与模型切换

本次包包含 767 个连续诊断帧。当前塔卡有无切换 150 次，数量切换 229 次。426 帧触发双实例检查，11 帧通过，121 帧缺角点，72 帧预算不足，162 帧在留出点或关键点检查失败。

## 改动

- 整批 ROI 推理完成后读取全部结果，避免读取下层后因预算退出而丢掉上层。
- 对同帧同掩码复用已经完成的 ROI 结果。推理异常保留本帧已得到的结果。
- 主 ROI 预测角点不足时，检查同位置、同强度的完整备选预测。以单个预测的整套编号为单位选择，要求四点具有面积支撑。
- 一层仅有 2–3 个角点、另一层至少有 4 点时，在剩余预算内把该层裁片从 1.30 倍改为 1.12 倍重测。新结果须在单一循环置换下与原有角点全部吻合，再进入 RGB-D 认证。
- 修正同色邻塔的关联搜索。历史图像框先平移到任意候选再检查包含度，会让远处同色块污染身份匹配。改用平移前的搜索框检查空间关系。
- 留出点掩码按局部范围分配，联合掩码边界在两实例并集内扫描。

重测尺度和备选预测筛选是本轮实现选择，实机收益仍待测。参考开源的局部放大与二阶段观测恢复思路，当前实现使用现有 C++/TensorRT 流水线。
来源 https://github.com/obss/sahi 和 https://github.com/FoundationVision/ByteTrack 。

## 验证范围

离线通过 b132.sh check、ROI 裁片及解码测试、双实例 RGB-D 几何测试和模型目录选择测试。同色邻塔回归用例在旧代码失败，在修改后通过。保留的 RGB-D 帧重跑几何优化前后结论一致。

环境缺少 ROS 2、TensorRT 和 GPU 引擎文件，完整节点编译与重测推理需要本机完成。调试包保存的是解码后的角点，无法重建新尺度的网络输出。150 次切换是原始包基线，当前没有修改后的实机切换统计。

## 更新与运行

在干净终端执行，保留本地模型和相机配置。

```bash
cd /data/workspace/nvwa_132
git fetch origin b132-seg-v3
git merge --ff-only FETCH_HEAD
bash scripts/b132.sh engines &&
bash scripts/b132.sh build &&
bash scripts/b132.sh debug preview
```

窗口 M 标记，Q 退出。生成包中新增 pair_scale_retry_layers、pair_scale_recovered_layers、pair_scale_recovered_and_verified_frames、pair_reused_roi_layers。

## 新模型目录

在独立目录准备以下三文件及 SHA256SUMS。可只训练其中一个模型，然后把其余两个经过验证的旧引擎复制进该目录。

| 文件 | 当前运行时契约 |
|---|---|
| r9_box_detect_cls_fp16.engine | [1,3,640,640] → [1,31,8400] |
| r9_box_instance_seg_fp16.engine | [1,3,640,640] → [1,39,8400] 和 [1,32,160,160] |
| r9_cube_kpt8_roi_fp16.engine | 动态 batch 1/4/8，输入 [B,3,384,384]，输出 [B,29,3024] |

三引擎要求 FP32 linear device I/O。内部计算可采用 FP16。类别顺序为 red、blue、top200。ROI 是单类 8 点，编号约定 R9_CAMERA_YAW_CYCLIC。新训练的 864 全图和三类 512 ROI 需要相应的运行时适配才能接入。张量形状检查通过后还须核对训练预处理、类别、角点定义和实拍表现。

```bash
cd /data/workspace/nvwa_132
export B132_MODEL_DIR=/data/workspace/models/b132_candidate
(
  cd "$B132_MODEL_DIR" &&
  sha256sum r9_box_detect_cls_fp16.engine r9_box_instance_seg_fp16.engine r9_cube_kpt8_roi_fp16.engine > SHA256SUMS
)
bash scripts/b132.sh engines
```

新 ROI 核对编号后，显式设置其已验证摘要，再运行。继续使用旧 ROI 时沿用现有编号认证设置。

```bash
export B123_KPT_ORDER=R9_CAMERA_YAW_CYCLIC
export B123_EXPECTED_ROI_SHA256="$(sha256sum "$B132_MODEL_DIR/r9_cube_kpt8_roi_fp16.engine" | cut -d' ' -f1)"
bash scripts/b132.sh debug preview
```

切回原模型使用新终端，或取消本轮变量。

```bash
unset B132_MODEL_DIR B123_EXPECTED_ROI_SHA256 B123_KPT_ORDER
bash scripts/b132.sh debug preview
```

## 历史原始帧回放补测

对六个上传会话中的 157 张 COMPLETE RGB-D 帧执行主配对几何重算，63 张存在保存的主配对。读取原图、深度、畸变、内参、实例掩码及已保存角点。采样包含掩码侵蚀、自适应步长和 1600 点上限。双实例标称尺寸、留出点、关键点、接触与层缝检查使用当前生产函数。

| 会话 | 主配对数 | 充分计算时间下通过 |
|---|---:|---:|
| B132 12月16日 00:22 | 7 | 0 |
| B131 12月15日 21:17 | 16 | 0 |
| B131 12月15日 20:24 | 9 | 0 |
| B131 12月15日 19:59 | 13 | 10 |
| B131 12月15日 19:12 | 8 | 4 |
| B131 12月15日 19:27 | 10 | 6 |
| 合计 | 63 | 20 |

同一台回放机器，以每对 4.5 ms 截止运行得到 18 个通过、28 个预算退出、15 个缺角点、2 个范围拒绝。以每对 24 ms 的隔离上限诊断，得到 20 个通过，其余为缺角点 15、联合拟合失败 15、留出点或关键点失败 6、体积失败 3、接触失败 2、范围拒绝 2。耗时受运行机器和调度影响。

基于该结果，生产配对改为共享当前帧剩余预算，所有检查都继续受整帧 24 ms 截止和采集时效限制。24 ms 隔离回放给出的通过数是几何可恢复性诊断，实机配对可用时间还受前序处理影响。

B132 最新包仍为 0/7，其中五个配对角点不足，两个配对留出点或关键点失败。射线残差拟合实验使第 509 帧上层支持率从 0.7500 降到 0.7125，已撤回该实验。日志没有原始 ROI 网络张量和引擎，局部放大重测与备选预测恢复需要在 GPU 上重新推理。上述结果未把这两项新推理的收益计入，也无法替代连续视频上的闪烁率验证。
