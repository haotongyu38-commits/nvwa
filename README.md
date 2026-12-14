# NVWA Robotics — ROBOCON「女娲补天」双机器人上位机

> **C++17 · ROS 2 Humble · BR NVIDIA TensorRT FP16 · TR Intel OpenVINO**

本仓库使用一套公共算法源码、两台独立机器人小电脑。**BR（建筑机器人）**是 NVIDIA GPU 机器，安装 MID360、RGB-D（可选择 Azure Kinect + D455 或单 RGB-D + 多 USB）并负责 MEIC LOGO PnP、八塔、导航和修复；**TR（运输机器人）**是 Intel 小电脑，使用 OpenVINO 做本地视觉辅助，遥控器始终优先。两车之间不建立无线/网络数据链路或 DDS bridge。2026-11-15 官方规则问答允许 BR 将 TR 的灯光变化及二维码作为可感知环境变化；本项目仅做被动光学状态观察，不传任务、目标塔、动作或优先级指令，BR 始终自主决策。见 docs/V6_VISUAL_COORDINATION_TASK.md。

## B131 远景方块复测与一键诊断

适用分支 `b131-far-instance`，基于 `b130-far-tower` 的 `0b8cc84`。**本分支请用下面的 B131 命令**。下方 B54 等章节保留作历史参考。当前实验仅用于 BR 的 R9 三模型视觉预览，不涉及底盘、机械臂和另一台机器。

### 12 月 14 日 · 19:16 双层塔 ID 复测

- 仅 B131 预览。普通关联失败时，允许前后各有一座独立实测双层塔的记录重用编号。要求两层配色顺序相同、相机到锚点的径向距离差小于 90 mm，并通过图像位置、尺寸、位移和时间检查。竞争轨迹、歧义和超过 750 ms 的间断禁用此重连。相近同色塔交替进出视野仍可能混淆，编号仅供局部跟踪。
- 漏检时用当前原始分割框更新搜索位置，拒绝推断和滑行结果。搜索窗口不输出塔卡，不更新上次组塔时间。重连只沿用编号，语义、动作和位姿从当前数据重新建立。
- 19:16 的 70422a5 日志共 1401 帧。按采集时间回放 tower_input 和原始掩膜框，旧版逐帧复现 87 个 ID，新版为 1 个。两版都有 606 帧 BB 塔卡，795 帧无塔卡。18:55 日志另测 499 帧塔卡，编号从 16 个降至 10 个。只回放身份关联，未重跑 TensorRT 和相机。运行 `bash scripts/b131.sh check` 可检查多塔竞争、短暂丢失和超时。

### 12 月 14 日 · 18:55 实测双层组塔

- 移除单对候选占位卡和缺测层问号。层缝仍可单独提示，不能生成塔卡。模型和 D/E 棱长计算不变。
- 仅 B131 预览使用。仅当重力来源为 OPTICAL_LEVEL_ASSUMPTION，两个独立当帧 350 CAD 的竖轴均在光学竖直约 33° 内、轴差约 6° 内、中心轴向偏差和横移各不超过 45 mm，并通过共同模型、原接触检查和唯一性检查时，允许以这对块的局部轴组两层。记录 LOCAL_STACK_AXIS。无法仅靠两块区分相机倾斜与整塔共同倾斜，不把局部轴写回重力，不用这一豁免认证塔顶。
- 2–3.5 m 纯色原始掩膜在已有拟合失败时，可用支持面内点协方差重估法向，保留实测面尺寸，按距离把表面噪声带调整至最多 24 mm。要求至少 55% 原始点在 18 mm 内、90% 在两倍噪声带内，最终全点覆盖仍须达到 78%。记录 B131_FAR_FACE。裁切、混色、缺角缺边或超时可继续失败。
- 18:55 包离线对照。取日志中进入层检查的当帧蓝色 350 CAD，将日志舍入的旋转矩阵重新正交化，单独重跑层检查、接触及唯一组链。第 800–1499 帧有链 453 → 597，开关 106 → 87 次。全部 2095 帧有链 474 → 699，开关 124 → 126 次。这个对照未重跑模型、跟踪或界面，也未应用新增远面重拟合。另按原始掩膜和深度采样重算第 730 帧，两个原先拟合失败的面覆盖分别约 83%、86%，接触通过。第 732、733 帧仍有面未通过。尚待实机验证。

### 保留的轮廓与棱长处理

- 上图候选用细底线叠加虚线，下图去掉 350 块的大面积斜线。紫线是平面轮廓。按同色、跟踪 ID（可用时）、空间距离和轮廓匹配，允许角点循环移位、反序。平移跟随当前帧，两个轴一起平滑并恢复正交。只画当前支持边。用 `B130_RAW_PLANE_OUTLINES=1 bash scripts/b131.sh debug` 查看原始轮廓。
- 白线 D 为两个面共同支持的深度段。两面各自有支持的边界端点相差不超过 18 mm，且靠近 D 段两端时，显示 E 双面边界估长。原始 D 保留在 `size_audit_seam_mm_*`，估长另记 `b131_boundary_estimate_mm_*`。两面同时被遮挡仍可能低估。E 不参与尺寸否决、位姿或控制。
- 18:36 包抽测使用原始掩膜、深度和标定，按掩膜顺序均匀取至多 1400 点，独立运行可见边拟合。15 条有双面估计的红色类别边，D 中位数 321.6 mm，E 中位数 345.2 mm。含同一物体的重复观测，采样不同于在线流程，没有独立真值。
- 保持 R9 Detect、Seg 和 384×384、29 通道 ROI 引擎。训练的三类 31 通道 Pose 不能直接替换当前 ROI，需独立解码及实拍对照。

### 12 月 14 日 · 01:15 预览稳定性

默认上图对红蓝 350 的局部观测、层缝、RGB-D 候选和实测框共用同色关联。虚线标候选，实线标实测，纯推断不参与滤波。横纵方向分别限制跟随延迟，尺寸变化过大时重新关联。无当前观测不画旧框。侧栏在最多六张塔卡时同时列出层缝对数，可能与卡片重叠，不能相加。用 `B131_STABLE=0 bash scripts/b131.sh debug` 对照上图。

01:15:52 日志第 1471–1665 帧离线重放上图滤波器。取原图左边界 x≥650 的局部框及 RGB-D 提示，在上一帧找同色、四坐标各差小于 36 原图像素的唯一匹配，排除实测。721 对中 140 对切换来源。按显示像素计，宽高平均绝对帧差分别从 2.15、1.81 降至 0.54、0.45。相机移动也计入帧差。该对比不衡量识别召回、塔卡连续性或实机延迟。

### 12 月 14 日 · 00:54 调试包复测

运行 `bash scripts/b131.sh build-lowmem` 后用 `bash scripts/b131.sh debug`。按 M 标记，按 Q 退出并等待打包。保留原有模型和构建缓存。

- 第 1689 帧的显示器在原始分割路径上通过了单边跨度检查。现在局部 350 证据还要求长短边比不超过 2.4。严重遮挡的真实条状残片也会被过滤。
- 红块接缝可能反光。逐行搜索同时变亮、饱和度降低的窄带，仍检查上下层各自的深度、颜色和物理跨度。没有塔卡时，侧栏单独列出同色层缝候选数量，不计入实测塔数。
- 之前的原始分割掩膜拟合失败后，若两层均有当前 RGB-D 支持，尝试按原掩膜内的真实像素拆分。异色层也可由一个独立分割层支持补测另一层。已有独立分割的层不重复添加。最多处理一对，仍受帧预算和原有 350/200 拟合约束。设置 `B131_COMPONENT_PAIR=0` 可关闭这条新增路径。
- 诊断表 frames.csv 的 `b131_red_pairs`、`b131_blue_pairs` 是同色层缝候选对数，`b131_component_masks` 是新增待拟合掩膜数。离线按原始 RGB-D、掩膜和日志失败状态测试，第 1194–1198 帧每帧生成两个异色掩膜，第 1626–1630 帧均找到红、蓝层缝。此测试未覆盖实时预算、后续 CAD 与组塔。

### 12 月 14 日 · 远景同色层缝与上图误框

用 `bash scripts/b131.sh build-lowmem` 编译，再运行 `bash scripts/b131.sh debug`。默认隐藏未通过物理复核的纯网络框，原始 Detect 和 Seg 仍写入调试记录。独立扫描中超过 3 m 或宽高比低于 0.85 的孤立色块，需要同色模型框支持才显示，真实远景单块也可能被隐藏。用 `B131_SHOW_UNVERIFIED=1 bash scripts/b131.sh debug` 查看原始候选。

- 同色连通区域可能覆盖两块。当前帧在中间 40%–60% 高度搜索横向亮度变化，检验跨列支持，两侧分别检查颜色、深度覆盖和米制跨度。两侧深度均须在 1.5–3.6 m，整体高度估计在 0.60–0.83 m。亮度层缝仅作候选，运动模糊、倾斜或弱对比时仍会漏检。
- 仅当恰有一个独立同色分割掩膜与分界吻合、另一层没有冲突时，才从当前彩色和深度像素生成缺层掩膜。沿用原有补测额度和几何拟合，优先保留 TOP 补测。层缝虚线不会直接计为实测或新增塔卡。用 `B131_SAME_COLOR=0 bash scripts/b131.sh debug` 单独关闭同色分层。
- 静止拍双蓝、单蓝，再缓慢移动。异常时按 M，按 Q 退出。报告记录 `b131_seam_pairs`（候选对数）、`b131_seam_masks`（新增待拟合掩膜数）、`b131_isolated_hidden`（隐藏的孤立提示数）。同一物体会跨帧重复计数。离线检查运行 `bash scripts/b131.sh check`。

### 近景双层和 CAD 防抖（12 月 13 日 22:31 日志）

运行 `bash scripts/b131.sh build-lowmem` 后用 `bash scripts/b131.sh debug`。上图红蓝实线表示实测，红蓝虚线及文字标出候选。默认稳定视图移除 350 实测框的斜线和跳动的关键点序号。窗口中的 TOP 类别只代表网络输出。近处上层也可能是 350 mm 大块。

- 下图本帧有效且滤波通过的 CAD 使用滤波投影，拒绝历史姿态时使用本帧原始投影。仅靠历史延续的 CAD 不画线框。没改 PnP、控制或实际测量坐标。上图按类别和重叠度关联，跨来源平滑框尺寸，小幅平滑中心，大幅移动跟随当前帧。断帧超过 100 ms、标定或分辨率变化后重置。没有当前观测就不补画旧框。
- 对大掩膜要求上下各有一个高置信度、不同色的独立检测，并检查颜色、深度、尺寸、覆盖率。只分配有实测支持的原掩膜像素，复用已存在的子块，新增区域重新走几何。分离成功不代表组塔。已有有效 CAD 仍阻止重叠恢复，原始掩膜拟合失败时允许独立 RGB-D 区域重试完整 350 拟合。
- 200 mm 支持跨度冲突仍否决。局部拟合需要可见上沿和足够宽度，成功仅作未确认提示。裁掉上沿、同色粘连或缺少两块独立检测时可能仍然漏画。纯网络候选开关见上节。
- 对照开关分别为 `B131_STABLE=0`（上图）、`B131_WIRE_FILTER=0`（线框恢复旧投影选择）、`B131_PAIR=0`（分离）、`B131_RETRY=0`（重叠重试）。保持 B130_FRESH_WIRE 默认值即可。
- 退出后的诊断总结统计塔卡片有无切换次数。frames.csv 新增 b131_filtered_wires、b131_pair_masks、b131_overlap_retries、b131_overlap_recovered、b131_partial_top_drawn 和 b131_filtered_px（类别与上图角点像素）。parents.csv 中 b131_top_state 区分尺寸冲突、完整拟合、仅局部和证据不足。旧包没有新字段，汇总为零。静置和移动分开测试，按 M 抓取异常，按 Q 打包。

### 21:10 复测后更新（默认 preview）

第 332 帧近处下层被 COLOR 拒绝。第 379、419 帧远处缺少 Detect 框。原先整图 RGB-D 恢复约 5 Hz，间隔内仅靠局部搜索容易断续。

现在每个预算允许的预览帧在主几何之后扫描整图，最长边最多 160 个采样点。按红蓝和连续深度找连通区域，再检查当前帧颜色、深度覆盖和米制跨度。最外围一圈可容纳少量相邻层颜色，内部仍检查混色。搜索区可进入原有点云恢复，仍须通过独立轮廓和尺寸验证。候选虚线仅表示当前局部观测，不增加塔数或提供控制位姿。离开视野、截断、深度失效、超时仍可能丢框。没有沿用上一帧框。

`B131_SCAN=0 bash scripts/b131.sh debug` 可关闭独立扫描，保留新版边缘判定。检查 report/frames.csv 的 b131_scan_ms（耗时）、b131_scan_count（区域数）、b131_scan_rois（新搜索区数）、b131_scan_added（去重前补充数）和 b131_scan_drawn（最终补显数）。b131_visible_hints 按颜色、左上和右下像素坐标、中位深度米记录所有实际显示的RGB-D 单块候选框。补显也能触发抓帧。复测时保持目标完整入镜，再移走目标验证是否即时消失。

### 近远单块间歇丢框（20:28 采集）

在第 1237–1596 帧按截图位置统计，近处下层蓝块有 49 帧、远处单蓝块有 134 帧出现强检测但没有对应分割，远处这 134 帧的检测类别为 TOP。第 1434 帧近处蓝块丢框，第 1490 帧远处蓝块丢框。统计基于固定区域，不能代替人工标注。该包未保存原始 RGB-D，无法据此验证补回率。

Detect 补检路径在原有几何处理后复核分数至少 0.70、没有重叠主分割的 Detect 框。每帧最多检查 6 个，保留 3 个。15×15 网格检查红蓝占比、对立色、有效深度、九宫格分布和米制跨度。TOP 类也需满足单色大块条件。候选虚线「RGB-D 候选」只计入上图局部数，不产生分割、位姿、塔卡片或跨帧保持。没有可靠检测或深度时仍可消失。单块没有父高框时出现 NO_PARENT 属正常现象。

用 `B131_SINGLE=0 bash scripts/b131.sh debug` 关闭对照。测试时保持近处红蓝叠放和远处单蓝块同时入镜，再移走一块检查残留，丢框时按 M，按 Q 退出。对比同一场景的实测、局部和塔数，勿把候选当成实测提升。诊断总结新增单块尝试、通过和显示次数。frames.csv 的 b131_single_checks 按检测索引、原因、中位深度（米，0 表示尚未计算）记录。BOX / COLOR / DEPTH / COVERAGE / SIZE 分别表示框条件、颜色、深度数量、空间分布、尺寸未通过。OK 后仍可能因超时或同帧重复而未显示。

前一轮见[19:34 五张截图复盘与同帧验证](docs/B131_FAR_1934.md)。新增跨像素层缝检查、同位推断格替换和单独的远景预览提示。窗口中的双层候选不计入实测塔。用 `B131_BAND_STEP=0 bash scripts/b131.sh debug` 可单独关闭补充层缝检查。短时间连续按 M 仍记录每次按键，1.5 秒内合并原始抓帧请求。

上一轮增加了[远景子掩膜关键点恢复和实机数据分析](docs/B131_SEG_ROI.md)，另有[下一轮 Agent 提示词](docs/B131_NEXT_AGENT.md)。B131 预览和影子模式默认启用 `B131_SEG_ROI=1`。只对当前帧通过唯一上下层检查的同色子掩膜补算关键点，已有匹配优先。新结果仅参与推断预览。需要对照时执行 `B131_SEG_ROI=0 bash scripts/b131.sh debug`，保留其余开关不变。低置信提议仍默认关闭。

### 1. 第一次准备

在已有三份 R9 engine 的 B130 仓库根目录，用干净的 Ubuntu 22.04 / ROS 2 Humble 终端执行。不要预先 source 其他 NVWA 工作区。保留原有驱动环境与已核验的 ROI 摘要，构建脚本会检查源码版本、安装前缀和二进制回执。

```bash
git fetch origin refs/heads/b131-far-instance:refs/remotes/origin/b131-far-instance
git worktree add -b b131-far-instance ../nvwa_b131 origin/b131-far-instance
mkdir -p ../nvwa_b131/models/b56/r9
cp -n models/b56/r9/*.engine ../nvwa_b131/models/b56/r9/
cd ../nvwa_b131
bash scripts/b131.sh build
bash scripts/b131.sh debug
```

若已建好 B131 工作树，直接进入该目录。代码更新后重新 build。同一提交已构建并验证过，直接运行 `bash scripts/b131.sh debug`。权重不随 Git 分发，具体文件名和路径见 [R9 配置](configs/bringup/b56_r9.yaml)。发现 engine 不匹配时先查来源，不要把陌生文件的哈希写成可信摘要。

**16 GB 内存或编译时出现大量交换读写**，建议用 `bash scripts/b131.sh build-lowmem` 替代上面的 build。这个选项逐包、单任务编译，保留测试目标、编译参数和构建回执校验。正常编译仍有进展时可以等它完成。若编译失败或已经中断，等旧进程退出后在同一目录重新执行低内存构建即可，保留 build、install 和 log。两种模式不要同时运行。

编译进度按包记录。在 nvwa_common 阶段可查看 `tail -n 12 log/latest_build/nvwa_common/stdout_stderr.log`。此时 nvwa_br_tensorrt 的日志可能还没有创建。

### 2. 现场只需发一个文件

1. 保持与平时相同的相机高度和角度。先拍单块，再拍同色双层，分别在约 1 m、2 m、2.5 m、3 m 停留几秒。再试错位、并排、遮挡、带 200 mm 顶块及无层缝长板。不要只拍成功画面。
2. 运行期间终端静默。可视化窗口右下角显示当前帧号、远景结果和已排队的原始样本数。发现漏层、框粘连、闪烁或错分，**保持画面并按 M**。窗口记录当时显示的帧号和时间，异步保存相邻采集帧。也可在另一终端运行 `bash scripts/b131.sh mark` 请求抓帧。
3. **按 Q 退出**，或在启动终端按一次 Ctrl+C。等待自动分析和压缩完成。将终端最后显示的 **`~/nvwa_b131_debug_日期_时间_进程号.tar.gz`** 整个发来。无需解压、截图或手动筛选。包内含真实彩色图、深度和设备诊断数据，分享前留意画面隐私。

启动失败也会尽量打包，先看 `console.log`。原目录保留在同名压缩包旁。界面显示排队数，实际写完的数量以含 `COMPLETE` 的目录为准。若包中提示没有可用几何帧，请检查相机、模型加载、配置中的 `jitter_audit` 和 `frames/trace/capture_status.log`。

### 3. 包内怎么查

| 文件 | 主要用途 |
| --- | --- |
| `report/诊断总结.txt` | 中文摘要、拒绝原因分布、耗时分位数、手动标记、缺号和读取警告 |
| `report/frames.csv` | 每个几何帧的同步状态、候选、裁剪、关键点数、子块接触、层缝、显示级别、历史与计时 |
| `report/local.csv` | 逐个局部候选的来源、解码、角点数、距离、掩膜和 PnP 检查、入队与最终去向。旧包无法关联的去向留空 |
| `report/matches.csv` | 原始和局部 Seg 关联的检测索引、框 IoU、掩膜覆盖率、两侧最佳与次佳分差及拒绝原因 |
| `report/parents.csv` | 几何台账每个索引一行，包含来源、类别、深度、有效点、平面、CAD、保持、失败阶段与父层证据。重建后的索引需结合来源读取 |
| `report/summary.json` | 分类别和距离统计，分别列出 CAD 可用、历史保持和扣除保持的数量 |
| `frames/marks.tsv` | 按 M 时的时间、窗口显示帧号和采集时间。窗口可能滞后，核对时间戳，不能假设下一个采集帧与显示帧相同 |
| `frames/frame_*/` | 事件前后原始 RGB、对齐深度、相机 K/D、编码和步长、重力、父掩膜、检测与关键点、决策；有合格子对时含下层和上层掩膜 |
| `frames/trace/` | 压缩 JSONL、每两秒写入文件的状态统计、录制器健康日志。含裁剪回映、GPU 等待、ROI、几何、塔和 GUI 记录 |
| `session.txt`、`config.yaml`、`engines.sha256`、`console.log` | Git 版本、启动参数、模型摘要、设备和进程错误。实际生效的实验环境变量另见 JSONL 会话头 |

异常高框或单块复核尝试（含拒绝）自动触发抓帧，两者共享冷却时间。随后首次出现合格子掩膜对时，即使高框处在冷却期也能补抓。每类自动触发间隔至少 12 秒，单次尽量保留前两帧、当前帧和后两帧。自动写入最多 40 帧，总计最多 48 帧，预留手动抓取空间。队列满时丢弃写入并记录数量。到上限后按 M 仍会写标记。诊断流按约 64 MiB 一段滚动保留最近四段。建议单次采集 1–3 分钟。长时间运行可能覆盖早期日志。窗口断流或无深度时，标记不保证有对应的完整 RGB-D 样本。

### 4. 怎么做对照

| 命令 | 用途 |
| --- | --- |
| `bash scripts/b131.sh baseline` | 在本分支关闭 B131 和 B128 Zoom，运行 B130 算法路径 |
| `bash scripts/b131.sh shadow` | 同帧裁剪、复测，只记录候选，不插入显示层 |
| `bash scripts/b131.sh run` | 启用远景预览，关闭事件采集 |
| `bash scripts/b131.sh debug shadow` | 影子模式并生成一个完整诊断包 |
| `bash scripts/b131.sh debug` | 预览模式并生成一个完整诊断包，现场首选 |
| `bash scripts/b131.sh check` | 运行不依赖 ROS 和 GPU 的 C++ 与 Python 快测 |
| `bash scripts/b131.sh test` | 构建后运行现有 colcon 测试 |
| `bash scripts/b131.sh audit /绝对路径/解压目录 --out /tmp/b131_report` | 离线重算 B130 或 B131 日志，可加 `--start 6430 --end 6600` |

节点默认关闭 B131。启动脚本显式设置 `B128_ZOOM=off`、`B130_STACK=1`、`B130_MATERIAL=1`，并默认 `B128_METRIC_RECT=off`。原 B128 回放默认值不同。对照时锁定同一份输入、模型和全部开关，只改变 `B131_MODE=off|shadow|preview`。可通过 `B131_MODE=shadow bash scripts/b131.sh replay ...` 转发原回放参数。事件包不是连续的 CDR 回放数据。不要拿 debug 采集开销当常态帧率。

### 5. 远景改了什么

全图 Seg 发现红或蓝高框时，用当前掩膜内有效深度和相机焦距筛选 1.5–4 m、估计高度 0.52–0.95 m 的目标。每帧最多对一个区域从原彩色图裁剪重推 Detect 和 Seg，回映到原图后再匹配 384 关键点 ROI。全图无 Seg 时，按低频尝试材质提议，只记诊断。迟到的同步深度允许同帧几何复查，不在几何线程调用 TensorRT。

原始父掩膜保留。即使已有推断格子或开启了材质扫描，也允许复测未经当前 CAD 确认的原始高框。两块子掩膜分别拟合并检查 200 mm 竞争解释、350 mm 接触和整体投影。层缝由原图采样验证，跨度检查使用避开拟合点的另一批深度像素。缺缝时必须有匹配的子对、接触和至少 40 mm 的横向错位证据。无法区分齐平双块与长板时保留未知。复测采用 21 ms 准入、24 ms 结果检查和 4.5 ms 局部协作预算，实际延迟以机器日志为准。

| 常见现象或字段 | 下一步看什么 |
| --- | --- |
| `NO_PARENT` | 看 `b131_proposal`、原始 Seg、深度同步与高框条件 |
| `MASK_COVERAGE`、`NON_MUTUAL` | 检测框是否只框住整摞的半边，或多个框争抢同一掩膜 |
| `NO_PAIR`、`AMBIGUOUS` | 看裁剪位置、局部框、掩膜覆盖和子对是否唯一 |
| `MATERIAL`、`MASK_IOU`、`NO_LAYER_EVIDENCE` | 分别核对颜色支持、整体投影、真实层缝和独立跨度 |
| `BUDGET` | 核对 GPU 等待、几何用时、帧龄与跳过计数 |
| `PREVIEW_QUEUED` | 只说明进入预览候选。继续查 `layer_results` 中的 L1、L2 或去重拒绝 |

新层只允许推断或局部预览，不能凭此输出 L3、整塔认证或执行授权。没有人工真值时，次数统计无法证明准确率提升。

## 0. B54 视觉开发分支（2026-11-28）

本节记录 `B54-slot-geometry` 截至 `d7861a62` 的视觉开发状态，不代表 main、A、C 或正式比赛系统已经集成同等能力。默认运行路径是原有 B53 C++ RGB-D 高精度融合的增量增强版；B54 独立有组织点云分割仍为实验/对照路径。**详细第三方依赖、开源算法出处、实际使用位置及许可证见 [第 9 节](#9-开源项目第三方依赖与算法出处)。**

### B54 实机快速启动

```bash
cd /data/workspace/nvwa_b54
git pull --ff-only
bash scripts/b54_build.sh
bash scripts/b54_camera.sh
```

已经编译时，只需 `bash scripts/b54_camera.sh`。编辑 [configs/bringup/b54_camera.yaml](configs/bringup/b54_camera.yaml) 管理参数，默认 `team_color: blue`；换红方改为 `red`，重启即可。塔顶目标颜色由己方颜色决定，不能从塔基颜色推断。默认 `mode: dual` 保留原高精度深度融合；`compare` 为显式对照；`geometry` 为实验性独立几何。启动不强制运行离线测试。Python 仅用于 B54 启动配置解析、ROS launch、导出和离线工具，实时推理、几何、融合、跟踪、中文 GUI 均为 C++17（TensorRT/CUDA GPU 推理）。

当前默认模型路径已改为仓库内 `models/b54/`；权重为本地部署产物，Git 不自动下载。启动器检查文件可读性和辅助模型的真实 TRT 推理，跨机器需使用兼容 GPU/TensorRT 的 engine。

### B54 低延迟联合视觉（Stone / MEIC / AprilTag）

```bash
bash scripts/b54_all_vision.sh build
bash scripts/b54_all_vision.sh
# 独立终端，采样 20 秒；不打开相机、不终止已有视觉节点
bash scripts/b54_all_vision.sh verify --seconds 20
# 普通 RGB 相机：run 改为 rgb，verify 改为 verify-rgb
```

- 模型统一放在 `models/b54/{box_pose,box_seg,stone,logo}/best.engine`，保持原来的静态 batch=1 FP16 Engine；不需要重新导出。
- Box 保留独立窗口；Stone/Logo/AprilTag 只有一个共享 RGB 预览窗口。普通 RGB 模式只有一个 Stone/Logo 窗口。
- 同尺寸模型共享一次 CPU letterbox/CHW；两个模型使用独立 TensorRT context、non-blocking CUDA stream、各自最新一帧邮箱。几何工作线程不阻塞检测。
- `performance.fast_gpu: true` 启用持久页锁定主机缓冲、固定地址 CUDA Graph，启动预热；Graph 不支持时使用原生 enqueueV3，不回退 CPU。GPU 竞争较大时，`performance.parallel_inference: false` 可做串行对照。两个选项位于 `configs/bringup/b54_aux_vision.yaml`。30 Hz 模式按相机来帧触发，箱体低于配置阈值仍有 15 Hz 辅助降载保护。
- 预览新 RGB 或新检测结果到达时刷新，不人为延迟视频；辅助框最大滞后 50 ms，检测/几何保留原始采集时间戳，不将旧测量冒充当前帧。显示次数可高于唯一相机帧数。
- 五色石只画框，输出相机光学坐标系 X/Y/Z 和距离；球体无固定三维特征对应时不用虚假的四角 PnP，而采用 RGB-D 球面/单目切线锥/已知球径估距。Logo 9 个真实索引点固定不同颜色，使用 PnP 原点投影；PnP 失败时尝试标定后的平面单应投影，仅输出像素中心与主点偏差，不输出假距离。若只剩框中心则明确标记。
- `verify` 采样四模型频率、TRT/GPU Stream/锁等待、采集时间戳至检测耗时、队列等待、覆盖计数以及 GPU 显存峰值/最小余量。两个 GUI 显示调用耗时（imshow + waitKey）均可见；并不代表真实屏幕呈现时间。实际相机 30 Hz，不以重复绘制冒充更高识别帧率。

**开源与技术参考（采用设计原则，未直接复制实现）**

| 参考 | 对应改动 |
| --- | --- |
| [NVIDIA TensorRT 开源 trtexec](https://github.com/NVIDIA/TensorRT/tree/main/samples/trtexec) / [TensorRT 10 性能优化](https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/performance/optimization.html) | 静态 CUDA Graph、独立执行上下文和 Stream、以实测决定并行策略 |
| [CUDA Best Practices](https://docs.nvidia.com/cuda/cuda-c-best-practices-guide/index.html) | 持久页锁定缓冲、异步传输、避免重复同步 |
| [ROS image_pipeline / image_view](https://github.com/ros-perception/image_pipeline) | 图像接收和 GUI 独立、最新画面显示 |
| [Isaac ROS Image Pipeline](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_image_pipeline) / [Humble NITROS](https://developer.nvidia.com/blog/boosting-custom-ros-graphs-using-nvidia-isaac-transport-for-ros/) | 减少跨节点图像复制；本分支保留现有 Humble IPC/SHM，未强制升级 ROS/CUDA 或迁移 NITROS |

用户提供的优化前截图显示 Stone/Logo 约 30–32 Hz，GPU 调用波动约 2–10 ms、显示调用约 6 ms、帧关联滞后 0–33 ms；这是瞬时现场截图，不是 P95 或新版性能结果。本轮的完整 ROS 2 编译、Graph 实机兼容性、并行/串行 A/B 和四模型联合实测尚未验收。建议同一场景稳定运行后分别采样，目标：四个模型各自接近 30 Hz，降低采集→检测 P95 和覆盖数，不能牺牲箱体帧率或显存余量来换取辅助加速。

**实车联合测试（2026-11-28，用户提供 20 秒日志）**：Stone/Logo 各 30.0 Hz，Box Pose/Seg 中位数均 30 FPS，CUDA Graph 开启，辅助输入/检测/几何覆盖计数均 0，锁等待 P95 0 ms；Stone/Logo TRT P95 分别 3.75/3.96 ms，图像时间戳至检测 P95 40.55/40.81 ms；GPU 采样峰值利用率 62%、峰值已用 2214 MiB、最小空闲 5467 MiB、最高 55°C。原验收器因同一个 endpoint 的 DDS 未知名称与已解析名称均被记录而误判，已按 GID 合并名称历史；仍拒绝多个 endpoint、未知-only 或错误节点名、会话不符。新增 stamp-to-aux-input、aux-input-to-detect（steady clock）、dispatch-wait，以分离上游图像年龄与辅助流水线耗时。不将 ROS header stamp 年龄直接等同物理曝光到屏幕延迟，不凭约 33 ms 的差额断言 RealSense 同步是原因。此补丁未改变相机同步或调度，新增指标尚待实机编译与复测。

**第二次联合采样（用户提供日志）**：有效 Stone/Logo 检测记录分别 573/573，拒绝 18/17，成功计数速率 29.1 Hz；Box 双模型仍为 30 FPS。进入辅助流水线前图像年龄 P50/P95 约 33.98/37.47 ms，辅助流水线内部 P95 6.11/6.38 ms。拒绝原因尚未定位；验收器新增 rejection categories 与原始错误示例，不放宽验证条件。GPU 采样峰值利用率 97%，不能将峰值理解成持续饱和；未发现覆盖队列或成功样本中的 GPU 锁等待。下一步先采集拒绝原因，然后在单独相机测试中比较 RGB-only（depth/sync/align 全关）与原 RGB-D（全开）图像时间戳年龄。RealSense [ROS wrapper 文档](https://dev.realsenseai.com/docs/ros2-wrapper/) 及 [上游 D455 延迟讨论 #2843](https://github.com/realsenseai/realsense-ros/issues/2843) 说明对齐/点云滤波可能隐式要求同步；仅关闭 enable_sync 不保证解除等待。保留当前生产 RGB-D 配置与四模型架构，未改动时间戳或伪造深度；物理曝光延迟需独立测量。

**用户补充的实机 A/B 结果**：完整 ROS C++ 编译通过（1min42s）；RTX 5070 Laptop / CUDA 12 / TRT 10.13 上 Graph active=true。Graph OFF 串行每轮 6.77 ms、Graph ON 串行 6.07 ms、Graph ON 并行 4.68 ms（相对首组减少约31%）；保留并行与 Graph 默认开启。该数据为用户提供的实验结果，非本补丁重新测试。

**准入和相机时序诊断**：`performance.gpu_admission_ms: 10`（整数 0–20 ms，可修改后重启）只控制每模型 host flock 等待，不是 CUDA GPU 排队超时。Stone/Logo 锁路径不同；97% GPU 峰值不能证明锁超时，旧 18/17 拒绝仍需原始错误分类证实。显式 GPU_ADMISSION_TIMEOUT 单独统计 admission_skipped，不计作成功 GPU 证据；后端完整性与帧交付分开报告，任一失败仍返回非零。其他异常不忽略。保持原始时间戳与 RGB-D 配置。

```bash
bash scripts/b54_all_vision.sh verify --seconds 20
bash scripts/b54_all_vision.sh camera-probe --seconds 20
# ROS_DOMAIN_ID 按 b54_camera.yaml 设置（当前默认 21）
ROS_DOMAIN_ID=21 ros2 param list /br/wrist | grep -E 'global_time|sync|align|queue'
```

探针订阅 CameraInfo 和可用的 RealSense metadata（不订阅全图）；输出 header 年龄、帧间隔、metadata 时钟域/原始字段，不将不同单位或时钟的字段直接相减。D400 Global Time 通常默认开启（[RealSense #2963](https://github.com/realsenseai/realsense-ros/issues/2963)），关闭时 wrapper 也可能映射硬件时间。重启后年龄稳定或变化均不足以判定真实曝光延迟。需相同配置/光照下重复采样、对照 RGB-only 与 RGB-D，必要时通过外部 LED/高速录像测量物理延迟。探针与本次 C++ 准入修改尚待实机复测。

### B54 塔顶最短翻转策略（诊断，不授权动作）

原来只保留红轴与竖直的夹角，无法区分双色朝上时目标色面在车体哪一侧。现在两条现有颜色证据路径均保留有符号三维红轴；蓝轴取反。每个 track 除原有类别/方向共识外，要求最近连续至少3次三维轴一致（10°以内、间隔不超过250ms）；当前缺失、方向冲突、身份丢失则清除历史。目标来自 team_color，不根据塔基颜色推断。

| 当前情况 | 输出 |
|---|---|
| 正确纯色朝上 | KEEP，0°，不翻转；是否放平仍独立复核 |
| 双色朝上 | QUARTER_TURN；目标色面法向 n 与 up 夹角 θ，旋转轴 n×up 归一化，按右手定则正向转 θ；平放时约90° |
| 错误纯色朝上 | HALF_TURN；约180°，从当前非推断200mm CAD 的真实侧面轴生成两组正反候选，检查目标色面旋转后的残差≤5° |
| 三维方向未知、矛盾、倾斜超过5°（待翻转场景）、缺可靠180°侧轴 | UNKNOWN，不建议具体旋转轴 |

车体坐标采用 REP-103：X前、Y左、Z上。每个几何帧最多查询一次采集时刻 camera optical → base_link TF，超时0，禁止取最新TF或等待。仅当假设光学竖直与车体+Z一致至5°才输出车体坐标，否则标明相机光学坐标（X右、Y下、Z前）；现有水平假设仍非实测重力。对斜放塔顶输出实测斜轴，不四舍五入成 X/Y。默认180°按与车体X轴的绝对对齐程度排序，正反均保留；只是几何候选排序，不是机械臂最短时间解。无实际关节状态/速度、夹爪外参、IK、碰撞和安全抬升数据不能保证最优执行路径。

默认配置兼容原 YAML，不需改文件；可选在 geometry: 下加入：

```yaml
  flip_base_frame: base_link
  flip_preferred_axis: x  # x 或 y，按已标定夹爪优先旋转轴选择
```

运行 `bash scripts/b54_all_vision.sh build` 后照常启动，原 Box 窗口显示角度、车体/相机轴向量、目标色面所在侧和180°候选数；原辅助窗口、模型、GPU调度保持不变。详细每塔证据：

```bash
ROS_DOMAIN_ID=21 ros2 topic echo /br/diagnostics/b53_task_preview --once
```

字段：flip_red_axis、flip_axis_frames、flip_plan_frame、flip_base_valid、flip_target_color、flip_action、flip_angle_deg、flip_axis、flip_target_side、flip_option_count、flip_option_N_axis/deg/residual_deg、flip_execution_authorized=false。多塔未选定仍不自动执行，正式 TopFlipPlan 消息、C 线任务门控和控制接口不改。新增 CTest nvwa_local_top_flip_tests；独立 C++17/Eigen 核心算法复现测试通过（红蓝双目标、四向/斜向、180°候选、光学转换、拒绝缺失/冲突/倾斜）。ROS TF 接线、完整编译和 D455 实拍尚待本机验收。

### B54 塔顶最短翻转方向（只读实机诊断）

车体 REP103：+X 前、+Y 左、+Z 上。目标纯色轴 n 指向目标颜色外法向，u 为车体 +Z（只有采集时间的 TF 可用且与水平观测一致时才使用）。当前纯色正确且偏角≤5°：KEEP；双色朝上且接近水平：绕 n×u 的归一化轴旋转实际夹角（约90°）；错误纯色朝上：枚举实测立方体两条水平边轴的正负方向，180° 候选按首选抓取轴对齐、预测残差排序，近似等价时保持上一帧合法方向。无实测侧轴、明显倾斜、颜色矛盾或 TF 不可用时不伪造车体方向。

| 目标颜色纯面当前位置 | 右手旋转轴 | 原上表面初始运动 |
|---|---|---|
| 前 +X | -Y | 后 |
| 后 -X | +Y | 前 |
| 左 +Y | +X | 右 |
| 右 -Y | -X | 左 |

斜向目标保留真实连续轴，并显示八方位文字，不将实际轴量化为车体轴。180° 正负方向几何终态相同，运动路径不同；默认优先 X 轴，已有环境变量 B54_FLIP_PREFERRED_AXIS=y 可改为 Y（只影响几何排序，不代表机械最短时间）。缺机械臂关节状态、夹具约束、碰撞和执行耗时模型，不能保证实际最快动作；不假设腕部能旋转。所有结果 execution_authorized=false，不接管 STM32。真实操作仍需抓取、抬升、可达性及碰撞校验、放置后重新观测。

Box 侧栏显示原上表面向哪边翻、正角度对应右手轴。诊断话题 /br/diagnostics/b53_task_preview 输出 flip_action、flip_angle_deg、flip_axis、flip_upper_motion、flip_target_face_direction、flip_residual_deg、每个候选的轴/残差/对齐度，及 flip_base_valid。无 TF 时仅允许相机局部轴诊断，不标成车体方向。默认沿用现有多帧确认与新鲜度门控。

```bash
bash scripts/b54_all_vision.sh build
bash scripts/b54_all_vision.sh
# 另一个终端
ROS_DOMAIN_ID=21 ros2 topic echo /br/diagnostics/b53_task_preview
```

新增 C++ 方向回归测试；本补丁未在真实机械机构上执行，也未验证实际动作耗时。

### B54 单相机专项优化

完整任务书：[B54 单相机视觉精进任务书](docs/B54_SINGLE_CAMERA_TASKBOOK.md)。不引入第二台相机，不改模型、CUDA Graph 或窗口布局。

本阶段完成源码级生命周期解耦、Box RGB-D 帧包早绑定、三方联合匹配、辅助模型早绑定、联合模式动态标定 epoch、候选预算/失败原因统计及主候选公平排序。保持12ms同步和24ms/8候选主几何预算。独立 C++17 匹配及公平调度测试通过；完整 ROS/CUDA 编译待实机。几何内部仍使用原有诊断画布；统一跨模型唯一冻结帧包、显式静态标定、跟踪运动补偿、整塔与原塔绑定仍按任务书执行。

```bash
bash scripts/b54_all_vision.sh build
bash scripts/b54_all_vision.sh
# 另开终端
bash scripts/b54_all_vision.sh geometry-audit --seconds 30 --expect-render 1
# 停止 GUI 联合程序后
B54_HEADLESS=1 bash scripts/b54_all_vision.sh
# 另开终端
bash scripts/b54_all_vision.sh geometry-audit --seconds 30 --expect-render 0
```

无窗口模式仍保留相机、Box/Stone/Logo、AprilTag 检测和通信接收，关闭预览窗口与 SHM。需重新构建验证；LIFECYCLE_PASS 只确认采样期间独立运行、无新增几何异常及存在有效同步，不等于几何精度通过。

### B54 单相机运动补偿与滤波（诊断）

Box 几何按 RGB 采集时间查询 camera→odom（零等待），仅将关联中心变换至 odom，保留光学 CAD 与车体翻转语义。默认开启；缺失 TF 自动降级光学局部跟踪，切换/跳变/时间异常重置身份共识。Odom 关联采用60–85mm质量门限、颜色/尺寸冲突检查及双向唯一匹配，暂禁用旧像素 ROI 恢复提示。常速度 Kalman 单独输出非推断 CAD 的当前估计、速度和位置方差，未参与类别、关联或执行。两个独立 C++17 回归已通过；ROS/CUDA 完整编译及真实运动测试待验收。

```bash
bash scripts/b54_all_vision.sh build
bash scripts/b54_all_vision.sh
# 有 odom TF 的实车，另一个终端采样
bash scripts/b54_all_vision.sh geometry-audit --seconds 30 --expect-render 1 --expect-track-reference ODOM
# 只有相机时，不要求 ODOM 或滤波输出
bash scripts/b54_all_vision.sh geometry-audit --seconds 30 --expect-render 1
# 停止程序后做同场景对照：强制局部模式
B54_TRACK_USE_ODOM=0 bash scripts/b54_all_vision.sh
```

有可靠非推断 CAD 时可追加 `--require-filter`，该开关只检查采样期间存在估计，不认证实际精度。跟踪参考系、epoch、重置原因和滤波计数均在诊断中报告。物理遮挡不输出假测量。详见单相机任务书。

### B54 当前相机 ROI 重投影与局部颜色证据

Odom 模式使用最近非推断 CAD 八角点的逆变换和当前 K/D 投影恢复补检 ROI，不重用旧像素框；仍须用当前 RGB-D 重新拟合。旧证据有效期、面积去重和7ms/24ms预算不变。新增 `track_projected_roi_hints`（候选提示数，不是恢复成功数）。

局部深红、深蓝识别结合 HSV 与实际通道差值，只在物理支持区域内放宽暗色阈值。纯色后备需独立 BASE 物理证据。透视矫正双色面及 CAD 深度后备均增加横向条带连续性要求，原350mm否决、200mm几何和双色门禁保留。新增颜色来源、样本数、红蓝比例诊断。不修改全局颜色阈值、YOLO、TensorRT 或窗口。独立 C++17 颜色/ROI、原运动补偿与滤波测试通过；完整 OpenCV/Eigen、ROS/CUDA 和现场遮挡召回、识别精度、性能仍需验收。

### B54 多塔顶局部翻转目标锁定

主提示优先接受同一锁定 Track 的当前有效几何动作；自动模式计划未就绪时，独立的唯一可见物理塔顶颜色共识可给出局部0/90/180°提示，不绑定操作目标、不输出旧旋转轴。唯一物理塔顶且计划有效时自动锁定；多个塔顶从开始同时出现时不自动挑选。物料行优先显示选中及其他物理塔顶的 Track ID 和各自的局部动作。旧全局任务门禁不变，正式比赛塔号仍未绑定。

```bash
# 视觉运行期间另一个终端（ROS_DOMAIN_ID 与 b54_camera.yaml 一致）
source /opt/ros/humble/setup.bash
source /data/workspace/nvwa_b54/install/setup.bash
export ROS_DOMAIN_ID=21
ros2 node list
# 示例 ID 22，请替换为窗口实际 Track ID
ros2 param set /br_tensorrt_box_pipeline preview_flip_track_id 22
# 解除手动选择并重新允许唯一目标自动选择
ros2 param set /br_tensorrt_box_pipeline preview_flip_track_id 0
ros2 param set /br_tensorrt_box_pipeline preview_flip_rearm "$(date +%s)"
bash scripts/b54_all_vision.sh geometry-audit --seconds 30 --expect-render 1 --expect-flip-track 22
```

最后一行应使用当前实际锁定的 ID，并在重新选择之前采样。已锁目标消失、身份冲突、色轴或计划失效时严格计划立即变 UNKNOWN。自动锁连续缺失250ms后释放，只允许唯一当前有效计划重新绑定；显式手动ID需要重新选择。局部颜色共识要求连续3帧且跨度≥60ms、相邻框 IoU≥0.50，多个候选或方向冲突立即撤销，不要求 Track ID 不变。连续3帧且跨度≥60ms的动作确认叠加原方向与轴稳定门禁；这是工程初始值。完整编译与真实静止/移动、多目标和遮挡测试待验收。局部判断不等于正式塔位、机械最快方案或执行授权。

### B54 塔顶局部颜色提示滞回

自动单塔预览增加独立5次观测/200ms窗口：首次3票且≥60ms，新方向4票且≥90ms（仅最后同向确认之后的反向票）。一两次缺证据、假多候选或颜色冲突不直接反转主提示，灰色显示“上一确认结果 · 复核中”，标明历史年龄、非当前，含传输时间最长250ms；当前有效同向证据恢复后可立即恢复局部提示。不同区域、时间异常、标定/参考系重置及手动选目标均清理历史。严格几何计划和执行门禁不变。新增 `flip_display_state/action/age_ns/votes` 及 audit 动作切换次数。独立 C++17 回归通过；完整 ROS/CUDA 编译与真实相机稳定性仍待测试。上述时间为工程初值，不是实车最优参数。

### B54 塔顶局部空间关联

自动颜色提示已确认后，根据相邻 ROI IoU≥0.50、中位深度差≤120mm、双方有 CAD 边长时差≤45mm 匹配当前物理塔顶；只有唯一匹配时才能忽略其他候选。初始多目标或同区域歧义不任意选取；只有另一区域的候选时保留非当前历史，最多250ms，然后重新确认。严格计划只有与当前显示关联 ID、动作一致时才可覆盖局部提示。手动 ID 与全局任务门禁保持原语义。阈值为初始工程值，不是实测最优；新增 `flip_display_association`、`flip_display_candidate_count`、采样 CURRENT 占比。独立 C++17 空间关联与原滞回测试通过，完整 ROS/CUDA 构建及现场验证待完成。

### B54 塔位姿与正面识别

从本帧可信物理接触链计算各塔最低可见塔基底面中心（完整三层时才对应整塔底面），光学 XYZ 单位米，四元数为塔底坐标系到光学系，RPY 基于水平假设的 x右/y前/z上参考。正方形偏航仅模90°可观测。Debug 显示主要塔的XYZ毫米、RPY角度及单面/多面深度或融合来源。诊断行 b54/tower_pose/N 在 /br/diagnostics/b53_task_preview 中；N为当帧候选序号，非正式塔号。

深度 CAD 为主，已有同帧 Pose 八个原始索引关键点有≥5个时 EPNP+迭代；否则或冲突时尝试同一可见面的四点 IPPE 双解。独立深度中心/轴一致性门禁45mm/12°、重投影 RMS≤6px、单点≤12px，融合权重75%深度/25%视觉。歧义或 PnP 失败保留当前深度，不伪造融合。未完整观测底面只提供最低可见底面，不授权执行。

常规 CAD 失败且仅有一张高支持深度平面时，允许一次有界的 RGB-D 正面后备：同帧 Pose 四角射线与深度平面求交，检查边长、直角、四边实际点云支持、16格内部覆盖及 CAD 覆盖率。最多2次，每次启动前检查原几何预算。保留物理尺寸否决及双色身份/方向门禁；只见纯色且无独立双色证据仍不能确认塔顶方向。前面支持恢复的中心与 PnP 共享 RGB 角点，不是独立误差标定。新增 CTest nvwa_preview_tower_pose_tests（未运行），Python OpenCV 合成正面/斜面 IPPE 双解测试已执行；ROS/CUDA 完整编译、真实精度、耗时及召回均待实机。

### B54 塔位姿稳定性

深度 CAD 允许小幅测量非正交误差，位姿入口用有界 SVD 投影到合法旋转矩阵，拒绝反射及严重畸变。深度/PnP 的原一致性门禁不变，融合权重按深度覆盖率、单面/多面、重投影及空间一致性调整，普通 PnP 为5%～40%，共享 RGB 四角的正面恢复限制在15%以内。仅相邻可信350mm塔基的中心横向及高度误差≤25mm、姿态差≤5°时，用15%上层朝向辅助，底层参考点位置不变；塔顶不参与塔基朝向平均。

当前观测有效且底层Track和层数不变、间隔≤120ms、位置变化≤35mm、姿态差≤6°时，Debug 使用自适应低通抑制小抖动，超过门限直接使用新测量。缺帧、换目标、标定/参考系重置清除历史；显示偏航选最近90°等价分支。原始每塔位姿及 XYZ/RPY 诊断保留，新增 tower_pose_display_xyz_mm / tower_pose_display_rpy_deg、tower_pose_pnp_weight、tower_pose_aligned_bases。不是实际误差协方差或执行认证。新增回归源码，完整 C++/ROS/CUDA 构建及实机验收待运行。

### B54 正面 Seg 轮廓后备

仅当普通 CAD 与原 Pose 四角后备均未恢复有效 CAD、当前为单个主深度平面、原始 Seg mask 未经合成恢复时，新增第三条路径：凸包四边形、轮廓凸实率≥94%、与原 mask IoU≥91%、远离图像边界，四条射线与当前深度平面求交，并用200/350mm边长、实际点云四边支持、16格覆盖及 CAD 表面覆盖独立检查。普通两面/三面拟合及已成功的单面路径不变；不将 mask 角点冒充 PnP 索引关键点，不放宽双色身份和尺寸否决。每帧最多新增2个实例尝试，启动前检查21ms几何预算（非硬实时耗时保证）；诊断 front_mask_attempts/front_mask_recovered，实例来源 FRONT_MASK_DEPTH。Python OpenCV 等价轮廓与射线投影测试通过18个合成场景（200/350mm、0/5/15°、0.8/1.2/2.0m）及孔洞/遮挡拒绝；新增 C++ 测试尚未编译运行，实际深度覆盖、ROS/CUDA、真实召回与性能仍需实机验收。

### B54 正面 RGB 边缘精修

仅在原始 Seg 单面后备中使用未缩放、未绘制的同步彩色帧。沿四条候选边每边24处采样，沿法向±6px搜索颜色梯度，二次插值估计亚像素边缘，Huber直线拟合与相邻直线求交；弱边缘、竞争边缘、边界裁切或支持不足时保持原始结果。精修四角仍使用原深度平面射线求交，并执行原有200/350mm尺寸、点云覆盖、四边支持、双色身份门限，不填造深度。已有有效后备时只允许同一尺寸、中心变化≤15mm且覆盖率下降≤0.02的精修结果；两面/三面和此前成功的普通CAD、Pose后备路径不变。每帧最多2次精修，启动前检查20ms几何预算，非硬实时保证。新增实例诊断 front_rgb_recovery、帧级 front_rgb_attempts/front_rgb_recovered 和审计 frontal_rgb_refinement_samples。Python OpenCV 等价算法通过25组平移种子（横纵各-4/-2/0/2/4px）合成矩形角点误差小于1px，弱边缘、截断、缺边3组拒绝通过；新增C++回归用例尚未编译运行，实机D455精度、召回、耗时及ROS/CUDA完整构建仍待验证。

### B54 塔顶识别与可见面连续性修复

2026-11-29：原始 Pose/Seg 类别仅为候选，正面 Pose 四角后备按同一当前点云分别验证200/350mm，尺寸冲突拒绝；已通过的原始CAD和Seg后备不再被RGB精修替换。真实200mm尺寸支持及独立双色结构优先于错误网络类别；不再由双色证据反向提高尺寸质量，350mm否决仍生效。新增基于当前CAD可见表面深度覆盖（4x4格至少12格、每象限至少2格）的密集RGB双色后备，仅在原始mask、未推断CAD、已有尺寸认证、旧颜色路径不足且预算允许时使用。无真实深度支持、纯色或颜色轴冲突不能产生新有效方向。

RANSAC原始平面数保留在实例 planes，另增加 supported_faces（有真实三面角点及至少两条交线为3、有效交线为2、受支持单面为1）；单面后备允许88%点云占比的主平面，即使存在少量残余平面。PnP独立融合权重由质量和一致性驱动，不再按单面/多面硬切换；同一底层Track的预览滤波不因上层数量闪动而重置。汇总 tower_pose_depth_planes_raw 为当前支持面数，tower_pose_depth_planes 为仅供预览的三连续帧防抖模式；不用于认证或执行。

新增三组C++回归源码；独立复制核心分类函数与模式滤波逻辑的本地C++17 smoke测试79项断言通过，不等同于完整仓库测试。当前无法连接真实D455或完整构建ROS/CUDA/OpenCV C++，实际召回、精度、帧率和新RGB颜色路径待实机验证。

### B54 仰视、遮挡与反光场景专项

2026-11-29 实测反馈：低机位仰视时塔顶可见部分较少、反光明显；350mm蓝块存在暗光/反光未知像素；底层出画时整塔底部位姿待测。新增已具备物理尺寸证据的蓝/红塔基色度后备（Pose、Seg及当前有效色度一致才接受），200mm已验证CAD表面的部分双色条带后备（至少3/4横向采样带两侧颜色支持一致、无反向冲突），不放宽尺寸否决、不以纯色或缺失深度确认TOP。新增独立可见层锚点 XYZ/RPY，底层未测时不冒充整塔底部位姿；审计新增实例颜色来源、方向原因与TOP缺失证据。新增C++回归源码，实机精度/完整ROS与CUDA编译待验收。

后续数据集采集待办（暂不修改当前训练）：低机位向上看、塔顶被上层塔基部分遮挡、底层近距离出画、顶灯强反光与暗蓝材质、不同距离与观察角度，以及相邻塔体遮挡。待新TOP模型训练结束后，单独比较旧/新权重，在相同几何代码和相同场景下记录逐类召回、误检与融合帧率。B54当前Pose接口必须为三类、8关键点、31通道；单类TOP权重不能直接替换现有三类Pose engine。

### B54 历史最佳与 ICG/ViSP 联合优化实验

- 用户认可的源码基准：分支 `B54-historical-best-20261129`，提交 `1974f77f6797a6092ff56c91b96416e8754a0dd8`。该分支保留，不随 B54 开发更新。模型、相机本地配置及其他 Git 忽略文件需要另行备份。
- 参考 DLR [ICG/M3T](https://github.com/DLR-RM/3DObjectTracking) 的区域与深度残差联合优化，以及 [ViSP](https://github.com/lagadic/visp) moving-edge 的法向对应搜索；近距有效深度门限参考 RealSense 的有效测距与边缘质量原则。这里是独立轻量实现，未引入这些库或复制上游源码，也未引入 FoundationPose。
- 默认保持历史最佳行为。运行 `B54_EXPERIMENTAL_JOINT_TOP=1 bash scripts/b54_all_vision.sh` 启用实验。不改模型、传感器配置、RGB/深度采集线程或 A/C 线。
- 第一阶段仅修正已认证、原始实例 mask 支持、未裁切的近距离 TOP200 的 XYZ 平移，保留现有点云姿态旋转；不是完整 SE(3) 联合跟踪。对 CAD 凸包可见外轮廓每边采样12点，±8px 法向搜索；要求 RGB 对比度、mask 边界及当前邻近真实深度一致，至少3条边各7个匹配。暂采用保守的0.35m光学表面深度门限，非标定后的D455绝对误差界限。
- 采用原始分辨率重投影雅可比与深度点到可见面的残差，2次鲁棒加权迭代。最大平移8mm、Z修正3mm、轮廓残差至少改善20%、深度RMS增加不超过0.5mm、覆盖率不下降超过0.01且仍不低于0.78，否则保持原位姿。每帧最多一次尝试，18ms前启动、24ms前接纳，不是硬实时保证。
- 独立 Python/OpenCV 等价数值验证：三组合成正面图像，轮廓RMS 3.354→0.521、3.354→0.345、3.082→0.255 px；无对比边缘及无效深度拒绝。新增 C++ 回归源码，但完整 C++/ROS/CUDA 构建和真机测试尚未运行。这些合成数据不能代表实机精度。
- 通过 geometry-audit 对比 `joint_top_enabled`、`joint_top_attempts`、`joint_top_refined`、`joint_top_rgb_before_px`、`joint_top_rgb_after_px`、`joint_top_depth_before_mm`、`joint_top_depth_after_mm` 与原有 FPS、帧龄和塔顶状态。实际指标未验证前不改变默认算法。

### B54 显示 Kalman 与 P0 抖动量化

- 当前默认开启 `B54_DISPLAY_KALMAN=1`（设为 0 关闭），仅改变 Debug 的框、Pose 关键点、当前已拟合 CAD 的投影、受支持的实测角点及整塔绘制边界。原始检测、分类、点云、几何尺寸认证、塔层关联、PnP、方向和原有执行接口不使用滤波结果。Seg 原始掩膜不做时域混合。二维滤波为独立常速度位置/速度 KF，按观测置信度设置噪声；三维旋转采用立方体对称性对齐后的局部角误差 KF，并非完整 SE(3) EKF。120ms 以上间隔、歧义匹配、目标尺寸冲突、快速位移和缺失观测重置相应状态。无当前观测不新增历史点。参数为初始工程值。
- 二维实际 C++17 回归（头文件 blob SHA 3627733d81a14f56050ac4828b9e1a1add03bf3f）：合成静止序列 box RMS 3.29633→0.940416 px，keypoint RMS 5.75857→1.24054 px；匀速、突变、丢失、间隔、低置信度、目标顺序变化和歧义断言通过。新增三维 C++ 回归源码，完整 ROS/CUDA/Eigen 构建与 D455 实测尚未运行。
- 开启独立逐完成采集帧审计：`B54_JITTER_AUDIT=1 B54_DISPLAY_KALMAN=1 bash scripts/b54_all_vision.sh`。保持联合 TOP 实验开关一致。普通任务摘要约10Hz，不作为本轮逐帧统计依据。
- 另一终端 source ROS Humble，设置与 bringup YAML 一致的 ROS_DOMAIN_ID（默认21），运行 `ros2 bag record -o b54_jitter_baseline /br/diagnostics/b54_jitter`，静止采样至少10秒后 Ctrl+C。离线运行 `/usr/bin/python3 scripts/b54_jitter_audit.py b54_jitter_baseline --json b54_jitter_baseline.json`；脚本另支持 `--self-test`。
- 审计输出：已关联且有效的 Pose 每个关键点原始/滤波像素坐标及连续帧位移的 x/y 标准差；同一底层 track 的层数变化率；组装歧义尝试率及有组装尝试帧的歧义比例；整塔输出消失/恢复次数；同一底层 track、层数不变、未推断 CAD 包围盒中心的相邻采集 P95 位移（mm）。缺帧/标定或参考系 epoch 变化不计入相邻帧统计。当前仅记录诊断 bag，不包含 RGB-D 原图，不能用于重新运行几何算法。歧义比例不是 dropout 比例。
- P1 暂未改变 ambiguous 丢弃条件，待真实 P0 统计确认后再做带当前证据的降级、迟滞和离散投票。历史候选如需保持，应单独标注为非当前测量，绝不自动认证或执行。

### 已有验证及边界

| 证据 | 结果 | 范围 |
| --- | --- | --- |
| 用户实拍（2026-11-28，更新目标颜色前） | RGB/Pose/Seg/深度融合各 30 FPS；深度计算显示 10.3 ms；B-B-T 3/3；局部方向 5/5，蓝上 | 单场景截图，非全场景准确率或延迟分布 |
| 用户提供的独立代码审查（截至 d7861a62） | native geometry、preview top orientation、weighted fusion、physical rules 四组 C++ 测试 PASS；bringup 配置 3 例 PASS | x86 / OpenCV 4.5.4 / CPU，转述审查结果，非本次重新运行 |
| 审查者合成探针 | 水平顶面参与装配：3 层，htop=1，红/蓝 dcolor=0/2 | 合成数据，不是正式 DIRECT_TOP_FACE |
| 审查者合成基准 | 60 组件场景约 2.86 ms/frame（约 350 FPS） | 独立几何核，非完整双模型链路 |

历史 Python 回放 P95 约 215 ms 与独立 C++ 合成基准并非同一工作负载，不能直接据此计算整机加速倍数。当前仍缺真实重力/TF 验证、正式世界模型证据接线、长时多视角跟踪及实机操作闭环。局部翻转建议始终只读，不是机械臂执行授权。以下原始全仓库状态说明保留；其中对 BR GPU 尚未验收的描述指完整系统/全面验收，不否定上述 B54 单场景实拍。

## 1. 当前实现范围（务必先读）

| 组件 | 源码状态 | 不能误认为已验证的事情 |
| --- | --- | --- |
| BR YOLO11n-Pose → TensorRT | C++17 推理节点及 FP16 导出脚本已有 | 真机 GPU/Engine 实测、精度未验收 |
| BR RGB-D + USB | 两套 YAML、多相机选择器已有 | Azure、D455 SDK 驱动和相机外参需要实机配置 |
| RGB-D PnP 几何融合 | 初步 C++17 实现 | 八角点对称歧义/深度实测误差仍需测量 |
| V3 八塔 | 候选追踪、保守三维完整证据门槛、规则核验、变化事件已有 | **完整层测量生产者还需要实物数据；布尔证据绝不能伪造** |
| BR 修塔 | 电控序号反馈 + 修复后 3 帧视觉复核 + 超时拒绝已写 | 完整 BehaviorTree.CPP 调度和真实 STM32 协议还未实测 |
| BR 5ms USART | 帧头四字节 M E I C，无 CRC，200Hz 结构体发送及接收解析 | 你旧包缺失 TRT/include/types.h；实际 ReceiveData 字段待一致化 |
| TR Intel | C++17 OpenVINO Detect、V4L2 摄像头、模型导出已有 | 实际 Intel OpenVINO Runtime + TR 模型验证未完成 |
| 导航 | 部分 Point-LIO / 地图 / Nav2 适配 | 真实场地几何、坡道台阶、全局定位与唯一速度仲裁未完成 |

**代码存在、CI 通过、实机可用是三个不同的状态。** 未经真实相机、TF、运动控制和电控反馈验证，禁止开启自动物理操作。

## 2. 实际工程目录

```text
nvwa/
├── nvwa_interfaces/                  # ROS 2 自定义 msg/action
├── nvwa_common/                      # 可测试 C++17 几何/规则/跟踪/修塔校验
├── nvwa_usb_camera/                  # 通用 C++17 V4L2 相机
├── nvwa_br/
│   ├── nvwa_br_camera_flex/          # 双 RGB-D 或单 RGB-D + 多 USB
│   ├── nvwa_br_tensorrt/             # BR NVIDIA 推理
│   ├── nvwa_br_pose_fusion/          # 单目 PnP + RGB-D 位姿
│   ├── nvwa_br_top_face/             # 顶面视觉候选（注意不等于纯色向上）
│   ├── nvwa_br_world/                # 长期塔位、构件候选
│   ├── nvwa_br_evidence/             # 实测塔层与颜色完整证据筛选
│   ├── nvwa_br_verifier/             # 官方规则校验与多帧一致
│   ├── nvwa_br_monitor/              # 已建塔参考、变化事件
│   ├── nvwa_br_meic_logo/            # BR 观察 TR 上的 MEIC LOGO
│   ├── nvwa_br_tr_observer/          # BR 被动读取 TR 可见库存/灯态（不发指令）
│   ├── nvwa_br_mission/              # Nav2 所有权、驻停、修塔监督
│   ├── nvwa_br_usart/                # 唯一主串口，SendData/ReceiveData 映射
│   ├── nvwa_br_serial/               # 历史串口包，不得与 usart 同时占设备
│   └── nvwa_field_tools/             # 场地先验地图工具
├── nvwa_tr/nvwa_tr_openvino/         # TR Intel CPU 检测
├── configs/cameras/                 # 双 RGB-D / RGB-D+USB 两套配置
├── configs/deployment/              # br.env.example、tr.env.example
├── models/br/tower_pose/            # best.engine
├── models/tr/vision/                # model.xml + model.bin
├── field/                           # V3 场地、塔结构规则（未经核实禁止 approved）
├── deployment/systemd/              # 独立用户服务
├── scripts/                         # 构建、模型导出、启动、诊断、停止
├── docs/                            # 校准、架构、协议、故障与状态
└── research/                        # 仅供对照的 R7/R8 历史实现
```

## 3. 首次使用：先拉取，再构建

在 **BR 小电脑（NVIDIA）** 执行：

```bash
cd /data/workspace/nvwa
git pull --ff-only
source /opt/ros/humble/setup.bash
./scripts/check_hardware.sh br
./scripts/build.sh br
cp -n configs/deployment/br.env.example configs/deployment/br.env
```

BR 的模型权重在有 NVIDIA GPU 和 Ultralytics CLI 的导出环境转换，使用官方接口 FP16：

```bash
./scripts/export_br_fp16.sh /path/to/your/tower/best.pt
# 结果：models/br/tower_pose/best.engine
```

只有**真实**相机驱动已经发布配置文件声明的 RGB、CameraInfo 和 aligned-depth，并且完成 TF 后，再运行：

```bash
./scripts/run_br.sh vision
```

选择相机布局，在 `configs/deployment/br.env` 中设置 `NVWA_BR_CAMERA_PROFILE=dual_rgbd` 或 `rgbd_multi_usb`。第一套默认 Azure Kinect + D455，第二套可以添加多个 USB 相机；编辑对应 YAML 添加独立 ID、光学 frame、相机话题。**CameraFlex 是视觉输入切换器，不是 Azure/D455 厂商驱动。**

在 **TR Intel 小电脑** 执行：

```bash
cd /data/workspace/nvwa
git pull --ff-only
source /opt/ros/humble/setup.bash
./scripts/check_hardware.sh tr
./scripts/build.sh tr
cp -n configs/deployment/tr.env.example configs/deployment/tr.env
```

TR 使用单独训练的 YOLO11 Detect 模型，经官方导出后将 `model.xml`、`model.bin` 放到 `models/tr/vision/`。开发导出环境运行：

```bash
./scripts/export_tr_openvino.sh /path/to/TR/detector.pt
# 结果：models/tr/vision/model.xml + model.bin
./scripts/run_tr.sh
```

TR 独立发布 `/tr/vision/detections`，默认 OpenVINO `CPU`，不发布底盘控制指令。**不要给 Intel TR 安装 TensorRT，也不要把 BR 的八关键点 Pose 模型当成 TR Detect。**

## 4. 标定 Azure Kinect / D455（必须做）

你已经会 USB 相机内参标定。对两个 RGB-D 相机还需：①核对各自 SDK 的出厂 RGB/Depth 内参、深度尺度；②用设备内部标定实现 Depth→Color 对齐；③测量和优化到 BR `base_link` 的安装外参；④如果 D455 装在机械臂腕部，使用编码器 + 运动学 + 多姿态手眼标定得到 `wrist_link → d455` 固定外参，再用实时动态 TF 得到相机在底盘的位置；⑤标定后使用独立板子检验实测 6DoF 误差，不能只看重投影误差。

**完整逐步教程： [Azure Kinect 与 RealSense D455 标定](docs/CALIBRATION_AZURE_D455.md)**。请严格区分 RGB/Depth 对齐、单台相机内参和相机安装外参。若缺一项，RGB-D 精确位姿必须降级或拒绝。

## 5. BR 视觉、八塔和修塔流程

```text
原始传感器（各自时间戳、内参、TF）
  → TensorRT YOLO11-Pose / 8 角点
  → PnP + 同一台 RGB-D 的对齐深度几何
  → /br/vision/cuboid_poses
  → /br/world/tower_candidates（不可信候选）
  → /br/vision/full_tower_layers（需要真实三维完整观测生产者）
  → br_evidence_gate（层高、支撑、测量来源、RGB-D、顶面纯色向上）
  → /br/world/tower_verification_evidence
  → br_tower_verifier（V3 规则表、多帧一致）
  → /br/tower/observed（verified=true）
  → tower_monitor（与已建塔参考比较）→ /br/tower/events
  → event_dispatcher（Nav2 取消 ACK → 真实电控 STOP_HOLD ACK）
  → br_repair_manager（REPAIR_TOWER 操作请求）
  → /br/controller/command → MEIC USART → STM32
  → ReceiveData → /br/controller/feedback
  → 真实完成、物理反馈 + 修复后 3 帧同塔视觉核验
  → /br/mission/ack → 原任务从当前位置重新规划
```

特别注意：`top200` 识别类别、`RED_LEFT` / `RED_RIGHT` 图像方向，**都不是** V3 的实际 `RED_UP` / `BLUE_UP` 纯色朝上证明。完整测量的构件中心、层间支撑和顶面法向来自真实几何，不能由一个 2D bbox 推断后伪装成实测。

只有 `field/tower_rules.template.yaml` 按正式 V3 逐条检查、明确来源、填入合法层序后才可以把 `approved` 改成 `true`。否则验证器按设计拒绝启动。34 与 30 种分类差异不能靠改类别数解决。

目前修塔监督节点 `br_repair_manager` 默认 `enable_repair=false`；没有验证过电控协议和真实机构前 **不要手工改为 true**。具体安全合同见 [ReceiveData 映射](docs/CONTROLLER_RECEIVEDATA_MAPPING.md) 与 [修塔阶段机](docs/REPAIR_CONTROLLER_VISUAL_HANDSHAKE.md)。

## 6. 串口协议、速度与安全

串口由 `nvwa_br_usart` 唯一拥有，使用 `termios` 非阻塞收发，周期 **5ms / 200Hz**；四个独立帧头字节 `'M','E','I','C'`；**没有 CRC**。当前统一发送帧约 352 字节，8N1 的最低吞吐大于 704000 bit/s，故默认波特率 2000000，115200 绝不够。

旧版 `usart.zip` 的 `TRT/include/types.h` 不在上传包内，因此**旧 ReceiveData 的真实字段排列尚无法确认**。现在的新串口反馈结构属于临时映射，不代表 STM32 端已经能直接解析；在实机启用前必须逐字段对齐。STM32 的 `command_received`、`actuator_stopped`、`operation_completed`、`physical_result_verified` 要对应**真实测量状态**，不能用收到字节就自动置 1。

Nav2 取消不等于底盘驻停；控制权必须只有一个发布者；TR 遥控权优先；失去 TF、定位、相机、串口或视觉证据时必须拒绝继续执行。不更改你原有 CUDA / TensorRT 系统，不执行 `sudo apt autoremove`。

## 7. 一键启动、开机自启与日志

```bash
./scripts/run_br.sh vision                  # BR：视觉安全模式
./scripts/run_tr.sh                         # TR：Intel 本地视觉
./scripts/install_autostart.sh br install   # 仅在 BR 上
./scripts/install_autostart.sh tr install   # 仅在 TR 上
./scripts/install_autostart.sh br enable    # 在 BR 已验证之后选择启用
./scripts/install_autostart.sh tr enable    # 在 TR 已验证之后选择启用
systemctl --user start nvwa-br.service
journalctl --user -u nvwa-br.service -n 100 --no-pager
./scripts/stop_all.sh br
```

命令中的 BR/TR 系统服务只在对应电脑上安装和启动。无登录开机启动要由系统管理员另行设置 linger。服务默认**不控制物理底盘或机械臂**。查阅 [双机部署与 systemd](docs/DEPLOY_BR_TR.md)。

## 8. 测试、排错和待完成项

```bash
source /opt/ros/humble/setup.bash
colcon build --event-handlers console_direct+
source install/setup.bash
colcon test --packages-select nvwa_common --event-handlers console_direct+
colcon test-result --verbose
ros2 topic list | grep -E '^/br/|^/tr/'
```

排错建议：BR 推理失败先看 engine I/O shape 和 TensorRT/CUDA 版本；TR 失败先看 OpenVINO C++ Runtime、模型 `xml/bin` 和真实类别数；深度错位先检查 SDK Depth→Color、frame_id 和时间戳；修塔卡住先看 Nav2 cancel ACK、STM32 实际 STOP/REPAIR feedback、完整证据生产者有没有有效数据。

**目前仍需实现/验证**：①现场传感器 SDK 驱动 + 手眼标定 + 实测误差；②真实全层三维证据生产者（现有检查器不能代替测量）；③完整 BehaviorTree.CPP 自定义节点集与修塔、建塔、取放球调度；④Point-LIO、多特征全局定位、Nav2 地形和唯一控制仲裁；⑤真实 STM32 ReceiveData 布局与安全停机；⑥八塔整齐/错位和整场 rosbag 回归。这些项目不能因为有目录就标记为完成。

## 9. 开源项目、第三方依赖与算法出处

### 9.1 归属和使用状态

NVWA 是面向 ROBOCON 女娲补天任务的机器人上位机工程。以下清单按当前 B54 分支的构建文件、源码、启动脚本与已记录的技术调研整理。尊重上游作者和许可证，避免将通用算法、第三方框架或未完成的调研称为本项目原创成果。

- **直接使用**：当前代码链接库、调用外部工具或启动厂商/ROS 节点；不等于所有硬件配置已验收。
- **可选/独立链路**：仓库有对应接口或构建目标，但不一定运行于默认 B54 摄像头模式。
- **算法借鉴**：参考论文或开源实现的思想，在 NVWA C++ 中实现任务专用逻辑；不宣称移植了完整上游代码。
- **调研参考**：仅评估可行性，尚未接入或未在本分支证明接入；不得计入现有功能。

### 9.2 实际使用的视觉、计算与运行依赖

| 项目及上游 | 使用状态 / 技术用途 | 本仓库位置 | 许可证及注意事项 |
| --- | --- | --- | --- |
| [ROS 2 Humble](https://docs.ros.org/en/humble/) / [rclcpp](https://github.com/ros2/rclcpp) / [common_interfaces](https://github.com/ros2/common_interfaces) | 直接使用：C++ 节点、组件容器、图像与 CameraInfo、诊断、话题、QoS、进程内传输、action | nvwa_interfaces、nvwa_br、nvwa_tr；b53_composed.launch.py | ROS 2 生态各包许可证分别核查；rclcpp 等主要包 Apache-2.0 |
| [OpenCV](https://github.com/opencv/opencv) | 直接使用：RGB/BGR/HSV、掩膜、图像变换、轮廓、投影、PnP、重投影、调试画面和 HighGUI | nvwa_br_tensorrt、nvwa_br_pose_fusion、nvwa_field_tools、nvwa_tr_openvino；preview_top_orientation.hpp | [4.5.0 及以上 Apache-2.0](https://opencv.org/license/)，旧版本及第三方模块另核 |
| [Eigen](https://gitlab.com/libeigen/eigen) | 直接使用：向量矩阵、协方差、自伴特征分解、三维法向、旋转、平面交点、CAD 几何 | nvwa_common/include/nvwa_common/、b54_geometry.hpp、nvwa_br_world、nvwa_br_pose_fusion | 主要 MPL-2.0，部分文件其他许可，见 [上游说明](https://eigen.tuxfamily.org/index.php?title=Main_Page#License) |
| [FreeType](https://freetype.org/) | 直接使用：原生中文字体字形渲染及缓存，非 Python/Pillow 实时渲染 | b54_chinese_text.hpp、b54_live_node.cpp、tensorrt_box_pipeline_node.cpp；CMake Freetype::Freetype | [FreeType License 或 GPLv2](https://freetype.org/license.html)，按实际发行方式核查 |
| [Noto CJK](https://github.com/notofonts/noto-cjk) / 系统 CJK 字体 | 直接使用本机字体（按存在情况选择）：中文诊断、任务提示；不随仓库打包字体 | b54_chinese_text.hpp | Noto CJK SIL OFL-1.1；其他候选字体各自许可，不统一归类 |
| [RealSense ROS](https://github.com/realsenseai/realsense-ros) / [librealsense](https://github.com/realsenseai/librealsense) | D455 外部驱动：RGB、深度、Depth→Color 对齐及内参；IPC 组件或独立 ROS 进程 | scripts/b53_camera.sh、b53_composed.launch.py、configs/cameras/ | 上游 Apache-2.0；固件及设备条款另核。IMU 重力尚未真正接入主融合 |
| [Ultralytics YOLO](https://github.com/ultralytics/ultralytics) | BR Pose/Seg、TR Detect 的模型与导出工具；实时 C++ 解码、关联和融合由本项目实现，不依赖 Ultralytics Python 推理进程 | scripts/export_br_fp16.sh、export_br_logo_fp16.sh、export_tr_openvino.sh；yolo_pose_decode.hpp；models/ | [AGPL-3.0 或 Enterprise 授权](https://www.ultralytics.com/license)；模型权重、训练数据及再分发分别核查，导出 engine 不自动解除许可义务 |
| [NVIDIA TensorRT](https://github.com/NVIDIA/TensorRT) | 直接使用 GPU 推理 SDK：engine 反序列化、binding/I/O 校验、推理执行；双 YOLO 共享输入、独立结果 | nvwa_br_tensorrt/CMakeLists.txt、src/tensorrt_box_pipeline_node.cpp、src/tensorrt_pose_node.cpp、src/tensorrt_seg_node.cpp | GitHub 仓库含开源组件，但实际 libnvinfer SDK 并非整体开源；[SDK 条款](https://docs.nvidia.com/deeplearning/tensorrt/latest/reference/sla.html) |
| [NVIDIA CUDA Toolkit](https://developer.nvidia.com/cuda-toolkit) | GPU 设备内存、数据传输、流及 TensorRT 执行基础；CMake 链接 CUDA::cudart | nvwa_br_tensorrt/CMakeLists.txt、TensorRT 节点 | [CUDA SDK EULA](https://docs.nvidia.com/cuda/eula/)，区分开源组件与专有 SDK；不声称 CUDA 整体开源 |
| [OpenVINO](https://github.com/openvinotoolkit/openvino) | TR 独立可选 Intel 推理后端，C++ Runtime / IR 模型；不是 B54 BR 默认链路 | nvwa_tr/nvwa_tr_openvino、scripts/export_tr_openvino.sh | Apache-2.0；实际插件/模型条款另核 |
| [yaml-cpp](https://github.com/jbeder/yaml-cpp) | C++ 世界模型、场地规则与相机配置 | nvwa_br_world、nvwa_br_camera_flex、nvwa_field_tools 的构建/包声明 | MIT |
| [PyYAML](https://github.com/yaml/pyyaml) | B54 启动前一次性 `safe_load`、类型和范围校验；不进入实时感知线程 | scripts/b54_bringup_config.py、scripts/test_b54_bringup_config.py | MIT |
| [CMake / CTest](https://cmake.org/) / [ament_cmake](https://github.com/ament/ament_cmake) / [colcon](https://github.com/colcon/colcon-core) | 构建、测试注册、ROS 2 workspace 安装 | CMakeLists.txt、scripts/b54_build.sh、.github/workflows/ | CMake BSD-3-Clause；ament_cmake、colcon-core Apache-2.0 |
| [rosbag2](https://github.com/ros2/rosbag2) | 离线 RGB-D 数据记录和回放评估，不是实时启动前置 | scripts/b54_depth_baseline.py 等离线工具，docs/B54_DEPTH_V2.md | Apache-2.0；具体存储插件另核 |
| Linux POSIX / C++ 标准库 | 原生线程、互斥、共享内存映射、进程生命周期、V4L2/termios；不是额外第三方视觉算法 | preview_shm.hpp、b54_live_node.cpp、nvwa_usb_camera、nvwa_br_usart | 系统及编译工具链分别遵守各自许可 |

说明：TensorRT 版本、CUDA 版本、具体 OpenCV/Eigen 包版本以部署机器和构建日志为准；不能从源码声明推断所有依赖已锁定到某个版本。C++17、Eigen、OpenCV 运算不等同于所有几何计算已 GPU 化。仓库声明的 Apache-2.0 不替代第三方许可证。

### 9.3 视觉算法出处与 NVWA 实际改造

下列路径相对仓库根目录。公共算法头文件目录缩写为 `nvwa_common/include/nvwa_common/`，BR TensorRT 目录为 `nvwa_br/nvwa_br_tensorrt/src/`。经典数学方法为通用技术，不声称直接复制某个开源库的实现。

| 方法 / 参考 | NVWA 实际用法及区别 | 实现位置 |
| --- | --- | --- |
| [ByteTrack](https://github.com/FoundationVision/ByteTrack)，ECCV 2022 | **算法借鉴，已实现**：两阶段关联。优先匹配同类、尺寸、三维中心和投影重合的强物理目标；弱/未知候选只能竞争剩余 ID。保留每阶段双向唯一性及全矩阵竞争检查。没有引入 ByteTrack Python、原版 Kalman/Hungarian 或完整 MOT 管线 | [weighted_preview_fusion.hpp](nvwa_common/include/nvwa_common/weighted_preview_fusion.hpp)、[test_weighted_preview_fusion.cpp](nvwa_common/test/test_weighted_preview_fusion.cpp)，提交 08df7a5 / d7861a6 |
| [PCL OrganizedMultiPlaneSegmentation](https://pointclouds.org/documentation/classpcl_1_1_organized_multi_plane_segmentation.html) / [PCL RegionGrowing](https://pointclouds.org/documentation/tutorials/region_growing_segmentation.html) | 有组织点云、局部法向、连通平面的研究参考；当前实验核为自有 C++ 邻接并查集 + 局部平面精修，取消全局 top-N 平面竞争。没有链接 PCL 或移植其完整实现 | [b54_geometry.hpp](nvwa_br/nvwa_br_tensorrt/src/b54_geometry.hpp)、test/test_b54_native_geometry.cpp |
| [PCL IntegralImageNormalEstimation](https://pointclouds.org/documentation/tutorials/normal_estimation_using_integral_images.html) | 调研参考：未来低成本法向估计与深度断裂处理。当前实验核实际使用邻域有限差分，不是 PCL 积分图实现 | b54_geometry.hpp |
| RANSAC（Fischler & Bolles, 1981）、PCA/最小二乘平面拟合 | 原主链路用实际深度样本提取支持平面、验证相互正交、拟合可见棱线及三平面交点；实验核用 Eigen 特征分解精修局部平面。保留实测、推断、退化区别 | measured_cuboid_edges.hpp、plane_geometry.hpp、physical_cad.hpp、b54_geometry.hpp |
| [OpenCV calib3d / solvePnP](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) | 八关键点重投影、候选位姿及深度一致性；纯色立方体仅允许合法几何对称置换，双色方向不是任意置换 | pose_hypothesis.hpp、pose_fusion.hpp、multi_camera_pose.hpp、nvwa_br_pose_fusion |
| 固定尺寸 CAD / 点面距离与覆盖率 | 使用 V3 的 350mm 塔基、200mm 塔顶先验，检查当前样本与名义立方体表面的相容性，局部缺失不伪造测量；不等同 FoundationPose | physical_cad.hpp、physical_preview_rules.hpp、preview_size_evidence.hpp |
| RGB 颜色与物理证据融合 | HSV、颜色掩膜、可见双色分界、同帧 CAD 表面采样；尺寸否决后结合正向尺寸及颜色重新分类；直接顶面和侧面轴交叉验证，冲突降级；不是从底层颜色推断队伍 | preview_fusion.hpp、weighted_preview_fusion.hpp、preview_top_orientation.hpp、physical_preview.hpp |
| ROI / 连通域补检 | 原主链路先完成局部深度几何，剩余预算用未关联 Pose 与短时 track ROI 补检，低频全图搜索候选仍进入相同几何和颜色核验；不是独立实验查看器直接覆盖主结果 | rgbd_recovery_regions.hpp、tensorrt_box_pipeline_node.cpp |
| 有界时序关联与共识 | 三维中心/尺寸/投影重合、短时身份保持、逐 track 方向共识；缺失或反证不得继续输出当前确认。不是 TSDF、占据栅格或全局因子图 | weighted_preview_fusion.hpp、tower_tracks.hpp、vision_frame_tracker.hpp |
| 塔结构与层接触 | V3 物理尺寸、同色双层分割、双色半面合并、水平面真实高度、接触与支撑验证；当前 B54 输出只读结构候选 | physical_preview_rules.hpp、physical_preview.hpp、physical_cad.hpp、b54_geometry.hpp、tensorrt_box_pipeline_node.cpp |
| 多相机调度 / 时间同步 | 有界 acquisition cache、最新帧优先、独立推理与几何工作、近邻时间戳门、SHM 双画面 | acquisition_cache.hpp、fair_camera_scheduler.hpp、tensorrt_box_pipeline_node.cpp、preview_shm.hpp |

#### ByteTrack 论文引用

Yifu Zhang et al., **ByteTrack: Multi-Object Tracking by Associating Every Detection Box**, ECCV 2022. [论文（arXiv:2110.06864）](https://arxiv.org/abs/2110.06864) · [官方源码](https://github.com/FoundationVision/ByteTrack) · [MIT License](https://github.com/FoundationVision/ByteTrack/blob/main/LICENSE)。

本项目使用两阶段数据关联思想，不直接引入原版追踪器或其模型。区别是优先级由独立物理证据决定，而非仅由检测置信度决定；关联仍要求双向唯一、尺寸兼容，且不使用缺失观测授权操作。

#### PCL 与有组织点云参考

[Point Cloud Library](https://github.com/PointCloudLibrary/pcl)（BSD-3-Clause）提供成熟的点云邻域、法向和分割工具。当前 B54 实验代码由 NVWA 实现，不以 PCL 为运行依赖：抽样组织网格 → 有效深度与邻接法向 → 并查集连通分组 → 连续索引计数排序 → PCA 平面精修 → 尺寸/颜色/塔结构候选。水平面以 `up.dot(center)` 作为高度，不能把平面内坐标误作世界高度。其局部颜色与法向证据不等于正式世界层 `DIRECT_TOP_FACE`。

### 9.4 导航、行为树与其他机器人模块

| 项目 | 真实使用范围 / 状态 | 代码或配置位置 |
| --- | --- | --- |
| [tf2 / geometry2](https://github.com/ros2/geometry2)（BSD 类及各包许可） | 正式世界模型、双相机与位姿转换接口；采集时刻 TF 必须有效，不使用未验证外参授权操作 | nvwa_br_world、nvwa_br_pose_fusion |
| [Nav2](https://github.com/ros-navigation/navigation2)（Apache-2.0） | 现有 action 接口、控制权与取消 ACK；实际导航/地形适配和整车验收另行验证 | nvwa_br_mission/src/nav2_owner.cpp、launch/br_nav2_owner.launch.xml、docs/NAV2_OWNERSHIP.md |
| [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP)（MIT） | **可选 v3**：修塔执行器及 main mission shadow，构建时检查 behaviortree_cpp_v3，不冒充 v4 已迁移 | nvwa_br_repair_bt/CMakeLists.txt、src/repair_executor.cpp、src/main_mission_shadow.cpp、trees/ |
| [AprilTag](https://github.com/AprilRobotics/apriltag)（BSD-2-Clause） / [Isaac ROS AprilTag](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_apriltag)（按具体上游包许可） | 外部既有检测器与 BR 只读观察接口；仓库的库存观察器消费 /tag_detections 等视觉数据，不是重新实现检测器。独立历史 Python 工具不属于 B54 摄像头实时 C++ 链路 | nvwa_br/nvwa_br_tr_observer/README.md、scripts/br_isaac_tag_observer.py、scripts/br_isaac_tag.launch.py |
| [Azure Kinect Sensor SDK](https://github.com/microsoft/Azure-Kinect-Sensor-SDK) | 厂商 SDK/外部驱动参考；CameraFlex 接收已发布图像，不是设备驱动；当前 B54 默认只使用 D455 | configs/cameras/br_dual_rgbd.yaml、nvwa_br_camera_flex、docs/CALIBRATION_AZURE_D455.md |
| [Point-LIO](https://github.com/hku-mars/Point-LIO)、[small_gicp](https://github.com/koide3/small_gicp)、[Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2) | A 线/导航环境的算法和传感器驱动参考，不能据此宣称 B54 分支包含已验收的完整定位实现或当前摄像头运行依赖 | README 导航状态、A/C 线单独维护；此分支不记录未核验的 A 线 commit |

### 9.5 已调研但尚未引入的方案

下表是候选技术路线，**不是已安装依赖、现有成果或硬件兼容性承诺**。若后续采用，须注明实际版本、源文件、许可和真实对照实验；优先在已有主链路上增量验证，不引入不必要的大型依赖。

| 领域 | 开源项目或研究参考 | 计划用途 / 当前边界 |
| --- | --- | --- |
| 点云几何 | [Open3D](https://github.com/isl-org/Open3D)、[PCL](https://github.com/PointCloudLibrary/pcl)、[TEASER++](https://github.com/MIT-SPARK/TEASER-plusplus) | 平面 patch、鲁棒配准；当前不作为 B54 核心链接依赖 |
| 6DoF 位姿 | [FoundationPose](https://github.com/NVlabs/FoundationPose)、[Isaac ROS Pose Estimation](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_pose_estimation) | 近距离精修/离线对照；未接入默认主循环，版本、GPU/显存与许可须另行验证 |
| 空间时序融合 | [OctoMap](https://github.com/OctoMap/octomap)、[Voxblox](https://github.com/ethz-asl/voxblox)、[nvblox](https://github.com/nvidia-isaac/nvblox) | 概率占据、TSDF、遮挡和空闲区分；当前短时跟踪不等同上述体素融合 |
| 槽位高度图 | [grid_map](https://github.com/ANYbotics/grid_map)、[elevation_mapping_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy) | 固定槽位高度图与层数；尚未接入 B54 正式世界模型 |
| 重力和相机/IMU 标定 | [OpenVINS](https://github.com/rpng/open_vins)、[Kalibr](https://github.com/ethz-asl/kalibr)、[robot_localization](https://github.com/cra-ros-pkg/robot_localization) | 真实重力、外参及运动质量校验；默认仍为未校验水平假设 |
| 鲁棒优化 | [Ceres Solver](https://github.com/ceres-solver/ceres-solver)、[GTSAM](https://github.com/borglab/gtsam) | 尺寸先验、测量噪声和层接触优化；未引入因子图运行依赖 |
| 检测/分割与自动标注 | [RT-DETR](https://github.com/lyuwenyu/RT-DETR)、[MMDetection / RTMDet](https://github.com/open-mmlab/mmdetection)、[SAM 2](https://github.com/facebookresearch/sam2)、[NanoSAM](https://github.com/NVIDIA-AI-IOT/nanosam) | 对照模型与困难样本辅助标注；默认仍使用现有 YOLO 模型 |
| 合成数据及评测 | [Blender](https://www.blender.org/)、[BlenderProc](https://github.com/DLR-RM/BlenderProc)、[Kubric](https://github.com/google-research/kubric)、[BOP Toolkit](https://github.com/thodan/bop_toolkit)、[CVAT](https://github.com/cvat-ai/cvat) | R9 历史合成数据来自 Blender 工作流；其余为调研方向，未宣称 B54 已完成 BOP 数据格式或评测平台集成 |

### 9.6 许可、归属与复现要求

1. 仓库多个 ROS 包的 package.xml 声明 Apache-2.0；本清单不替代正式 LICENSE/NOTICE 文件或完整软件物料清单（SBOM）。
2. 直接复制上游源码时保留其版权、许可证与 NOTICE；注明上游 commit/tag、文件路径、修改范围。算法借鉴注明论文/项目，不误称完整移植。
3. Ultralytics 代码及权重、TensorRT/CUDA SDK、第三方模型、训练素材、字体应分别核验授权，不能用项目自身许可统一覆盖。NVIDIA 开源仓库与专有 SDK 二进制分开记录。
4. 构建与部署记录应包含操作系统、ROS 发行版、GPU、CUDA/TRT/OpenCV/Eigen 版本、模型来源、训练数据版本、模型 SHA256 和实际 I/O 规格。模型不应因 README 更新而被复制、重新授权或公开。
5. 现有独立测试和实拍记录按 9.1 的状态分类维护。任何后续算法采用都需要同场景对照、拒识与误检统计、P95 延迟及真实可观测性边界；合成通过不能替代实车测试。
6. 本次清单为可追溯的源码级依赖/算法索引，尚非锁定所有传递依赖、历史模型数据和独立 A/C 工作区的完整许可证审计。需分发时另行生成实际构建环境的 SBOM 和第三方声明。

## 文档索引

- [B54 YAML 启动配置](configs/bringup/b54_camera.yaml)
- [B54 算法任务书](docs/B54_GEOMETRY_TASKBOOK.md)
- [B54 原生 C++ 历史开发说明（早期默认配置已被后续提交覆盖）](docs/B54_NATIVE_CPP.md)

- [Azure Kinect + D455 详细标定](docs/CALIBRATION_AZURE_D455.md)
- [八塔实测证据链](docs/TOWER_EVIDENCE_PIPELINE.md)
- [修塔电控 + 视觉确认](docs/REPAIR_CONTROLLER_VISUAL_HANDSHAKE.md)
- [ReceiveData 字段与接口](docs/CONTROLLER_RECEIVEDATA_MAPPING.md)
- [BR/TR 部署](docs/DEPLOY_BR_TR.md)
- [V6 TR/BR 视觉协同任务书](docs/V6_VISUAL_COORDINATION_TASK.md)
- [V6 组委会规则确认问题草稿](docs/V6_RULE_CLARIFICATION_DRAFT.md)
- [B53 双相机 TensorRT 模型路由](docs/B53_DUAL_CAMERA_TENSORRT.md)
- [TR 动态库存 Tag 清单](configs/tr_visual/inventory_tags.yaml)
- [四区灯带实测布局模板](configs/tr_visual/led_layout.template.yaml)
- [V5.0 完成度审计](docs/V5_GAP_AUDIT_20261124.md)
- [视觉运行手册](docs/BR_VISION_CHAIN_RUNBOOK.md)
- [全部设计说明](docs/ARCHITECTURE.md)

## 固定定位与 TR 动态光学状态（B54 增量）

见 [nvwa_optical_tag/README.md](nvwa_optical_tag/README.md)。复用上传的 Isaac ROS CUDA AprilTag 原始 typed 消息；固定 ID 90 独立对齐、动态 ID 200–519 状态/库存及心跳，保留原库存码 100–163。C++ sender/receiver，TJC/Nextion 适配器需实物确认，默认串口与未经标定的位姿输出关闭。未修改原 B54 摄像头/调试窗口。TR 任务完成事件接入和屏幕实测尚待验证，只有光学只读建议，不是控制权限。

### 无下位机 AprilTag + 箱体识别联调

构建 `nvwa_optical_tag` 后，BR 运行 `bash scripts/b54_optical_demo.sh br`，另一终端 TR 运行 `bash scripts/b54_optical_demo.sh tr`。同一台机可测试，TR 独立域22，BR 复用 D455。原 CSV 顺序每10秒换码，固定 ID90 不变；终端输出原字符串和固定码像素偏移。见 [联调说明](nvwa_optical_tag/README.md#无下位机原-csv-双码联调)。CSV 仅联调，不执行字符串里的 CMD。

首次联调可用 `bash scripts/b54_optical_demo.sh build` 编译新增模块（需先加载现有 Isaac ROS 环境）。