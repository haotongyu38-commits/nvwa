# B54 单相机视觉精进任务书

基线：b07fbf9e（塔顶翻转编译修复）；只在 B54-slot-geometry 增量提交。范围：当前唯一 D455 RGB-D，1280×720 RGB 30 Hz / 848×480 Depth 30 Hz，Pose+Seg+Stone+Logo TensorRT、AprilTag CUDA。双相机、跨相机关联、第二相机采购/配置全部延期。不得改变 A/C/main、强推、替换模型、无条件放宽几何门禁或改变 Debug 布局/SHM 协议；不得授权运动。当前相机平视，不能要求看到背面或塔顶正上方，腕部无旋转机构。

## 0. 基线及裁定
用户已报告完整 C++ 构建通过、Graph + 并行每轮 4.68 ms vs 原 6.77 ms；联合检测四模型曾约 30 Hz、辅助流水线内部 P95 6.11/6.38 ms，图像进入辅助流水线前 header 年龄约 34 ms，偶发 rejected 原因需继续采样。上述是历史实测，不是本次性能验收。保留 CUDA Graph、页锁定缓冲和并行策略。报告关于几何依赖 render、同步、跟踪、候选预算、规则证据的风险有源码依据；不能从源码直接认定实车漏检率、真实曝光延迟或最优动作耗时。

## 1. P0 生命周期解耦（本轮已提交第一阶段，待实机）
- 输入：原 Job，完成 Pose+Seg 后直接将共享指针交给 geometry worker；最新槽容量一，仍按 30ms 门控，保留覆盖、门控、过期计数。
- depth_preview 控制深度、CameraInfo、TF、几何线程；render_preview/debug.show 只控制外部预览及渲染线程。诊断分割解码模式保持原样，严格分割发布契约不变。
- 现有 drawDepthGeometry 依然含内部绘图、缩放和投影证据，暂不删；窗口关闭不运行上层渲染线程、不启动 viewer/SHM、不保存几何图快照。几何 worker 自己构造与原先同尺寸的内部画布，独立计算合并标记；窗口开启时合并判断有重复计算，后续测量后共享不可变预计算。此阶段是生命周期解耦，不是纯几何核心全部抽离。
- 下一阶段：抽出 GeometryObservation（采集标识、每实例几何、质量、拒绝原因、绘图图元），所有画笔移到消费者，确保关闭显示不做无用绘制。保留原三平面、棱线、角点、mask 及原始像素语义。
- 验收：GUI 与 headless 分别稳定采样30秒，geometry_completed_total 增长、任务 sequence 更新、有效 RGB-D 匹配存在、geometry_errors 无增长；headless render_fps=0；同一静态场景比较尺寸、类别、方向、三平面结果。两种模式不应出现精度回退，GUI 仍两个窗口。

## 2. P0 RGB-D 帧包和标定（联合匹配与动态标定版本已提交，待实机）
- Box Job 在 dispatch 前尝试保存共享 RGB-D/CameraInfo；Pose+Seg 完成时尝试更完整/更近的匹配；仅不完整或三方不一致时在几何入口再次尝试。不等待深度；不把两个不同快照拼成一对；即使缓存覆盖，已持有的合法消息也不会丢失。
- 记录 rgbd_bind_phase、原始 RGB/Depth/Info 时间差、同步状态。仍保持 12ms、同 frame_id、尺寸、编码、内参与畸变校验。
- 本轮实现：Box/Stone/Logo 共用三方联合匹配函数，在8×8有界缓存中寻找满足所有两两时间差的组合；Stone/Logo 同一次辅助 dispatch 共享早绑定快照，Box 独立 dispatch 使用同一匹配规则，尚非跨所有模型唯一冻结帧包。K/D/R/P、ROI、binning、frame 或分辨率变化时提升 epoch，清缓存并拒绝旧快照；Box 共识和辅助几何滤波重置。动态 CameraInfo 时间戳仍必须合法；静态标定未启用。时钟回退仅在旧时间戳已处于当前 ROS 时钟未来且新帧新鲜时重开 epoch，其他异常需诊断或重启。独立 RGB-only 模式仍沿用原标定缓存，不接入此次联合模式 epoch。
- 下一步：定义 FrameBundleKey(camera_id, acquisition_stamp, sequence, calibration_epoch)，捕获的 RGB 与所有模型使用同一身份；单相机 Depth/Info 异步到达后，在有界预算内给几何消费者提供不可变快照；不阻塞 RGB 推理。逐帧与明确配置的静态标定分开。静态标定默认禁用；启用须检查身份、frame、尺寸、ROI、binning、K/D/R/P、畸变模型、版本，参数变化/断流/时间重置立即失效。
- 验收：精确匹配、迟到、超容差、缓存覆盖、frame/尺寸错误、时钟回退、标定切换、仅 RGB。错误输入不能得到有效三维证据。同步误差单独记录，不能用重打时间戳掩盖延迟。实测 motion * delta 与任务容差匹配。

## 3. P1 候选预算与公平调度（主候选公平排序已提交，待实机）
- 现有上限约24ms、8个候选；预处理物理 mask 约18ms、补检约7ms；单拟合不可抢占。保持预算，先记录候选总数、attempted、measured、budget/expired/invalid/depth_insufficient/no_plane/merged/background。前置物理重建与补检仍有独立预算，统计不能当作全阶段逐候选精确账本。
- 本轮实现：只对实际 budget skip 的主候选增加等待债务，下一帧以互相唯一的 IoU≥0.50 关联传递，优先处理等待最多的目标，同债务保留原物理优先级。超过250ms、坐标帧切换或标定变更清空债务；无语义ID继承，不重用历史mask。独立 C++17 回归中10个分离候选每帧只能处理2个，5帧覆盖全部；重叠歧义、过期及frame变化测试通过。前置物理重建、恢复阶段和任务目标显式权重尚未优化。
- 下一步：建立任务相关性 + track 等待时间的调度评分，真实 TOP/当前指定目标优先、可信旧 track 次之、其他候选轮转；每个可信 track 保留最后一次处理时间，过期候选不能跨帧拿旧 mask 继续拟合。无任务目标时避免固定空间顺序。基础几何高频，重型精算在必要时执行，不减少完整三平面能力。
- 验收：单物体、4物体、8+物体、相邻同色、遮挡/背景误检，逐候选记录进入和跳过理由；建议以稳定场景连续2秒内每个持续可见可信目标至少获一次几何处理机会为初始目标，同时保证 Box 双模型接近30 FPS。记录达不到的场景，不能靠降低精度换取吞吐。

## 4. P1 单相机运动补偿与 Track（运动补偿及独立滤波诊断已提交，待实机）
- 原 WeightedMaterialTracker 主要在相机坐标中使用中心距离约85mm、120/150ms时间窗。移动时固定门限可能断轨。
- 本轮：几何线程按 RGB 采集时刻零等待查找 camera optical→odom；只转换关联使用的中心副本，原光学坐标 CAD、尺寸、塔体结构及车体翻转轴不改。无 odom 时保留原局部跟踪；TF 丢失/恢复、frame 切换、采集时间非递增或间隔>120ms、明显 TF 跳变、标定变化时清除共识，不跨参考系继承 track。跳变保护用 0.10m+5m/s×dt、0.15rad+2πrad/s×dt 的工程阈值，并非 odom 质量认证。
- Odom 模式要求双侧真实可用三维中心，按融合支持度收紧门限到60–85mm，拒绝尺寸/颜色/已确认类别冲突；保留原强证据优先、双向唯一关联和遮挡后重新确认。禁用旧光学 ROI 恢复提示（仍保留当前 Pose ROI 与全图补检），待后续实现从 odom 向当前相机重投影。原局部模式不放宽门限。当前只用逐帧中心关联，不保证物体移动过快或交叉时持续同 ID。
- 新增独立常速度 Kalman 诊断，仅对 odom 下非 inferred、有效 CAD、正类别证据的当前目标输出 XYZ、速度、位置方差对角及测量噪声估计（根据 CAD coverage，sigma 12–50mm，过程加速度先验1.5m/s²）。噪声是工程初值，不是标定后的实际误差；估计不进入分类、关联、翻转或执行授权。目标缺失/歧义/跳变/过期或参考系重置即清除滤波，不把预测当观测。
- 新增 test_track_reference / test_track_motion_filter 两项独立 C++17 回归，g++ -Wall -Wextra -Werror 已执行通过，测试源码和头文件 blob SHA 核对一致。整套 ROS/CUDA 编译及实车 TF 可用率、跟踪精度待验收。
- 在采集时间查 TF camera optical -> odom（无 odom 时只保留局部 track）；base_link 随车移动，不作为静止世界。TF 不可用或重定位跳变时分离/重置坐标 epoch，禁止混合状态。
- 后续：基于实测调校误差模型，逐步接入预测关联、速度自适应门控及当前相机 ROI 重投影；若需要输出遮挡预测，必须标为 PREDICTED、不可作为当前测量，恢复需重新确认。不得无限延长旧 track，有冲突的同色目标保留多候选。只用可靠可观测的颜色轴，纯色块对称等价旋转不乱交换关键点。
- 验收：静止、车平移/转动、目标交叉、遮挡再现、抓放、TF断流/跳变。对比 ID switch、重捕获时间、位置 RMS/P95、错误证据继承；旧预测不得授权翻转。

- 本轮补充：保存最近的非推断、具有正类别证据的实测 CAD 八角点在 odom 中的坐标。仅在当前采集 TF 与标定合法时逆变换并以当前 K/D 批量重投影为 ROI 搜索提示；120ms 连续性、150ms 观测有效期、最多8组、原 ROI 面积/重叠去重、最多2个局部扫描及7ms/24ms预算仍有效。当前 RGB-D 必须重新测量，不继承旧 mask、类别或翻转证据。输出 track_projected_roi_hints（通过 offer 的候选数，不等于实际恢复成功数）。预测关联仍未接入。
 
## 5. P1 类别、颜色和困难目标（局部颜色与双色空间门禁已提交，待实机）
- 统一当前物理深度样本及透视矫正面上的 HSV/BGR 分类。局部允许 V≥30、S≥90 且主色通道领先至少12的深红/蓝；灰/黑仍拒绝，不修改全图背景或全局补检阈值。当前 mask 内缘及深度样本过滤后至少80点、主色≥85%、异色≤5%，仅在原颜色未知且独立 BASE CAD 或长跨度尺寸证据成立时补充颜色；不靠颜色证明200mm塔顶。
- 双色平面分半证据增加四个横向条带中至少三个同时满足两侧颜色与支持要求；CAD 深度分箱后备也要求至少三个横向条带支持，避免仅靠两团不连续色块。保留原尺寸否决、面几何、方向冲突和遮挡门限；可能牺牲重遮挡召回，须实测消融，不能保证所有假TOP被排除。新增 color_original、color_depth_pure、color_depth_samples、color_depth_red_fraction、color_depth_blue_fraction、color_source 诊断。
- 独立 test_preview_color_roi、原 test_track_reference、test_track_motion_filter 已用 C++17 严格警告编译通过。OpenCV/Eigen 透视矫正与 CAD 回归已新增测试用例但本环境无对应 C++ 开发库，未执行；完整 ROS/CUDA 构建与现场精度、预算、召回验收仍待完成。
- 保留350mm块的尺寸否决和TOP独立双色结构门禁。把网络候选、物理尺寸、颜色区域、方向、可见性、状态原因分别发布；单纯可见纯色不能认定200mm TOP，也不能宣称不是TOP。
- 对实例 mask 腐蚀去边缘、曝光/饱和度质量、HSV/Lab 红蓝稳定性、颜色区域连通与同物理面一致性做消融；拒绝相邻红蓝块合并成假TOP。保留颜色轴连续值与置信质量。按真实视角测试，不要求背面。
- 使用已计划的2000张困难样本专项微调作独立对照，保留 v1.5 权重/Engine；现场真实图单独测试，不以合成 mAP 替代实车。
- 验收：350mm误检TOP、仅纯色可见的真实TOP、深色、同色接缝、边缘裁切、杂色方向、遮挡恢复，记录混淆矩阵/拒绝理由/召回/精度；零假阳性不能靠全部 UNKNOWN。

## 6. P1 整塔与翻转证据（局部目标锁定已提交，正式塔位绑定待实施）
- 实机回归发现旧自动锁 ID82 在当前塔顶 ID321 时仍阻塞提示，原设计修正：自动锁仅在连续缺失250ms后释放并重新允许唯一、当前有效计划的目标选择；手动正 ID 不自动释放。另设独立的唯一可见物理塔顶颜色共识，连续3帧/≥60ms、帧间≤120ms、相邻框 IoU≥0.50、方向相同，不要求 Track ID 相同；多个物理候选、方向变化、缺帧、标定/参考系重置即撤销。仅输出 flip_visible_* 局部颜色建议，不当成原目标身份、精确旋转轴或执行授权。严格计划、flip_ready 和正式塔位仍独立。两份测试源码 blob SHA 与远端一致，g++ C++17 -Wall -Wextra -Werror 已通过；整机待验证。
- 用户实测：识别已改善，但多个塔顶出现时主翻转提示横跳。源代码中全局 flip_ready 要求唯一塔顶且无未决项，native GUI 还曾回退到单帧 current_local_up。两者不应当作同一个任务判决。
- 本轮新增 FlipPreviewTarget：唯一物理塔顶且当前完整计划有效时可自动锁定局部 track；多个塔顶初始不自动选择，支持 ROS 参数 preview_flip_track_id 指定正整数 ID（0 自动唯一选择，-1 暂停），preview_flip_rearm 改值解除旧自动锁定。当前锁定目标仍存在时不因其他目标出现或顺序变化而切换；缺失时先撤销决定，自动锁允许超时释放，手动锁需重新选择。TF、时间、标定异常立即取消决定。局部每塔仍使用现有5帧/120ms方向共识、3帧轴一致性和有效几何动作；选中动作另需连续3帧且跨度≥60ms。冲突/缺失立即变 UNKNOWN，不展示旧动作为当前结论。
- native GUI 优先消费选中ID的 READY 和本帧匹配计划；自动模式在严格计划未就绪时允许上述唯一可见局部颜色共识；保留现有两窗口布局，物料行优先显示选中塔顶、其他物理塔顶及ID/0、90、180动作。显式比赛塔号非0时仍拒绝将局部Track当成正式塔位。
- 原全局 flip_ready、up、execution_authorized 语义保持不变。新增 flip_preview_state/action/track_id/frames/physical_count，geometry-audit 输出采样状态与动作/ID切换次数，可选 --expect-flip-track N（仅验证采样期间ID不变且曾READY，不是精度或持续可用率认证）。
- 独立 C++17 回归覆盖多目标初始歧义、乱序、锁定后目标缺失、单帧动作冲突、显式切换、解除锁和参考系变化；已编译运行通过。完整 ROS/CUDA GUI 构建和实车复测待完成。正式多帧塔位世界模型、原塔取放证据仍未实现。
- 把物体 track_id、塔 site_id、相机证据、定位/标定 epoch 分离。同一塔可以跨帧分层观察，缺失层标 UNKNOWN，不凭几何补全计分。不依赖强制绕塔。
- 实际 TF/重力优先，assume_level 只作标记的实验降级；使用采集时刻方向。不改上一轮 KEEP/90/180 的几何候选规则，输出方向/轴/角/残差/候选质量；核对实际 native br_b54_live 的显示字段，而非只改旧 Python panel。
- 按报告所述 V3 规则，翻转需原塔绑定与放回；正式规则细节须和原规则文件核对。记录操作前 site/top、取起/在手、放回位姿、放置后重新观测、释放证据以及有效期；未观察、TF丢失、目标冲突则未知。C 线负责可达性、碰撞、机械动作与授权；B 不伪造实际最快动作，也不把当前几何建议当成得分。
- 验收：红/蓝正确0°、杂色四方位及斜放、错误色180°四候选、倾斜、原塔/其他塔、释放未知、目标丢失。所有诊断 execution_authorized=false。

## 7. P2 Stone/Logo 多目标及来源
- 当前单候选唯一测距保护合理；新增 per-instance track、像素中心与主点偏差、PnP/球面/单目来源、残差、深度覆盖/半径、原始采集时间戳。独立身份/滤波，任务选择可缺省为 UNKNOWN，不强制最大框。保留 Logo 九色点、Stone 无中心连线；多目标计算有界。
- 验收：两 Logo/两球、遮挡交叉、纯RGB缺深度、标定无效、目标切换；不得把单目估距当RGB-D实测。

## 8. P2 GPU 联合性能与长期稳定
- 保留已验证 CUDA Graph + 并行；四组 Box-only/Box+Stone/Box+Logo/全开 A/B，同一分辨率、同场景、每组至少60秒，再做复杂场景长时间运行。
- 验收目标：四模型接近30 Hz，锁超时/运行错误/过期/覆盖为0或明确可解释；辅助内部P95尽量≤6.5ms，Box Pose/Seg wall P95 对比基线不明显回退；几何不因预算长期饥饿。采样峰值GPU不代表持续饱和。34ms header 年龄继续通过 camera-probe 与独立物理延迟测量区分，不能改 stamp。
- 现有 verify、camera-probe 保留。不得为了 PASS 放宽完整性。

## 9. 当前 pull 后验收（几何、同步、运动补偿及滤波）
```bash
cd /data/workspace/nvwa_b54
git pull --ff-only
bash scripts/b54_all_vision.sh build
bash scripts/b54_all_vision.sh
# 另一个终端，等待稳定后
bash scripts/b54_all_vision.sh verify --seconds 30
bash scripts/b54_all_vision.sh geometry-audit --seconds 30 --expect-render 1
# Ctrl+C 停止第一套程序后，启动同一个相机的无窗口版本
B54_HEADLESS=1 bash scripts/b54_all_vision.sh
# 另一个终端
bash scripts/b54_all_vision.sh verify --seconds 30
bash scripts/b54_all_vision.sh geometry-audit --seconds 30 --expect-render 0
```
geometry-audit 只订阅两个诊断话题，不读取 RGB；LIFECYCLE_PASS 仅代表采样期间几何独立存活、存在同步匹配且无新增几何异常，不代表算法精度、所有帧交付或全部同步成功。比较两次实际输出，若构建/生命周期/同步或精度退化先修复，不进入下一阶段。联合匹配和公平调度的两个独立 C++17 测试已用 g++ -Wall -Wextra -Werror 编译运行，测试源和头文件的 Git blob SHA 与远端一致。当前整套 ROS/CUDA 和标定回调改动尚未完成实机编译；真实 TF 验收、预测参与关联、整塔多帧融合及后续任务未实施，逐项提交与验收，不用推测代替测试。
