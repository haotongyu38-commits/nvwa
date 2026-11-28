# NVWA B54 视觉重构任务书（V3 规则驱动，2026-11-28）
## 目标与边界
B53-chatgpt-vision 固定对照 56bf590；B54-slot-geometry 独立开发，禁止强推/改 main。保留原 TensorRT、SHM、GUI 与现有正式 ROS 接口；新算法先离线、只读诊断。禁止把假设当作实测、把未知当空槽、把物料类别当成得分或控制授权。相机主要平视，腕相机不可旋转，不要求俯视、绕塔、看背面。实验室无正式场地时走自由几何模式。固定槽位需真实地图与采集时 TF；field/field_geometry.yaml 当前空模板，注释八塔位，十塔位说法未核实，不填虚构坐标。

## 已核实约束
V3 物料定义 10–12、3.5.1–8、8.1.2、13.2：塔基/中段 350 mm，塔顶 200 mm，建塔处 500 mm，标准三层 900 mm。制造公差 ±5%（332.5–367.5、190–210 mm），与传感器误差分开。塔顶放平和顶面单色独立于物料身份；散落、夹持、违规堆叠仍可识别。350+200=550 mm 是异常结构假设，不能直接断言计分。槽内物料越界也可能出现，不能一概排除。完整支撑、边界余量、机器人是否脱离需单独证据；得分由 C 线规则判断。TR 观测仅被动状态提示，遵守 V3 11.11 及已有 V6 边界，不扩大通信权限。

D455：深度 FOV 87×58°、95 mm 基线、理想 0.6–6 m、4 m 规格 <2%、全局快门、BMI055。原生 Min-Z 1280×720=520 mm、848×480=350 mm、640×480=320 mm、640×360=260 mm。当前 B53 脚本 RGB1280×720@30、深度848×480@30；对齐深度网格不是原生分辨率。不得把 4 m 规格平方外推当成测量保证。实际 fx/fy 与畸变用 CameraInfo，网络输入查 engine metadata（历史 960）。5°误差在 1 m 约87 mm，重力须通过实际标定 TF/IMU 静稳观测/地面交叉验证，目标 1°待实测。不得假设最大机器人高度就是相机高度。水平观察的覆盖由安装高度、距离、内参和俯仰确定；不要求机械改装。固定观测位是可选的 C 线策略。
硬件记录：x86 Ubuntu22.04/Humble、RTX5070 Laptop（用户此前环境，若更换以 nvidia-smi 为准）、CUDA12.6、TRT10.13.2.6。Isaac ROS 3.2 官方 x86 Ampere+、8GB+、CUDA12.6+；并不保证 Blackwell/实际 TensorRT ABI。FoundationPose 转换要求至少7.5GB空闲显存（3.2文档）；后续版本教程7GB运行峰值不能套用本机。仅离线对照，禁止现在迁移系统或安装大型依赖。
来源：
- V3.pdf（用户规则文档，未复制进 Git）
- https://www.realsenseai.com/products/real-sense-depth-camera-d455f/
- https://www.intelrealsense.com/wp-content/uploads/2024/10/Intel-RealSense-D400-Series-Datasheet-October-2024.pdf 表4-11
- https://nvidia-isaac-ros.github.io/v/release-3.2/getting_started/index.html
- https://nvidia-isaac-ros.github.io/v/release-3.2/repositories_and_packages/isaac_ros_pose_estimation/isaac_ros_foundationpose/index.html

## 任务顺序与验收
| ID | 任务 | 验收 |
|---|---|---|
| P0-01 | 固定录制数据真值与评测 | 复用 bag，按场景/距离/俯仰/有效深度率分组；真值按独立采集段标注，不把连续帧随机拆 train/test；输出 P/R、层数准确率、方向混淆矩阵、拒识率、ID切换、延迟 |
| P0-02 | 纯深度基线 | 关闭 Pose/Seg，几何平面和结构候选仍可运行；比较 B53 同一 bag |
| P0-03 | 重力与标定 | 采集时间 TF、IMU 静态重力与地面校验；缺失时降级，不能假装水平 |
| P0-04 | 结构优先 | 垂直侧面与截面宽度联合，200/350/700/900/550 mm 假设；双色顶不拆、同色基可推断拆层、并排宽体不能冒充顶；制造公差与测量置信区间分离 |
| P0-05 | 颜色/方向 | 真实实物验证红蓝侧面与纯色顶面映射；红上/蓝上/双色朝上/倾斜/未知独立状态；局部自适应颜色；不假设顶面可见 |
| P0-06 | 部分观测 | 预测三层与直接观测分开；视野外保留历史并衰减；反证撤销；不凭局部红色证明完整底层 |
| P0-07 | Pose/Seg 辅助 | 原始1280图 ROI 只在合适时裁切，映射关键点与内参；独立几何不依赖网络；消融 Geometry/Pose/Seg/All |
| P0-08 | 槽位世界模型 | 实测地图、采集 TF、3D 占用与侧面高度带；槽位 ID、层级、状态、颜色、占用体、边界余量、观测时间和协方差；遮挡不是空 |
| P0-09 | 近距位姿 | 正常堆叠重力约束 x/y/yaw；夹持、歪斜、散落完整6DoF，双色语义对称限制；Min-Z 失效时不沿用过期位姿执行 |
| P1-01 | 传递区 | BR 自主观察真实物料、完整入区与可达证据 |
| P1-02 | 五色石、基座 | 复用已有模块；规则尺寸和真值验收 |
| P1-03 | C线接口及双相机 | SlotState/物料候选/禁入体/事件正式定义、来源和 TTL，任务层独立审批；双相机互不饥饿 |
优先保留 B53 速度优势，实时目标 30 FPS 但不得伪报离线性能。先量化再改模型；按 case_04 类硬负样本真实标注，采集段隔离。建议 0.6/0.8/1.0/1.5/2/3m 各10s，单次固定场景、测距及相机姿态单独记录。75 mm 是标称居中余量而非算法容差，边界误差应明显低于实际剩余安全余量。成功率、保护法则与收益优先级由 C 线按规则和实测节拍决定。

## 第一阶段实际实现
新增 scripts/b54_depth_core.py 与 scripts/b54_depth_baseline.py；从 B53 sqlite3 bag 只读离线抽样，输出逐帧 JSONL、CSV、summary.json。无 YOLO、无 ROS 节点、无控制器；仅用 Humble 消息反序列化。按 frame/stamp 查最近 CameraInfo（12ms），严格图像尺寸/内参/畸变验证。默认只统计深度质量；需用户明确提供光学坐标系 up 向量，或用 --assume-level 明确实验室假设才能运行垂直平面 RANSAC。固定种子，12mm点到面门限，像素连通拆分，1–99%分位宽高。350/700/200仅是尺寸候选，不是物料身份或全塔确认。像素 ROI 可用于诊断，但不是真实槽位。当前 .35–4m 处理区间为848×480实验初值，valid_fraction 统计所有正有限值，usable_fraction 另记；有效率不等于正确率。尚未实现姿态自动标定、层间接触、RGB颜色、整塔组合、持续跟踪、实时 C++ 接入。平面合并、遮挡与背景误候选需后续回放修正。没有读取用户真实 bag，不宣称准确率提高。
测试：cd scripts && OPENBLAS_NUM_THREADS=1 python3 -m unittest -v test_b54_depth_core
回放：source /opt/ros/humble/setup.bash；OPENBLAS_NUM_THREADS=1 python3 scripts/b54_depth_baseline.py /data/workspace/nvwa_test_data/tower_test_01 --out /data/workspace/nvwa_test_data/b54_run_01 --assume-level
若相机不水平，去掉 --assume-level 先统计质量，或提供测量 --up X Y Z。不要把相机俯仰角凭空填入。默认每5帧抽样、最多120帧，--every 1 可逐帧；--roi X0 Y0 X1 Y1 可统计目标ROI有效率。输出路径必须不存在。当前不支持 MCAP；不会修改 bag 或启动摄像头。合成测试三项实际通过；ROS bag 读取与实机数据未测试。

## 第二阶段更新
见 [B54_DEPTH_V2.md](B54_DEPTH_V2.md)。保留 V1 对照；V2 加入局部法向筛选、结构候选、逐帧指标及标注图。P0-02/04 有初步离线实现，尚未通过真实数据验收；P0-03、05及后续任务未完成。

## Live-first update
Use scripts/b54_camera.sh for every interactive iteration. Offline replay is optional regression evidence, not a prerequisite to view the camera. See B54_LIVE.md. Next priorities: organized local patch proposals including visible horizontal faces, measured gravity, then motion-compensated temporal evidence. Do not infer unseen top surface or fuse unrelated camera frames.

## 强制语言约束 / C++ runtime
全部实时感知、融合、跟踪、可视化使用 C++17/CUDA。Python 仅离线评测/测试，ROS launch 配置除外。不再使用 Python 实时节点。见 B54_NATIVE_CPP.md。区域生长原生基线已接入，待完整编译与相机验证；IMU/TF、时序融合及正式决策仍未完成。

## 实时回归纠正（优先于旧章节）
默认恢复既有 B53 C++ Pose/Seg/Depth 融合、棱线、三维角点、尺寸、方向证据和实时上下画面。B54 区域生长仅显式实验模式，不抢占默认计算资源。原任务分析要求高频局部深度（现有网络/track ROI），低频独立全图补漏，互相验证而非替换。后续先保持已实测能力，再逐项加入局部候选、重力、时序及整塔结构；未经真实摄像头对照不得切换默认链路。所有实时模块 C++17/CUDA，Python仅离线测试与ROS启动配置。不要求用户反复回放作为实时调试前置。

## 局部优先、补检不抢占主链路
本轮将原有补检移到正常 Seg/重建实例的完整几何处理之后，只使用剩余24ms预算（补检启动软上限7ms，单次拟合不可抢占）。高频局部 ROI 由未关联 Pose 或最近150ms的三维 track 提示生成；最多2个轮转ROI，默认4像素步长，拒绝触及ROI边缘的人工裁切。全图仍独立每200ms至多一次、8像素步长，优先保证周期性搜索机会，每帧最多接受一个候选。补检仍走原有测量/CAD/双色证据和融合，已处理主实例的关联不改写。新增诊断字段 primary_geometry_ms、primary_processed、rgbd_recovery_local_scans、rgbd_recovery_ms、rgbd_recovery_skipped。历史框仅候选提示，不代表当前存在或运动预测。尚无TF运动补偿，固定光学坐标下短时近似，实拍耗时/召回待验收。保持GUI、启动脚本和棱角求交源码不变。

## 尺寸否决后的正向物料恢复
实机反馈：纯蓝/红方块已经否决TOP却仍未知。原逻辑只在完整CAD成功时有正向base票，导致部分可见面全部被拒。现在单个纯色区域若存在可信260–400mm尺度（两对边或测得棱，或多平面轮廓）且已否决TOP，可以产生红/蓝350类别候选，即使CAD未求出。超长合并区、无颜色证据仍拒识。可信颜色与正向base尺度冲突于网络时，重新分类而不只是删除TOP票。类别不等于姿态，未拟合CAD不伪造中心/角点/塔支撑，连续帧确认仍保留。窗口与启动不变。
## 整塔与单块稳定性增量
实机截图已经出现3/3 R-R-T、RGB/Pose/Seg 30 FPS、深度24 FPS；不代表全场景验收。对于当前仍有相容CAD、三维/二维唯一匹配且无反证的已确认物料，最多保持两次类别不确定观测的身份；不输出当前稳定类别，恢复正向证据后可继续确认。整塔候选允许使用这些当前CAD加短时身份，标记推断；没有当前CAD、缺失目标、类别/颜色/尺寸反证即不能靠历史补层。翻转仍只使用当前稳定类别，未放宽其门控。完整可见同色双层按测得总高度中点生成推断接缝，底部出画仍按上层标称350mm；原CAD和支撑检验保持不变。仅改算法与测试，GUI和相机启动不变。

## 水平面证据与装配语义修复
外部只读测试报告 native organized fixture PASS、848×480 stride4 约4.5ms、stride2 14.9ms；不是默认双模型融合的全链路基准。实验性区域生长的水平面高度改为 optical up·center，向上、完整200mm面可作为名义顶块候选参与装配，真实底面未观测仍标记推断；侧面/顶面空间一致时合并，不重复计数。水平面局部5°及纯色候选独立记录，未验证重力绝不等价于正式 DIRECT_TOP_FACE。组件索引改为连续计数排序，避免 N 个 vector 分配。默认 B53 深度主链路的既有测量轮廓也利用完整、掩膜覆盖的向上面直接颜色与双色轴交叉验证；冲突取消方向，不抹掉已获得的物料身份。保留侧面推断和全部原几何/GUI/启动。正式 world 仍需要实测地图、采集 TF、原始 CAD pose/index、逐面深度支持及语义一致性；不把实验候选写入正式证据话题，不伪造 DIRECT_TOP_FACE。新增用例待本地编译验证，性能增益未实测。

## 当前帧结构候选与逐塔顶方向共识
实拍反馈：下方塔顶标签出现、整塔2/3 R-R，RGB/Pose/Seg 30FPS，深度26FPS、约5ms，截图上下/侧栏时间独立，不可判定同一帧根因。修复结构装配等待稳定分类造成的额外延迟：当前真实CAD及正向类别（TOP须双色且无否决、BASE须一致纯色）可作为推断层参与原有接触检验，不改变稳定分类或正式授权。诊断区分缺CAD、缺类别、倾角、名义接触与实际 footprint 接触。局部方向共识按track独立维护，当前正向证据即可积累，缺失/反证/重复身份取消该轨迹，稳定类别达到后才输出局部方向；全场唯一塔顶的全局flip门控及原GUI字段不变。局部方向仍依赖水平假设，不是执行许可。未改GUI/相机启动/棱角或CAD核心。待实机验证，不假设此改动解决全部2/3情况。

## 实时任务提示（用户明确要求的文字增量）
原右侧面板底部增加目标颜色/当前朝向、大号任务状态、下一步建议。目标读取已有 B53_TARGET_UP 环境变量（默认启动红上，可显式蓝上）；无有效证据、方向未确认、多塔候选或指定槽位尚未绑定时明确暂停判断。仅现有全局 flip_ready 与唯一稳定塔顶当前 up 一致时比较颜色，显示无需翻转/需要翻转/需调整侧面；这些均为只读提示，非机械臂执行授权，未校验重力和真实支撑时仍需复核。局部共识只作提示，不代替全局门控。未更改双画面、字体、窗口大小、调度及原深度标注。尚待本地编译与实拍验证。

## 低视角水平面守卫修复
外部验证报告 test_preview_top_orientation 在 03bf61f 的水平面用例失败，旧入射角 0.25 门限挡住约0.09的可见顶面。仅对水平假设下完整、有效掩膜、朝上且非完全掠射的面允许通过该门，保留两种颜色估计器的凸四边形/投影面积门限和直接顶面90%掩膜支持门。侧面门限不变，底面不能绕过，纯色不能单独证明塔顶身份，正式地图与执行授权不变。补充无掩膜、掩膜缺失、轮廓顺序、底面反例。将该测试注册为 nvwa_common CTest（现有 cpp-build.yml 已调用 colcon test --packages-select nvwa_common）。不把测试加入摄像头启动脚本，不修改GUI。外部报告为用户提供，当前容器无Eigen/OpenCV C++头文件，新增用例尚未实际执行；CI结果需独立核实。

## 任务提示长期待确认：物理目标与方向补救
实拍出现一座塔却显示多塔顶待选：旧提示把所有 top_candidate（含未核验 Pose/Seg）计作独立物理对象，并依赖全局唯一候选 flip_ready。新增 physical_top 只计本帧正向尺寸/双色分类；保留原全局门控不变。唯一物理塔顶当前方向可显示明确“初判”，逐track局部共识完成则显示“局部”建议；无方向时说明证据原因，真正多个物理塔顶仍不自动选目标。保留中文布局和原深度绘制，局部建议不代表机械臂执行或场地绑定。新增同帧 CAD 表面颜色补救：仅已通过200mm CAD、无尺寸否决时使用实际采样RGB-D点，面内两半各至少12点及覆盖网格，双色纯度与轴一致性验证，不能用纯色/空洞/未观测面推断方向。原测量方向证据冲突不由补救覆盖。当前重力仍为水平假设，完整编译及实拍待验证。

## 蓝方任务目标与 YAML bringup
实拍 30FPS、B-B-T 3/3、局部方向5/5、当前蓝上却建议翻转，根因是启动默认 RED_UP，并非蓝色识别错误。默认 configs/bringup/b54_camera.yaml 的 team_color: blue 生成 BLUE_UP；换红方只改 red。队伍不从底层颜色推断。target_tower=0 为单目标实验。启动器一次性安全解析 YAML、显式传入既有 IPC/DDS 启动，配置文件覆盖旧环境变量；不启动 Python 感知/GUI。保留 B53 原脚本默认值供历史对照。脚本 b54_build.sh 封装原编译命令。geometry.optical_up 只用于实验几何，默认主链仍是未校验水平假设。
参考 ByteTrack (https://github.com/FoundationVision/ByteTrack) 两阶段关联思路，在原 C++ tracker 加入强物理证据优先匹配（同类别、尺寸、三维、像素重叠、无反证）；弱候选只能争剩余ID，仍保留双向唯一性，不引入新依赖、不用历史补造当前类别。PCL organized plane segmentation / integral image normals (https://pointclouds.org/documentation/tutorials/normal_estimation_using_integral_images.html) 适合作为后续补检法向优化参考；RealSense ROS IMU (https://github.com/realsenseai/realsense-ros) 需先完成采集坐标外参和静止/运动质量判定，未直接打开并伪造重力。GUI源码未修改，正式执行门控未改。
补充：实验查看器同步门仍固定12ms，YAML sync_tolerance_ms 目前只用于默认主融合。两阶段匹配后，未匹配历史身份的休眠判定仍看完整候选竞争矩阵，避免被第一阶段已配对候选遮蔽。配置校验单元测试单独运行，不进入摄像头启动。
## 原始双模型白框与重复 TOP 候选传播
实拍上方出现大红色区域的 TOP? S- 白框，真实塔顶由下方 RGB-D 找到。白框源于无唯一配对/分类共识，旧标签仍复用原始模型类别。上方独立帧仅增加同帧 RGB 颜色候选提示（纯红、纯蓝、双色/未知），不把颜色当尺寸证明，不改模型、原始输出、布局或下方棱角渲染。几何工作线程对未配对 TOP 额外检查当前正向尺寸/纯色已证明的塔基掩膜覆盖：至少85%覆盖、已知TOP重叠不足5%、不允许大面积出画；满足时只排除已解释重复候选，不增加新的物料或执行权限。其他未核验候选保留，严格全局门控仍然有效。新增 pose_top_explained_by_base 诊断和回归用例。400mm区域上限、重力及颜色轴方向判据本轮不改；上方真实模型漏检需困难样本再训练，不宣称本轮修复权重。
