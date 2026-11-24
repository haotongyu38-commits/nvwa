# R7（`nvwa_vision`）缺陷审计

> **摘要**：CRITICAL 1 / HIGH 8 / MEDIUM 9 / LOW 3，共 21 条。
> 最关键的 3 条：**① 视觉伺服直接下发速度、`VelocityArbiter` 只有库和单测却没有任何运行入口**
> （NVWA-AUDIT-001）；**② 相机掉帧的 2.9 Hz 结论已被 DDS SHM 修复推翻，但原审计文档未撤回**
> （NVWA-AUDIT-002）；**③ 配置里未标定的头部外参绕过 `CameraExtrinsic::usable()` 契约直接进几何链，
> 而所有事实发布头恒写 `base_link`**（NVWA-AUDIT-003）。
>
> 审计基线：`nvwa_vision` @ `7b176a05ff46d915628787916b7c2a8ff8da147c`（分支 `integration/w1`，
> 未提交改动 196 条，见 `source_inventory.md` §1）。**本轮未跑任何构建或测试**（只读审计约束），
> 因此"已修复"仅指代码与回归测试存在，不代表当前 HEAD 的测试为绿；无证据项一律标 `NOT_VERIFIED`。
>
> 所有 `source_file` 路径相对 `/data/workspace/nvwa_vision`。

---

```yaml
issue:
  id: NVWA-AUDIT-001
  source_repository: nvwa_vision
  source_file: "src/custom/control/meic_vision_servo/src/servo_node.cpp:996-1062"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: VELOCITY_OUTLET
  severity: CRITICAL
  title: 视觉伺服节点自己发速度（Twist 话题 + 串口直写），速度仲裁器只有库和单测、没有任何运行入口
  evidence: |
    (1) 唯一的运行时可执行文件是 `logo_servo_node`：`src/custom/control/meic_vision_servo/CMakeLists.txt:113`
        `add_executable(logo_servo_node ...)`；全包另有 `logo_build_engine`(:197)、`logo_backend_bench`(:222)，
        没有任何 arbiter 可执行文件。launch 也只起 `logo_servo_node`
        （`src/custom/control/meic_vision_servo/launch/servo.launch.py:36-39`）。
    (2) servo_node 直接发布速度：
        `servo_node.cpp:1013` `velocity_pub_->publish(message);`（ServoVelocity）
        `servo_node.cpp:1015-1018` 构造并发布 `geometry_msgs::msg::Twist`：
            geometry_msgs::msg::Twist twist;
            twist.linear.x = engaged ? vx : 0.0;
            twist.angular.z = engaged ? wz : 0.0;
            twist_pub_->publish(twist);
        默认话题见 `include/meic_vision_servo/servo_config.hpp:83-84`：
            velocity_topic{"/nuwa/br/cmd_vel_servo"};
            twist_topic{"/nuwa/br/cmd_vel_logo"};
    (3) 同一函数里还有**第二条出口**：串口直写速度给下位机（`servo_node.cpp:1022-1062`，
        `SendData frame{}; frame.vx_mmps = clamp_i16(vx * 1000.0); ... usart_.send(frame, serial_error)`），
        该路径完全不经 ROS、更不经仲裁器。默认 `serial.enabled: false`
        （`config/servo.yaml:133`、`include/meic_vision_servo/servo_config.hpp:116`），
        即**默认配置下真正的速度出口是 `/nuwa/br/cmd_vel_logo` 这条 Twist**。
    (4) `VelocityArbiter` 的存在范围只有：头文件声明
        （`include/meic_vision_servo/velocity_arbiter.hpp:1-12` 明确写「唯一的速度出口…视觉节点**不绕开它**直接抢控制权」）、
        实现（`src/velocity_arbiter.cpp:23/29/34`）、单测（`test/test_velocity_arbiter.cpp`，4 例）。
        全仓 grep `VelocityArbiter` **没有任何 `make_unique`/栈对象实例化**，也没有节点订阅它。
    (5) 现有测试反向确认了这条缺口：`src/custom/mission/nuwa_mission_runner/test/test_node_wiring.cpp:236-239`
        断言任务层**不得**订阅 `/nuwa/br/cmd_vel_servo` 与 `/nuwa/br/cmd_vel_logo`
        —— 即"没有人仲裁、任务层也不敢听"，两个速度出口处于无人监管状态。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && grep -rn 'VelocityArbiter' src/ --include=*.cpp --include=*.hpp"
    - "观察：只命中 velocity_arbiter.hpp / velocity_arbiter.cpp / test_velocity_arbiter.cpp / chassis_align.hpp 的注释，无实例化"
    - "grep -n 'add_executable' src/custom/control/meic_vision_servo/CMakeLists.txt  → 只有 logo_servo_node / logo_build_engine / logo_backend_bench"
    - "sed -n '996,1062p' src/custom/control/meic_vision_servo/src/servo_node.cpp → Twist 发布 + 串口直写两条出口"
    - "ros2 launch meic_vision_servo servo.launch.py 后 ros2 topic echo /nuwa/br/cmd_vel_logo：（NOT_VERIFIED，本轮未跑；需实机或 mock:=true 才可复核）"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_navigation/velocity_arbiter"
  required_tests:
    - "tests/ros_integration/ 下断言：全仓唯一 `cmd_vel` 发布者只有 velocity_arbiter 节点（订阅 /rosout 与 topic graph，比对 publisher 数量 == 1）"
    - "tests/unit/velocity_arbiter 下断言：ALIGN 请求在 ESTOP 生效时必须被压制为 engaged=false，且超时请求不得沿用上一帧速度"
    - "tests/ros_integration/ 下断言：视觉伺服节点只发『对位请求』，其节点名不出现在任何 /cmd_vel* 话题的 publisher 列表里"
```

```yaml
issue:
  id: NVWA-AUDIT-002
  source_repository: nvwa_vision
  source_file: "docs/audit/w1_c1_camera_throughput.md:5-7"
  source_commit: "4afea5ce702018c122a83f77291bd4f32d31bf19 (该文件最后修改)；当前 HEAD 7b176a05"
  category: CAMERA_SYNC
  severity: HIGH
  title: "「RGB 2.9 Hz / Depth 1.2–1.7 Hz」的测量方法无法区分 DDS 投递丢帧与相机侧丢帧，据此得出的 USB 自动挂起结论已被后续实验推翻，但原文档未撤回"
  evidence: |
    (1) 原始记录确实在 `docs/audit/w1_c1_camera_throughput.md`：
        §3 阶段 A（仅驱动、单实例、60 s）：RGB `170 帧 / 2.90 Hz`、Depth `68 帧 / 1.16 Hz`，
        帧间隔 p95 `799.9 ms` / `3600.0 ms`（文件 :63-69）；配对超 60 ms 的深度帧 `12/68`（:78）。
        §5 A2（关点云）：`2.93 / 1.72 Hz`（:100）；A4（720P）：`1.12 / 1.35 Hz`（:120）。
        → 「~2.9 Hz / 1.2–1.7 Hz」即取自这三组。
    (2) 该文档的推断链有方法学缺陷。:40-51 用「采集节拍(header.stamp) 2.99 Hz」与「接收节拍(单调钟) 2.99 Hz
        **完全一致**」推出「订阅端没有拖慢测量结果，驱动的确只交付约 3 Hz」，并进一步说
        「丢帧发生在 stamp 层面（相机侧或驱动侧）」。但**帧在 DDS 传输层被丢弃时，
        订阅端既收不到消息、也就看不到那些 header.stamp**，两套节拍必然同步缺失——
        两套一致根本不能排除投递丢帧，这条推理对两类根因是不可区分的。
    (3) 后续实验直接证伪了原结论：`docs/audit/dds_frame_delivery.md:5-9`
        「**相机一直是满帧的（15 Hz）**。此前所有'帧率只有 2 Hz'的现象，全部来自 ROS 2 Fast DDS
        无法投递 3.69 MB 的图像帧，与相机、USB、线材、CPU 无关。」
        证据 A（:18-24）直接读已录 bag 的时间戳跨度、不经订阅端：
        `records/20261121_142058/bag` 1501 帧 / 100.7 s = **14.90 Hz**；
        `records/20261121_193111/bag` 739 帧 / 49.3 s = **14.98 Hz**。
        证据 B（:32-45）：不设 SHM profile 时 12 s 收到 **0 条**；启用 512 MB SHM 后
        `/rgb/image_raw` 实收 15.00 Hz、丢帧 -0.1%、55.55 MB/s。
        并且 `dds_frame_delivery.md` 的「被排除的假设」表(:49-58) 明确排除了 USB 自动挂起：
        「换端口无效；dmesg 无 error -71 / reset SuperSpeed」。
    (4) 但 `w1_c1_camera_throughput.md` 至今仍以未加修订的文面保留相反结论：
        :5-7「现行首要嫌疑是 USB 自动挂起（需 root，未验证）」；
        :131「H4：USB 自动挂起（当前首要嫌疑，未验证）」；
        :192 测试矩阵 A5 仍标 `BLOCKED（需 root）`；
        :196-205 结论与建议仍要求「必须由有 root 的人执行的唯一动作：echo on | sudo tee ...」。
        两文件同目录、后者(`dds_frame_delivery.md` 提交 2026-11-21 20:58)晚于前者(2026-11-20 18:27)，
        前者**没有**任何指向后者的修订说明。
    (5) 现场复核（同仓库另一文档）：`docs/audit/field_test_20261121.md` A 组
        `RGB 716 帧 / 15.01 Hz`、`Depth 716 帧 / 15.01 Hz`、时间戳配对 ≤60 ms `60/60`、
        `null capture` 错误 0，判定 PASS。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && git log -1 --format='%h %ci %s' -- docs/audit/w1_c1_camera_throughput.md docs/audit/dds_frame_delivery.md"
    - "观察：前者 4afea5c 2026-11-20 18:27，后者 a112d61 2026-11-21 20:58"
    - "sed -n '40,51p' docs/audit/w1_c1_camera_throughput.md   # 两套节拍一致 => 订阅端无责 的推理"
    - "sed -n '18,24p' docs/audit/dds_frame_delivery.md          # bag 时间戳跨度 14.90 / 14.98 Hz"
    - "grep -n 'USB 自动挂起\\|BLOCKED（需 root）' docs/audit/w1_c1_camera_throughput.md"
    - "必要时现场复核：source setup.bash && tools/run_pipeline_probe.sh 15 debug:=false，三行均应 ~15.00 Hz"
  status: FIXED_IN_R7
  target_module: "nvwa_br/nvwa_br_perception（诊断口径）+ nvwa_br/nvwa_br_bringup/config（DDS 配置与自检）"
  required_tests:
    - "tests/hardware_regression/ 下加：不设 FASTRTPS_DEFAULT_PROFILES_FILE 时必须**明确报错退出**，不得静默产出全过期事实"
    - "tests/ros_integration/ 下加：input_rate 诊断中『相机时间戳帧率』与『实收帧率』两者都必须上报（缺任一路即 FAIL），单看收到条数不算通过"
    - "tests/unit/ 下加一个纯函数用例：给定『发送端 N 帧 / 接收端 M<N 帧 且两套时间戳同步缺失』的样本，判定函数必须返回 DELIVERY_LOSS 而不是 CAMERA_DROP"
```

```yaml
issue:
  id: NVWA-AUDIT-003
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_vision_core/src/pipeline.cpp:171-178"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: TF_FRAME
  severity: HIGH
  title: 配置里未经标定的头部外参绕过 CameraExtrinsic::usable() 契约直接注册进 FrameGraph，且所有事实发布头恒写 base_link
  evidence: |
    (1) 配置层的 `Extrinsic` 只有两个字段，**没有** `measured`、**没有** `origin`：
        `src/common/meic_vision_common/include/meic_vision_common/config.hpp:339-342`
            struct Extrinsic { Vec3 translation; std::array<double,3> rpy{{0,0,0}}; };
        根配置 `VisionConfig::head_to_base`（同文件 :352），解析在
        `src/common/meic_vision_common/src/config.cpp:421-431`（只读 translation/rpy）。
        而契约层 `camera_frame.hpp:52-67` 要求 `usable()` 四条同时成立
        （`measured` + 来源非 NONE + `origin` 非空 + 六自由度全有限，见
        `docs/audit/review_round3.md` R3.1.2）。配置这条路径**完全不经过**该契约。
    (2) 这份外参被直接 broadcast 成 `base_link <- head_frame`：
        `src/custom/perception/meic_vision_core/src/pipeline.cpp:171-178`
            frames_.broadcast(config_.base_frame, config_.head_frame,
                common::tf::Transform::from_rpy(config_.head_to_base.translation, ...));
        该 FrameGraph 是**纯函数路径**（回放、合成场景、devtools、任何不带 stamp 的查询）的唯一外参来源。
    (3) 该数值来源不可追溯且机型不符：`src/action/bringup/meic_vision_bringup/config/vision.yaml:44-46`
        `head_camera_to_base: {translation: [0.22, 0.00, 1.28], rpy: [-1.5707963, 0.0, -1.5707963]}`，
        上方注释自称「D435i 光学系 X右/Y下/Z前 的典型装法」「必须用标定脚本实测替换」，
        而头部相机在同文件 :41 声明为 `type: azure_kinect`。
        风险量级有 R7 自己的记录：外参缺平移时 0.10 m 安装 → 目标位置带 10 cm 系统偏差
        （`docs/audit/review_round3.md` R3.1.1 表）。
    (4) 发布头上的 `base_link` 是**无条件**写的，不随外参可用性变化：
        `src/custom/perception/meic_vision_detector/src/node.cpp:3420`
            blocks.header = make_header(base_frame_, snapshot.stamp_s);
        同类：`:3428`（TowerArray）、`:3436`（SlotRecordArray）、`:3444`（VisionEventArray）；
        `:2360` `orientation.frame_id = base_frame_;`、`:2446` `const std::string frame_id = base_frame_;`。
        即：即便几何来自"配置里的未标定外参"，事实仍声明自己在 `base_link`。
    (5) 已做对的部分（不能算缺陷）：带采集时刻的查询**不回退**配置外参——
        `node.cpp:3362-3369` 在 `stamp_s.has_value()` 时直接 `return std::nullopt`，
        `static_fallback`（`:3372-3389`）只在**无 stamp** 时生效，且只对 `base_link<-头部` 这一条。
        真机缺 TF 时测量会被正确拒绝（`:1694-1699` → `NO_TF`）。
        真机 bag 实测确认缺链：`docs/audit/camera_only_real_geometry.md:11-13`
        「真实 bag 缺 `base_link -> rgb_camera_link` 的 TF 链（`/tf=0`，`/tf_static` 19 条无外参）」。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '339,342p' src/common/meic_vision_common/include/meic_vision_common/config.hpp"
    - "sed -n '171,178p' src/custom/perception/meic_vision_core/src/pipeline.cpp"
    - "sed -n '41,46p' src/action/bringup/meic_vision_bringup/config/vision.yaml"
    - "grep -n 'make_header(base_frame_' src/custom/perception/meic_vision_detector/src/node.cpp  → 3420/3428/3436/3444"
    - "sed -n '3352,3369p' src/custom/perception/meic_vision_detector/src/node.cpp  # 确认 stamped 路径不回退"
  status: OPEN
  target_module: "nvwa_common/nvwa_facts/nvwa_camera_frame（契约）+ nvwa_br/nvwa_br_perception（适配）"
  required_tests:
    - "tests/rgbd_geometry/ 下加：外参未标定（measured=false 或 origin 为空）时，任何把点转 base_link 的调用必须返回全 NaN，且产出的 frame_id 必须是 '<cam>_optical_frame' 而不是 base_link"
    - "tests/unit/nvwa_facts 下加：发布头的 frame_id 与几何实际所用外参同源（同一对象给定，断言两者一致；构造一个 origin 为空的配置断言拒绝）"
    - "tests/ros_integration/ 下加：/tf 为空时全部事实帧必须为 UNKNOWN 且诊断码为 TF_UNAVAILABLE，不得出现 frame_id=base_link 的非 UNKNOWN 事实"
```

```yaml
issue:
  id: NVWA-AUDIT-004
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_vision_detector/launch/detector.launch.py:1-120"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: TF_FRAME
  severity: HIGH
  title: "detector.launch.py 完全不暴露 head_frame/base_frame，而 vision.yaml 默认帧名与 Azure Kinect 实际帧名不一致 → E-11（世界状态永远 UNKNOWN）可稳定复发"
  evidence: |
    (1) 感知包自己的 launch **没有任何帧名参数**：
        `grep -n 'frame' src/custom/perception/meic_vision_detector/launch/detector.launch.py` → 无输出。
        也就是说 head_frame/base_frame 只能来自 `vision.yaml` 或手工 `--ros-args -p head_frame:=...`。
    (2) `vision.yaml` 的默认值与 Azure Kinect 实际发布值不一致：
        `src/action/bringup/meic_vision_bringup/config/vision.yaml:20` `head_camera: head_camera_link`
        而 `src/action/bringup/meic_vision_bringup/launch/real_kinect.launch.py:161`
        `DeclareLaunchArgument("head_frame", default_value="rgb_camera_link", ...)`。
    (3) 只有 bringup 的 launch 会覆盖它（`real_kinect.launch.py:229` 把 `head_frame` 传进节点），
        感知包自带的 `detector.launch.py` 不会。于是「单包联调」这条路径直接踩 E-11。
    (4) R7 自己的故障库已记录该现象与代价：
        `docs/error/README.md` E-11「`frame_id` 字符串断言不通过 → 世界状态永远 UNKNOWN」
        ——「Azure Kinect 发 `rgb_camera_link`，而 `vision.yaml` 里 `frames.head_camera` 默认
        `head_camera_link`。名字不等 → 每帧判无效」，修法是手动传 `-p head_frame:=rgb_camera_link`。
        **这是"要求人记住"的修法，不是结构性修法**：配置层默认值至今仍是错的。
    (5) 断言的严格性由代码保证（这部分做得对，所以错帧名会静默全拒而不是错算）：
        `node.cpp:3091` `common::tf::require_frame(depth.frame_id, head_frame_, "深度图");`
        `node.cpp:3014-3019` 帧名不等则 `RCLCPP_ERROR ... 拒绝使用（拒绝比错位安全）` 并返回 nullopt。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && grep -n 'frame' src/custom/perception/meic_vision_detector/launch/detector.launch.py  # 无输出"
    - "grep -n 'head_camera:' src/action/bringup/meic_vision_bringup/config/vision.yaml  # head_camera_link"
    - "grep -n 'head_frame' src/action/bringup/meic_vision_bringup/launch/real_kinect.launch.py  # default rgb_camera_link"
    - "read `docs/error/README.md` 的 E-11 小节"
    - "实机复核（NOT_VERIFIED，本轮未跑）：ros2 launch meic_vision_detector detector.launch.py 接 Azure Kinect，观察日志是否出现 DEPTH_FRAME_MISMATCH 且 SlotRecordArray 全 UNKNOWN"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_bringup/config + nvwa_tr/nvwa_tr_camera"
  required_tests:
    - "tests/ros_integration/ 下加：启动后断言每个相机话题的 header.frame_id 与节点配置的 head_frame 一致，不一致直接 FAIL（不得只在运行日志里 warn）"
    - "tests/unit/ 下加：解析 launch/config 后断言 `frames.head_camera == 驱动实际 frame_id`，取值由同一份驱动参数导出而不是两处各写一遍"
    - "tests/ros_integration/ 下加：detector 单包 launch 且不改任何参数时也必须能产出非 UNKNOWN 事实（防止再退回『必须手工传参』）"
```

```yaml
issue:
  id: NVWA-AUDIT-005
  source_repository: nvwa_vision
  source_file: "src/common/meic_vision_common/src/terminal.cpp:96"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: RULE_CONSTANT
  severity: HIGH
  title: 规则版本在代码常量（V3）、终端面板文案（硬写 V2）、运行配置（version V2 且源文件路径不存在）三处互不一致
  evidence: |
    (1) 唯一来源是 V3：`src/common/meic_vision_common/include/meic_vision_common/rules.hpp:50-51`
            inline constexpr const char * RULEBOOK_VERSION = "V3";
            inline constexpr const char * RULEBOOK_REVISION_DATE = "2026-11-05";
        常量本体也确为 V3：`:73-75` `STONE_DIAMETER_M = 0.210`、
        `STONE_DIAMETER_RANGE_M{{0.207, 0.213}}`、`STONE_MASS_G{{260.0, 280.0}}`；
        `:113` `central_base_hole_depth_m = 0.060`；快照测试 13 例
        （`test/test_rules_v3_snapshot.cpp:19-186`）逐项钉住 V3。
    (2) 终端面板**硬写 V2**：`src/common/meic_vision_common/src/terminal.cpp:95-97`
            "║  规则版本 V2（3.1.2 时长 " + fixed(rules::MATCH.duration_s, 0) + "s；"
        注意同一行里时长/件数是读常量的，只有版本字符串是硬写的。
        另一处：`terminal.cpp:270` `lines.push_back(paint(Palette::BOLD, "与视觉相关的 V2 条款"));`
        `RULEBOOK_VERSION` 在全仓只被两处引用：`rules.hpp:50` 定义处、`terminal.cpp:412`（另一个面板字段），
        **banner 没用到它**。
    (3) 迁移记录声称已改，但只改了一半：
        `docs/audit/rules_v3_diff.md:70-71`
        「`terminal.cpp` 启动自检的「规则与配置」行改为读 `rules::RULEBOOK_VERSION`（不再硬写 V2）」。
        实测第 96 行仍是硬写 V2。文档的这条声明**不成立**。
    (4) 运行配置仍是 V2 且引用两个**不存在**的路径：
        `src/action/bringup/meic_vision_bringup/config/vision.yaml:1` `# MEIC_vision 运行配置（V2 规则对齐版）`
        `:8-10`
            rules:
              version: V2
              source: docs/rules/robocon2026_jingsai_rules_V2.pdf
        验证：`find . -name 'rules.py'` → 无输出；`ls -d docs/rules` → `No such file or directory`；
        `find . -name '*V2*'`（排除 build/install）→ 无输出。
        文件第 3-6 行还写「规则依据见 meic_vision/rules.py 与 docs/rules_alignment.md」，前者亦不存在。
    (5) 附带：`src/custom/perception/meic_vision_detector/config/detector_params.yaml:4`
        「（规则常量在 meic_vision_common 的 rules 里，带 V2 条号）」、
        `src/custom/mission/nuwa_mission_runner/include/nuwa_mission_runner/guards.hpp:1`
        「把 V2 里最容易犯规的约束…」——同类的 V2 注释残留。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '95,97p;270p' src/common/meic_vision_common/src/terminal.cpp"
    - "grep -rn 'RULEBOOK_VERSION' src/   # 只 4 处命中（定义/测试/terminal.cpp:412）"
    - "sed -n '1,12p' src/action/bringup/meic_vision_bringup/config/vision.yaml"
    - "find . -name 'rules.py' -not -path './build/*' -not -path './install/*'   # 空"
    - "ls -d docs/rules   # No such file or directory"
  status: OPEN
  target_module: "nvwa_common/nvwa_facts（或 field/generators/gen_rules.py 生成物）"
  required_tests:
    - "tests/unit/ 下加：从 rules_v3.yaml 生成的头文件里 RULEBOOK_VERSION 必须等于生成器输入的版本字段（回退到 V2 立刻红）"
    - "tests/unit/ 下加：把 banner/面板文案的版本串纳入断言（terminal 输出的那一行必须含 RULEBOOK_VERSION）"
    - "tests/unit/ 下加：断言运行配置文件里不再存在任何 `version:` 手写字面量（版本只能来自生成物）"
    - "tests/unit/ 下加：断言配置中引用的每条文件路径真实存在（`std::filesystem::exists`），防止再出现 `rules.py`/`docs/rules/*.pdf` 这类死引用"
```

```yaml
issue:
  id: NVWA-AUDIT-006
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_vision_core/src/geometry_evidence.cpp:548-565"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: GEOMETRY_GATE
  severity: HIGH
  title: 几何证据的置信度是手写线性公式（0.2+内点率 / 0.35+0.15·面数+0.05·正交对），不符合 conf=exp(-(r/r0)^2) 的残差导出契约
  evidence: |
    (1) 手写公式，`src/custom/perception/meic_vision_core/src/geometry_evidence.cpp:548-565`：
        SINGLE_FACE_ONLY 分支（`:554`）
            evidence.status = "SINGLE_FACE_ONLY";
            evidence.size_evidence = SizeEvidence::PARTIAL;
            evidence.confidence = std::min(0.6, 0.2 + evidence.planes[0].inlier_ratio);
        OK 分支（`:563-565`）
            evidence.confidence = std::min(
                0.95, 0.35 + 0.15 * static_cast<double>(evidence.planes.size()) +
                          0.05 * static_cast<double>(evidence.orthogonal_pairs));
        两者都是常数 + 线性加权，**没有任何残差项**。
    (2) 该结构体其实**已经算出了残差**却没用它算置信度：
        `geometry_evidence.cpp:326` `evidence.rms_error_m = std::sqrt(squared / inliers.size());`
    (3) 全仓唯一合法的置信度来源是残差解析式：
        `src/common/meic_vision_common/src/contracts.cpp:110-120`
            const double limit = std::max(residual_limit, 1e-9);
            const double ratio = std::max(0.0, residual) / limit;
            quality.confidence = std::exp(-(ratio * ratio));
        `FitQuality::from_residual`。对照：`src/custom/perception/meic_vision_core/src/cuboid.cpp:876-885`
        就是正确写法（`confidence *= std::exp(-(ratio * ratio))`，ratio = `fit.rms / config.plane_rms_max_m`）。
        同一仓库里两种写法并存，说明几何证据这条没被改造覆盖。
    (4) 后果（不是"味道不好"而是"会误导"）：`geometry_evidence.hpp:116` 自述
        「`double confidence = 0.0;  // 0~1，仅用于排序/显示，不参与可抓门控`」。
        即它**现在**不直接门控，但它是 `handheld_preview_guard.hpp:41`、
        `debug_view.hpp:299,317-325` 的判定输入，且下游一旦接入就会把
        「面数多」当成「可信」，与 AGENTS.md §3.3 的语义相反（面数多≠残差小）。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '540,570p' src/custom/perception/meic_vision_core/src/geometry_evidence.cpp"
    - "sed -n '320,330p' src/custom/perception/meic_vision_core/src/geometry_evidence.cpp   # rms_error_m 已算出"
    - "sed -n '108,120p' src/common/meic_vision_common/src/contracts.cpp                     # 唯一合法公式"
    - "sed -n '862,884p' src/custom/perception/meic_vision_core/src/cuboid.cpp               # 正确对照写法"
    - "grep -rn 'evidence.confidence' src/custom/perception/meic_vision_core/test/test_geometry_evidence.cpp  # 现有 9 例未断言置信度公式"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry"
  required_tests:
    - "tests/rgbd_geometry/ 下加：构造残差为 0 / r0 / 2r0 的三组合成平面，断言几何证据置信度分别为 1.0 / 0.368 / 0.018（±1e-6）"
    - "tests/rgbd_geometry/ 下加：同一残差下把面数从 1 增到 3，置信度不得上升（防止『面数多=更可信』的回退）"
    - "tests/rgbd_geometry/ 下加：断言 geometry evidence 的 confidence 与 FitQuality::from_residual 对同一 (residual, residual_limit) 输出相等"
```

```yaml
issue:
  id: NVWA-AUDIT-007
  source_repository: nvwa_vision
  source_file: "src/custom/control/meic_vision_servo/src/geometry.cpp:130-134"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: VELOCITY_OUTLET
  severity: HIGH
  title: 距离闭环用 bbox 像素宽度按针孔正对假设反推距离，侧视必然高估，而该量默认参与 ALIGNED 判据并驱动 vx
  evidence: |
    (1) 距离来自像素宽度，不是 PnP：
        `src/custom/control/meic_vision_servo/src/geometry.cpp:130-134`
            // 距离：z = fx * W / w_px（针孔 + 正对假设）。侧视会高估距离，
            // 所以这个量只用于"粗接近"，精对位仍然靠角度闭环。
            if (k.valid() && logo_width_m > 0.0 && sample.width_px >= min_width_px && min_width_px > 0.0) {
              sample.range_m = k.fx * logo_width_m / sample.width_px;
            }
        同一文件的 yaw 也是像素量（`:123-128`）：`sample.yaw_err_rad = std::atan(sample.dx_px / k.fx);`
    (2) 该量默认参与闭环并默认开启：
        `src/custom/control/meic_vision_servo/config/servo.yaml:119` `enable_range_loop: true`
        `:79 logo_width_m: 0.20`、`:85 target_range_m: 0.80`
        `src/custom/control/meic_vision_servo/src/servo_node.cpp:439-444`
            const bool range_valid = std::isfinite(sample.range_m) && config_.enable_range_loop;
            if (range_valid) { range_error = sample.range_m - config_.target_range_m;
                               vx = range_pid_.update(range_error, dt); }
    (3) ALIGNED 判定把该量当硬条件，且注释明确说改过：
        `servo_node.cpp:450-454`
            const bool range_aligned = config_.enable_range_loop && range_valid &&
                std::fabs(range_error) <= config_.range_tolerance_m;
            if (yaw_aligned && range_aligned) { state = ServoState::kAligned; wz = 0.0; vx = 0.0; }
        注释（`:446-449`）自述旧实现「会让车停在任意距离并在 LogoOffset.state 里报 ALIGNED」，
        说明这里已经因为同类问题修过一次——但**没有质疑距离的来源**。
    (4) 闭环里"距离"和"侧视偏大"是互相矛盾的需求：正对之前 `width_px` 因透视缩短而变小 → `range_m` 偏大
        → `range_error = range_m - 0.80 > 0` → PID 输出**负 vx**（后退）。代码自身在
        `geometry.cpp:130-131` 承认「侧视会高估距离」，但同一模块把它接进了会改变车体位置的控制环。
        正确做法是用 `pose_pnp.cpp` 的 3D 平移（该文件存在且 14 例测试，
        `test/test_pose_pnp.cpp`），或至少在 |yaw_err| > 死区时禁用距离环。
    (5) 硬约束是口径问题不是速度问题：`AGENTS.md §4`「最后抓取/交接/放置必须用**当前**视觉测量」，
        而"当前视觉测量"在 R7 这条路上就是 bbox 像素宽度。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '120,136p' src/custom/control/meic_vision_servo/src/geometry.cpp"
    - "sed -n '415,470p' src/custom/control/meic_vision_servo/src/servo_node.cpp"
    - "grep -n 'enable_range_loop\\|logo_width_m\\|target_range_m' src/custom/control/meic_vision_servo/config/servo.yaml"
    - "对照：ls src/custom/control/meic_vision_servo/src/pose_pnp.cpp（存在，但控制环未用）"
    - "数值复核（NOT_VERIFIED，本轮未跑）：以 0.20 m 宽 logo 在 30° 侧视下，width_px/fx 相对正对缩短 cos30°≈0.866 → range_m 高估约 15%；需真机或合成投影用例确认"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_navigation/visual_docking + nvwa_tr/nvwa_tr_assist/fine_alignment"
  required_tests:
    - "tests/unit/ 下加合成投影用例：0.20 m 宽目标在 0° / 15° / 30° 偏航下，距离估计误差必须在 ±5% 内（当前 bbox 公式在 30° 下误差约 +15%，会红）"
    - "tests/unit/ 下加：|yaw_err| 超出死区时距离环必须被禁用或输出降级标记，不得进入 ALIGNED"
    - "tests/ros_integration/ 下加：ALIGNED 状态必须携带 source_level，使用像素法测距时不得为 L0_ROI_3D"
```

```yaml
issue:
  id: NVWA-AUDIT-008
  source_repository: nvwa_vision
  source_file: "docs/audit/field_test_20261121.md:40-57"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: GEOMETRY_GATE
  severity: HIGH
  title: 真机实测边长系统性偏大 +25 mm（+7.1%），±15 mm 的尺寸判据在真机上按构不可达；根因已定位但未修
  evidence: |
    (1) 真机结果（`docs/audit/field_test_20261121.md` §C，真值由用户提供 350×350×350 mm）：
        短边 `350 mm` / 真值 350 / 误差 **0 mm** → PASS
        长边 `375 mm` / 真值 350 / 误差 **+25 mm** → **FAIL（阈值 ±15 mm）**
        深度 `0.99 m` / 1.0 / −10 mm → PASS；平面 RMS `1.9 mm`（阈值 ≤5 mm）；可见面 3 面；
        检出稳定性 `60/60 帧一致`。数据源 `records_C`，只测了 1.0 m 一档
        （1.5 m / 2.0 m 未拍，文档自标 `NOT_RUN`）。
    (2) 文档已定位方向但未实施：「短边准说明内参和深度都对，长边偏大更像是**面内点包含到棱边/相邻面**
        导致的——下一步按可见面法向做面内投影裁剪（W1-R5 阶段 4 的可见面着色掩码）」。
        即：**根因诊断有了，修复没有**。
    (3) 阈值本身是同源常量，不是可调参数：`geometry_evidence.hpp:75-77`
            double size_tolerance_m = 0.030;   // 尺寸判据（**与比赛规则同源，不得为了测试放宽**）
            double standard_long_m = 0.350; double standard_short_m = 0.200;
        实际判定在 `geometry_evidence.cpp:542-546`（`matches_long_350` / `matches_short_200`）。
        350 mm 上 ±30 mm 容差意味着实测 375 mm **仍落在我方闸门内的边缘**，但现场验收阈值是 ±15 mm，
        两者口径不同，必须在新工程统一成一处。
    (4) 同一机理还有一个已确认的合成失败用例：`docs/audit/same_color_scenes.md` 的 `tilted`（15° 偏航）
        「几何层已 `MEASURED` 0.350×0.345，但 `O_box` 顶面带规则判 `DIMENSION_OR_PLANE_OUT_OF_TOLERANCE`」
        → 标注「FAIL（已知限制）」。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '40,58p' docs/audit/field_test_20261121.md"
    - "sed -n '74,78p;540,548p' src/custom/perception/meic_vision_core/include/meic_vision_core/geometry_evidence.hpp"
    - "grep -n 'matches_long_350\\|matches_short_200' src/custom/perception/meic_vision_core/src/geometry_evidence.cpp"
    - "grep -n 'tilted' docs/audit/same_color_scenes.md"
    - "补测（NOT_VERIFIED）：records_C 只覆盖 1.0 m；1.5 m / 2.0 m 未测，需按测试清单补拍"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry + nvwa_br/nvwa_br_perception/rgbd_pose_refinement"
  required_tests:
    - "tests/rgbd_geometry/ 下加合成用例：350 mm 立方体在 1.0 m、俯视 3 面、15° 偏航下，长边实测误差必须 ≤15 mm（当前 +25 mm 必红）"
    - "tests/rgbd_geometry/ 下加：面内点必须按可见面法向裁剪，断言不含相邻面/棱边点（构造一个带相邻面点的输入，断言实测边长回落）"
    - "tests/hardware_regression/ 下加 1.5 m / 2.0 m 两档真值用例（当前 NOT_RUN，需先补拍）"
```

```yaml
issue:
  id: NVWA-AUDIT-009
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_vision_detector/src/node.cpp:3632-3654"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: CAMERA_SYNC
  severity: HIGH
  title: DDS 共享内存配置未生效时节点照常运行、只静默产出全过期事实，没有任何启动期门控或自检
  evidence: |
    (1) 未生效时的实测后果：`docs/audit/dds_frame_delivery.md:29-31`
        「**关闭 SHM 配置（`FASTRTPS_DEFAULT_PROFILES_FILE` 未设置）**：12 秒采样，三个话题均收到 0 条消息」。
        同文件 :93-98：「修复前节点报告的 `rgb_age ≈ 0.145 s` 超过 `pose_max_age_s = 0.10`，
        导致几何/语义事实永远被判过期。修复后图像按时到达，该判据才具备实际意义。」
    (2) 节点侧没有任何 SHM/DDS 检查：
        `grep -rn 'FASTRTPS\|SHM\|shm' src/custom/perception/meic_vision_detector/src/node.cpp` → 无输出。
        启动路径 `node.cpp:3632-3654 run_node()` 只做 `rclcpp::init` + `rclcpp::spin`，
        构造函数异常时才 FATAL（`:3639-3648`），无法区分「配置缺失」与「相机没开」。
    (3) 事实"永远过期"这条路径是静默的，不会让节点退出：
        `world_state.cpp:41` / `:102`、`types.cpp:514` 在过期时把 `state=UNKNOWN`/`confidence=0`/
        `source_level=L3_PRIOR` 后**正常返回**。这是正确的语义（AGENTS.md §3.5），
        但它使「DDS 坏了」在外部表现上等价于「现场什么都没有」。
    (4) 唯一的现场兜底是人工脚本，且不是强制路径：
        `tools/start_vision.sh`、`tools/run_pipeline_probe.sh`、`tools/probe_rate.py`
        需要人主动去跑；`docs/audit/dds_frame_delivery.md:74-78` 只能写成
        「所有参与者必须用同一份 DDS 配置…命令行的任何订阅者都必须先 `source setup.bash`」。
    (5) 该缺陷的复发面很大：只要有人用 `ros2 run meic_vision_detector meic_vision_node`
        而不 source `setup.bash`，或改用一个不带 `dds_shm` 的 launch，就会静默回到 0 帧。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && grep -rn 'FASTRTPS\\|SHM' src/custom/perception/meic_vision_detector/src/   # 无输出"
    - "sed -n '3632,3654p' src/custom/perception/meic_vision_detector/src/node.cpp"
    - "sed -n '32,45p' docs/audit/dds_frame_delivery.md   # 未设 profile 时 12 s 收 0 条"
    - "sed -n '93,98p' docs/audit/dds_frame_delivery.md   # rgb_age 0.145 s > pose_max_age_s 0.10"
    - "现场复现（NOT_VERIFIED，本轮未跑且需要能改环境变量）：不 source setup.bash 直接 ros2 run，观察 SlotRecordArray 是否全 UNKNOWN 而进程仍存活"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_bringup（启动自检）+ nvwa_br/nvwa_br_perception（输入诊断）"
  required_tests:
    - "tests/ros_integration/ 下加：启动后 5 s 内若某路相机实收帧数为 0，节点必须以非零码退出并打印可操作的修法（不得静默运行）"
    - "tests/ros_integration/ 下加：断言 rgb_age 与 depth_age 在稳态下 < pose_max_age_s，超限必须打 ERROR 级诊断并在 SlotRecordArray 里带 `INPUT_STALE` 原因码"
    - "tests/ros_integration/ 下加：`scripts/check_runtime.sh` 的 DDS/帧率/配对三项检查必须接入 CI 冒烟，任一项失败即阻断"
```

```yaml
issue:
  id: NVWA-AUDIT-010
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_vision_core/src/tracking.cpp:113-139"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: TRACKING_TIME
  severity: MEDIUM
  title: 历史缺陷「时序融合把观测时刻冻结 → 件永久过期」已在 R7 修复并有回归测试，但修复依赖 4 个细节，迁移时极易漏掉其中一条而复发
  evidence: |
    (1) 缺陷记录（两处）：`docs/audit/vision_end_to_end_gap_matrix.md:113-127`
        §5.3「`PieceTracker::blend()` 曾用 `min(previous.stamp_s, current.stamp_s)` 作融合时刻，
        单调取小使 stamp 在首帧后永久冻结，龄期只增不减，`apply_age_gate` 必然判过期」；
        `docs/progress_log.md:1272-1277` 同一记录。
        后果原文：「任何被连续跟踪超过 `pose_max_age_s` 的件都会永久被判为过期
        （conf=0 / L3_PRIOR / graspable=false），表现为"能看到方块但永远不可抓"」。
    (2) 已修复，修法写在代码注释里：`src/custom/perception/meic_vision_core/src/tracking.cpp:117-139`
            // 但**不能用链式 min(previous.stamp_s, current.stamp_s)**：那是单调取小 …
            // 诚实且有界的做法：EMA 的有效观测时刻 = 各成分时刻的**加权平均**
            const double raw_previous =
                (previous_measurement_stamp_s >= 0.0) ? previous_measurement_stamp_s : previous.stamp_s;
            const double dt = std::max(0.0, current.stamp_s - raw_previous);
            const double mean_lag = (weight > 0.0) ? (1.0 - weight) / weight * dt : dt;
            merged.stamp_s = std::min(current.stamp_s,
                                      std::max(current.stamp_s - mean_lag, raw_previous));
    (3) 回归测试在：`src/custom/perception/meic_vision_core/test/test_tracking.cpp:349-371`
            TEST(PieceTrackerBlend, ContinuousTrackingDoesNotFreezeTheStamp)
            … 30 帧、dt=0.1；断言 last_stamp > 100.0 + 25.0*dt 且 newest - last_stamp < 2.0*dt
        以及断链用例 `:373+` `TEST(PieceTrackerBlend, LongGapResetsInsteadOfBlendingStaleData)`。
        另有一条前置用例 `:336-347` 断言「位置是加权结果，但时刻必须是旧的那个」。
    (4) 修复靠的四个细节，漏任一条就复发：
        a. `Smoothed::last_measurement_stamp_s` 必须保存**原始**（未融合）观测时刻
           （`tracking.hpp:76-78` 的字段注释：「不能用 observation.stamp_s（那是融合后的有界时刻，
           反过来算会自我累积）」）；
        b. `mean_lag` 必须夹在 `[raw_previous, current.stamp_s]` 之间；
        c. `blend_max_gap_s` 断链不融合（`config` 项，`docs/.../gap_matrix.md:122` 记 `0.15`）；
        d. `pose_max_age_s`、60 ms 同步门、350/200 规则**一处都没放松**
           （`gap_matrix.md:124` 原文）。
    (5) 当前不干净，无法确认测试为绿：基线 HEAD 有 196 条未提交改动，本轮未跑测试
        （`NOT_VERIFIED`）。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '113,140p' src/custom/perception/meic_vision_core/src/tracking.cpp"
    - "sed -n '349,371p' src/custom/perception/meic_vision_core/test/test_tracking.cpp"
    - "sed -n '113,128p' docs/audit/vision_end_to_end_gap_matrix.md"
    - "在当前 HEAD 上复核（NOT_VERIFIED）：只读地跑该包的 ctest 需要构建，本轮禁止；需在有构建权限的环境执行 test_tracking"
  status: FIXED_IN_R7
  target_module: "nvwa_common/nvwa_tracking"
  required_tests:
    - "tests/tracking/ 下必须移植 `ContinuousTrackingDoesNotFreezeTheStamp`：30 帧连续观测后，输出时间戳滞后 < 2 帧且随时间单调推进"
    - "tests/tracking/ 下必须移植 `LongGapResetsInsteadOfBlendingStaleData`：断链后位置与时刻都只来自当前帧"
    - "tests/tracking/ 下加：把 dt 算法误用为 `observation.stamp_s`（融合后时刻）的变异版本必须让上述用例变红（变异测试）"
    - "tests/tracking/ 下加：断言跟踪器输出的时间戳绝不等于首帧时间戳（冻结检测的显式断言，而不只是隐式滞后上限）"
```

```yaml
issue:
  id: NVWA-AUDIT-011
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_vision_detector/launch/debug.launch.py:104-107"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: TF_FRAME
  severity: MEDIUM
  title: "调试窗口 launch 的默认内参话题仍带 /color/ 段，与节点实际话题不一致（E-09 未修），且注释还声称『默认与 vision.yaml 部署默认一致』"
  evidence: |
    (1) 默认值不一致：
        `src/custom/perception/meic_vision_detector/launch/debug.launch.py:104`
            DeclareLaunchArgument("head_info_topic", default_value="/nuwa/camera_head/color/camera_info"),
        `:107`
            DeclareLaunchArgument("wrist_info_topic", default_value="/nuwa/camera_wrist/color/camera_info"),
        而节点侧默认是 `src/action/bringup/meic_vision_bringup/config/vision.yaml:50`
            info_topic: /nuwa/camera_head/camera_info
        （腕部 `:60` 同形）。节点读取逻辑 `node.cpp:1083` `head_info_topic_ = topic_or_param(..., config_.cameras.head.info_topic);`
    (2) 紧邻的注释直接与代码矛盾：`debug.launch.py:101`
            # 头/腕各自三话题，默认与 vision.yaml 部署默认一致；留空则不传（走二进制默认）。
        同一段里 `:102-103`（rgb/depth）确实一致，`:104`/`:107`（camera_info）不一致。
    (3) R7 故障库已记录该现象与本质：`docs/error/README.md` E-09
        「`head_info_topic` 在两处默认值不一致 —— 症状：节点能收到图，但内参一直 `等待话题`…
        修法：窗口参数与节点参数**必须同源**；能从一个地方推导的就不要写两遍」。
        修法写了，代码没改。
    (4) 后果是"假象"而非报错（同 E-10 记录）：「两边指向不同话题时，窗口会显示'没数据'
        而节点其实在正常工作——这种假象比真没数据更难查」。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '99,108p' src/custom/perception/meic_vision_detector/launch/debug.launch.py"
    - "grep -n 'info_topic' src/action/bringup/meic_vision_bringup/config/vision.yaml   # 无 /color/"
    - "grep -n 'E-09' -A12 docs/error/README.md"
    - "实机复核（NOT_VERIFIED，需图形环境）：ros2 launch meic_vision_detector debug.launch.py，观察内参是否停在 等待话题"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_bringup/launch"
  required_tests:
    - "tests/unit/ 下加：解析 launch 源文件与其默认 vision.yaml，断言同名参数的默认值逐个相等（把注释里的承诺变成断言）"
    - "tests/ros_integration/ 下加：调试窗口与感知节点必须订阅同一份 camera_info 话题（比对 topic graph 而不是比对文本）"
```

```yaml
issue:
  id: NVWA-AUDIT-012
  source_repository: nvwa_vision
  source_file: "docs/audit/rules_v3_diff.md:42-51"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: RULE_CONSTANT
  severity: MEDIUM
  title: rules_v3_diff.md 同一文件内自相矛盾（§3 说常量仍是 V2，§4 说已迁移），且 §3 与实际 rules.hpp 相反
  evidence: |
    (1) §3 标题与正文（`docs/audit/rules_v3_diff.md:40-51`）：
        「### 3. 仓库现状与 V3 的差距（不改代码，仅登记）」
        「`src/common/meic_vision_common/include/meic_vision_common/rules.hpp` 当前仍是 **V2 常量**：」
        「inline constexpr double STONE_DIAMETER_M = 0.200; // V3 应为 0.210（207~213 中值）」
        「inline const std::array<double, 2> STONE_MASS_G{{400.0, 440.0}}; // V3 应为 {260, 280}」
        「`FOUNDATION`/`TOP` 的 `mass_g` 亦为 V2 数值。**本轮未修改这些常量**」
    (2) 同一个文件 §4（`:53-78`）：「## 4. 已执行的常量迁移（提交 `fix(rules): 规则常量迁移到 V3`）」，
        并逐项列出 `STONE_DIAMETER_M 0.200 → 0.210`、`STONE_MASS_G {400,440} → {260,280}` 等 12 条。
    (3) 实际代码是 V3：`rules.hpp:73-75`
            inline constexpr double STONE_DIAMETER_M = 0.210;
            inline const std::array<double, 2> STONE_DIAMETER_RANGE_M{{0.207, 0.213}};
            inline const std::array<double, 2> STONE_MASS_G{{260.0, 280.0}};
        `:50` `RULEBOOK_VERSION = "V3"`；快照测试 `test/test_rules_v3_snapshot.cpp:47`
        `TEST(RulesV3Snapshot, V2MassesAreGone)` 会主动拦回退。
        → **§3 是过期章节，§4 才是现状**；§4 提交时间（该文件最后一次修改 0e63f31, 2026-11-16 21:27）
        说明 §3 是迁移前写的、迁移后忘记删。
    (4) 单文件内"当前是 V2"与"已迁移到 V3"并存，是最典型的误读源：
        下一个人读 §3 会以为要迁移，读 §4 会以为不用动，两者都"有出处"。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '40,52p' docs/audit/rules_v3_diff.md"
    - "sed -n '53,80p' docs/audit/rules_v3_diff.md"
    - "sed -n '70,76p' src/common/meic_vision_common/include/meic_vision_common/rules.hpp"
    - "grep -n 'V2MassesAreGone' src/common/meic_vision_common/test/test_rules_v3_snapshot.cpp"
  status: OPEN
  target_module: "docs/（迁移文档纪律）+ nvwa_common/nvwa_facts 规则生成链"
  required_tests:
    - "tests/unit/ 下加：规则快照测试直接从 field/official_reference/rules_v3.yaml 生成并在 CI 里比对生成物与提交物逐字节一致（文档写错不再能掩盖代码漂移）"
    - "docs 层面：迁移文档必须带『本文结论对应的 commit』字段，CI 校验该 commit 存在且文件未被后续修改（防止 §3 这类过期章节长期存活）"
```

```yaml
issue:
  id: NVWA-AUDIT-013
  source_repository: nvwa_vision
  source_file: "docs/audit/geometry_gate_evidence.md:58"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: GEOMETRY_GATE
  severity: MEDIUM
  title: 几何闸门的点数上限文档仍写 20000，代码已改为 200000；两份审计文档的"真实拒绝记录"因此不可复核
  evidence: |
    (1) 文档写 20000：`docs/audit/geometry_gate_evidence.md:56-59`（场景 2 banner-far 的实测输出）
            #id=0 color=1 bbox=[30, 12, 394, 84] stage=GEOMETRY_REJECT seg=NO_INSTANCE inst=0
                  reason=NO_INSTANCE：点数超过上限 20000（疑似连入背景/整面墙，不是一个件）
        同样写法在 `docs/audit/camera_only_real_geometry.md` §4 拒绝表：
        「`BACKGROUND_CONNECTED`：点数超 20000，疑似连入整面墙」。
    (2) 代码是 200000：`src/custom/perception/meic_vision_core/src/geometry_segmentation.cpp:242-249`
            // 旧值 20000 是按像素拍的，会按构造拒掉合法目标：最大合法件 350 mm 在
            // 焦距 606 px 下占 (0.35*606/d)^2 像素——d=1.5m 时才 20000，d=1.0m 是
            // ~45000，d=0.8m 是 ~70000 …
            const std::size_t max_points_per_object =
                std::max<std::size_t>(static_cast<std::size_t>(input.min_points) * 64, 200000);
    (3) 阈值已被测试钉住：`src/custom/perception/meic_vision_core/test/test_geometry_segmentation.cpp:366-367`
            EXPECT_EQ(object.trace.stored_points, 200000U);
            EXPECT_EQ(object.point_count(), 200000U);
    (4) 这个数字不是装饰：`docs/audit/field_test_20261121.md:59-84` §P0 记录了它造成的真实事故——
        「修复前 `records_C` 中 542 个有尺寸的实例**全部 < 100 mm**，最大的 350 mm 目标根本不出现在结果里」，
        并用一张表算出「只要近距离于 1.5 m，350 mm 目标必然被判 `BACKGROUND_CONNECTED` 并丢弃」。
        文档里留 20000 会让复核者把"合法目标被拒"和"背景被拒"混为一谈。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && grep -n '20000' docs/audit/geometry_gate_evidence.md docs/audit/camera_only_real_geometry.md"
    - "sed -n '240,250p' src/custom/perception/meic_vision_core/src/geometry_segmentation.cpp"
    - "sed -n '360,370p' src/custom/perception/meic_vision_core/test/test_geometry_segmentation.cpp"
    - "sed -n '60,90p' docs/audit/field_test_20261121.md   # 点数上限按构拒掉合法目标的完整推演"
  status: FIXED_IN_R7
  target_module: "nvwa_common/nvwa_geometry"
  required_tests:
    - "tests/rgbd_geometry/ 下加：350 mm 件在 0.5 / 0.8 / 1.0 / 1.5 m 四个距离下都必须产出 SEGMENTED 实例（任一距离被拒即红）"
    - "tests/rgbd_geometry/ 下加：3 m 处整面红墙必须判 BACKGROUND_CONNECTED（上限仍有效，防止把上限调到无穷大）"
    - "tests/unit/ 下加：点数上限是**配置项**而不是代码字面量，且测试断言配置值，防止文档与代码再次分叉"
```

```yaml
issue:
  id: NVWA-AUDIT-014
  source_repository: nvwa_vision
  source_file: "docs/audit/same_color_scenes.md:22"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: GEOMETRY_GATE
  severity: MEDIUM
  title: 同色场景 9 个用例中 tilted（15° 偏航）稳定 FAIL——几何层测得出 0.350×0.345，O_box 顶面带判据却判不合格
  evidence: |
    (1) 用例表最后一行（`docs/audit/same_color_scenes.md`）：
        「`tilted` | 同色件偏航 15° | **FAIL（已知限制）** 几何层已 `MEASURED` 0.350×0.345，
        但 `O_box` 顶面带规则判 `DIMENSION_OR_PLANE_OUT_OF_TOLERANCE`」
        同文件「未解决（不许写成已解决）」段：「**`tilted` 15°**：`O_box` 的顶面带选择在
        "同时可见两个面"时仍会判不合格。下一步：让 `O_box` 直接消费 `dominant_plane_points`
        （本轮已把该点集提供出来），或在算子内部先做平面分离再选带。**未在真机验证**。」
    (2) "已把点集提供出来但没被消费"这一点可以在代码里复核：
        `geometry_evidence.hpp:110-113` 提供 `dominant_plane_points`（注释解释为何必须只给顶面：
        「斜着看一个件时会同时看到顶面和侧面，把"两个面"的点一起交给顶面拟合，残差必然变大
        -> 明明看清了却被判不合格」），但该字段在 `operators.cpp` 里是否被 `BoxOperator::fit`
        使用需要逐处确认（本轮只读未逐行追踪，属 `NOT_VERIFIED`）。
    (3) 该失败与真机 FAIL 同源：`docs/audit/field_test_20261121.md` C 组长边 +25 mm
        的诊断也是「面内点包含到棱边/相邻面」。即同一根因（面内点边界不清）
        在合成 15° 与真机 3 面场景各表现一次。
    (4) 这是**已知且被如实记录的失败**，不是隐瞒项；但它在 R7 里既没修也没在验收表里降级，
        迁移时若不处理，新工程会继承"件转 15° 就不可抓"。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '1,40p' docs/audit/same_color_scenes.md"
    - "grep -n 'dominant_plane_points' -r src/custom/perception/meic_vision_core/src/ src/custom/perception/meic_vision_core/include/"
    - "grep -n 'DIMENSION_OR_PLANE_OUT_OF_TOLERANCE' -r src/custom/perception/meic_vision_core/"
    - "复跑（NOT_VERIFIED，本轮未跑且需重启生产节点逐用例）：tools/run_same_color_cases.sh 的 tilted 用例"
  status: OPEN
  target_module: "nvwa_common/nvwa_geometry + nvwa_br/nvwa_br_perception/tower_structure"
  required_tests:
    - "tests/rgbd_geometry/ 下加：350 mm 件在 0°/15°/30°/45° 偏航下都必须产出 MEASURED 尺寸与可抓事实（当前 15° 必红）"
    - "tests/rgbd_geometry/ 下加：把顶面点集与侧面点集混在一起作为输入的变异用例必须变红（证明平面分离真的生效，而不是碰巧通过）"
    - "tests/rgbd_geometry/ 下加：断言 O_box 消费的是 dominant_plane_points（构造一个 dominant 面与全部点集结论相反的输入，断言结果跟 dominant 走）"
```

```yaml
issue:
  id: NVWA-AUDIT-015
  source_repository: nvwa_vision
  source_file: "src/action/bringup/meic_vision_bringup/test/test_calibration_parity.cpp:1-40"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: TEST_GAP
  severity: MEDIUM
  title: 53 个 bringup 用例全部只测函数逻辑，没有任何测试守护 launch/config 默认值的一致性——E-09/E-11/绝对路径这三类事故都在测试盲区
  evidence: |
    (1) bringup 测试清单（4 个文件、53 例）全部是纯函数/结构测试：
        `test/test_calibration_parity.cpp`（10 例）、`test/test_dataset_layout.cpp`（16 例）、
        `test/test_image_helpers.cpp`（8 例）、`test/test_script_util.cpp`（19 例）。
        `grep -rn 'launch' src/action/bringup/meic_vision_bringup/test/` 无 launch 解析断言。
    (2) 于是这三类缺陷能长期共存且 CI 全绿：
        a. `debug.launch.py:104,107` 的 `/color/` 话题与 `vision.yaml:50,60` 不一致（NVWA-AUDIT-011，E-09）；
        b. `vision.yaml:20 head_camera_link` 与 Azure Kinect 的 `rgb_camera_link` 不一致（NVWA-AUDIT-004，E-11）；
        c. 8 处带 `/data/workspace` 或 `/data/RGBD` 的绝对路径（`source_inventory.md` §4.1），
           其中 `models/logo/` 与 `docs/rules/*.pdf` **在仓库里根本不存在**。
    (3) R7 故障库自己总结了这条教训：`docs/error/README.md` E-09「多一段 `/color/`」、
        E-10「launch 里这些话题参数的默认值是空串…而把它们原样透传会直接崩」，
        以及 E-09 的修法「窗口参数与节点参数**必须同源**；能从一个地方推导的就不要写两遍」
        —— 这句话正是应该由测试来守的。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && ls src/action/bringup/meic_vision_bringup/test/"
    - "grep -rn 'launch' src/action/bringup/meic_vision_bringup/test/ | wc -l   # 无 launch 相关断言"
    - "grep -rn '/data/workspace\\|/data/RGBD' src/ tools/ --include=*.py --include=*.yaml --include=*.sh | wc -l"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_bringup（+ tests/ros_integration）"
  required_tests:
    - "tests/unit/ 下加：解析每个 launch 文件 + 对应 config，断言同名参数默认值逐个相等"
    - "tests/unit/ 下加：扫描全部 launch/config/脚本，禁止出现绝对路径（正则 `/(data|home|opt)/[a-z]` 即 FAIL）"
    - "tests/unit/ 下加：配置里引用的每个模型/规则/标定文件路径必须 `std::filesystem::exists`"
```

```yaml
issue:
  id: NVWA-AUDIT-016
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_vision_detector/src/node.cpp:3632-3638"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: TEST_GAP
  severity: MEDIUM
  title: 节点用单线程 executor，而一次扫描的 p95 已占 29.7 ms（15 Hz 周期的 45%）——扫描期间图像回调被饿死的程度无任何实测证据
  evidence: |
    (1) 单线程：`src/custom/perception/meic_vision_detector/src/node.cpp:3636-3638`
            auto node = std::make_shared<MeicVisionNode>();
            rclcpp::spin(node);
        `rclcpp::spin` = 单线程 `SingleThreadedExecutor`；全文件无
        `MultiThreadedExecutor`/`ReentrantCallbackGroup`（`grep -n 'MultiThreadedExecutor' src/.../node.cpp` 无输出）。
    (2) 每请求同步耗时（含扫描与逐候选 ROI 分割），实测 p50/p95：
        `docs/audit/perf_depth_snapshot.md:31-33`
        「`scan p50=2.0/p95=2.9、roi p50=8.1/p95=11.8、semantic p50=8.0/p95=8.5、total p50=25.3/p95=29.7 ms`」
        （合成 merged_basic，1280×720，30 s 采样 n=12）。
        15 Hz 周期 = 66.7 ms；29.7 ms 相当于 45% 的周期被占。
    (3) 扫描在哪跑：请求回调只做准入（`on_request` / `on_request_scan`，`node.cpp:1428-1500`，
        只 `request_ = *admitted;`），真正执行在定时器 `tick_timer_`（`node.cpp:976`）里，
        仍是同一个单线程 executor —— 即扫描与图像回调**共享唯一线程**。
    (4) 这一条**没有实测支持任何结论**：
        a. 修复后的现场记录只有帧率与配对数（`docs/audit/field_test_20261121.md` A 组
           `60/60` 配对、`15.01 Hz`），没有说明测量时节点是否在持续接收扫描请求；
        b. `perf_depth_snapshot.md:40-43` 自己写「**60s A/B 多场景对照**…尚未跑：
           本轮只做了合成场景 30s 采样（n=12）」，并列出「是否还有其它瓶颈（GUI、回放器）需多场景基线才下结论」；
        c. `same_color_scenes.md` 的关键约束是「每个用例都重启一次生产节点」，说明
           长跑下的状态耦合问题存在但未量化。
        因此「扫描是否饿死图像回调」= `NOT_VERIFIED`。需要：在有构建与实机（或 bag 回放）权限的环境，
        以最高请求速率（限流 15 条/秒，`node.cpp:790 limiter_(15, 1.0)`）持续 60 s，
        同时读 `/nuwa/vision/debug/input_rate` 的**节点侧**回调频率与帧龄，与无人请求时的基线对照。
    (5) 已有可用的测量设施（这也是它可验的前提）：
        `src/custom/perception/meic_vision_core/include/meic_vision_core/input_rate.hpp`
        + `src/input_rate.cpp`（17 例 `test_input_rate.cpp`，其中
        `InputRateMonitor.ReportsReceiveRateApartFromCameraRate`、`AgesAndSyncDeltaComeFromCaptureStamps`
        正是为区分这两件事而写的）；工具 `tools/measure_ingest_rate.sh`、`tools/measure_stage_timing.py`。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && grep -n 'rclcpp::spin\\|MultiThreadedExecutor' src/custom/perception/meic_vision_detector/src/node.cpp"
    - "sed -n '976,984p' src/custom/perception/meic_vision_detector/src/node.cpp   # tick_timer_"
    - "sed -n '25,44p' docs/audit/perf_depth_snapshot.md"
    - "复核（NOT_VERIFIED，本轮禁止构建/起节点）：tools/measure_ingest_rate.sh + 持续 15 条/s 的 tools/scan_request.py，60 s 取 input_rate"
  status: NOT_VERIFIED
  target_module: "nvwa_br/nvwa_br_perception（执行器与扫描调度）"
  required_tests:
    - "tests/ros_integration/ 下加：以最大请求速率持续 60 s，断言节点侧 RGB/Depth 实收帧率 ≥ 相机帧率的 95%（当前无证据，先测再定阈值）"
    - "tests/unit/ 下加：扫描耗时预算的纯函数门禁（total p95 < 周期的一半），超预算必须 FAIL 而不是 warn"
    - "tests/ros_integration/ 下加：扫描与图像回调必须能并发（多线程 executor + 回调组）或者显式证明单线程下帧龄仍满足 pose_max_age_s"
```

```yaml
issue:
  id: NVWA-AUDIT-017
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_logo_pnp/test/test_pipeline.cpp:7-12"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: TEST_GAP
  severity: MEDIUM
  title: meic_logo_pnp 的 10 个测试目标是自写 main() + REQUIRE 宏，没有 per-case 结果、失败只报行号，无法统计用例数也无法定位到断言
  evidence: |
    (1) 测试骨架不是 gtest（`src/custom/perception/meic_logo_pnp/test/test_pipeline.cpp:7-13`）：
            #define REQUIRE(c)                                                    \
              do {                                                                \
                if (!(c))                                                         \
                  throw std::runtime_error(std::string("failed line ") +          \
                                           std::to_string(__LINE__) + ": " + #c); \
              } while (false)
        同文件 `:37` 起 `int main(int argc, char** argv) { try { ... }`。
    (2) 该包 `TEST`/`TEST_F` 宏数量为 0（`grep -cE '^\s*TEST(_F|_P)?\(' .../test/*.cpp` → 全 0），
        而 `add_test` 目标有 10 个（`src/custom/perception/meic_logo_pnp/CMakeLists.txt:58,61,67,71,75,82,88,93,95,98`），
        其中 3 个是 pytest（`:67,71,75`）。
        → 包清单表里"测试用例数"只能写"不可数"，这是口径缺陷不是我的统计失误。
    (3) 断言密度极不均：`REQUIRE(` 计数 `test_pipeline.cpp` 34、`test_near_field.cpp` 1，
        `test_calibration.cpp` / `test_logo_model.cpp` / `test_subpixel.cpp` 均为 **0**
        （后三者的 `add_test` 目标分别叫 `logo_pnp_geometry_and_decode`、
        `logo_model_yaml_and_builtin`、`logo_subpixel_refine`，但源文件里没有任何 REQUIRE）。
        即有些"测试目标"实际上只验证"进程能跑完不抛异常"。
    (4) 与同仓其他包的对比说明这不是全仓风格：`meic_vision_servo` 18 个目标 164 例、
        `nuwa_mission_runner` 15 个目标 327 例、`meic_vision_common` 9 个目标 139 例，
        全部是 gtest（`ament_add_gtest`）。
    (5) 该包在新工程里对应 `nvwa_br/nvwa_br_perception/meic_logo`，所以这条缺陷会直接传导。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '1,14p;37,45p' src/custom/perception/meic_logo_pnp/test/test_pipeline.cpp"
    - "for f in src/custom/perception/meic_logo_pnp/test/*.cpp; do printf '%s %s\\n' $f $(grep -c 'REQUIRE(' $f); done"
    - "grep -n 'add_test' src/custom/perception/meic_logo_pnp/CMakeLists.txt"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_perception/meic_logo"
  required_tests:
    - "tests/unit/ 下用 gtest 重写 9 点 PnP 与亚像素精化：每个断言独立 TEST，失败可定位到具体点/轴"
    - "tests/unit/ 下加：8 点/9 点 PnP 的深度证伪阈值必须保留 R7 的原始期望值（AGENTS.md §8），改阈值需单列提交并写物理依据"
    - "tests/unit/ 下加：每个测试目标至少一个会红的分支（禁止只验证「不抛异常」）"
```

```yaml
issue:
  id: NVWA-AUDIT-018
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_logo_pnp/config/logo_pnp.yaml:7"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: OTHER
  severity: MEDIUM
  title: 8 处配置/launch/工具硬编码机器绝对路径，其中 3 处指向仓库里根本不存在的文件或目录
  evidence: |
    (1) 硬编码绝对路径清单（`grep -rn '/data/workspace\|/data/RGBD' src/ tools/`）：
        `src/custom/perception/meic_logo_pnp/config/logo_pnp.yaml:7` → `model: /data/workspace/models/logo/best.engine`
        `src/custom/perception/meic_logo_pnp/launch/logo_pnp.launch.py:66` → `MODEL_DIR = '/data/workspace/models/logo'`
        `src/custom/control/meic_vision_servo/config/servo_logo9.yaml:15` → `path: "/data/workspace/models/logo/best.onnx"`
        `src/action/bringup/meic_vision_bringup/launch/real_kinect.launch.py:79-80` →
            "    source /data/RGBD/azure_kinect_ws/install/setup.bash\n"
            "    source /data/workspace/nvwa_vision/install/setup.bash\n"
        `src/action/bringup/meic_vision_bringup/launch/nvwa_all_vision.launch.py:9-10` →
            logo_model_path:=/data/workspace/models/logo/best.onnx
            stone_model_path:=/data/workspace/models/stone/best.onnx
        `tools/run_pipeline_probe.sh:5` / `tools/measure_ingest_rate.sh:5` → `ROOT=/data/workspace/nvwa_vision`
        `tools/start_vision.sh:36` → `DRIVER_WS="${NVWA_K4A_WS:-/data/RGBD/azure_kinect_ws}"`（有变量兜底）
        `src/common/meic_vision_common/test/test_rules_v3_snapshot.cpp:6` → 注释中的 `/data/workspace/V3.pdf`
    (2) 其中**目标本身不存在**的：
        `ls models/` → 只有 `stone/`，**没有 `logo/`** →
        `logo_pnp.yaml:7`、`logo_pnp.launch.py:66`、`servo_logo9.yaml:15` 三条全指向不存在的目录。
        `vision.yaml:9,12` 引用的 `docs/rules/robocon2026_jingsai_rules_V2.pdf` 与 `meic_vision/rules.py`
        也都不存在（`ls -d docs/rules` → No such file or directory；`find . -name rules.py` → 空）。
    (3) 反证 R7 自己知道不该这么写：`src/custom/perception/meic_vision_detector/launch/detector.launch.py:52-53`
        「留空 = 走 resolve_config_path 的级联回退（环境变量 -> ament share -> 源码树）。
        写死路径是最常见的"换个工作区就跑不起来"的来源，所以默认不写。」
        —— 这条原则已经写下来了，只是没贯彻到上面 8 处。
    (4) 影响：新工作区 `/data/workspace/nvwa` 下这些路径全部失效，且失效方式是"模型加载失败"/
        "找不到规则文件"，与"模型本身有问题"难以区分。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && grep -rn '/data/workspace\\|/data/RGBD' src/ tools/ --include=*.py --include=*.yaml --include=*.sh --include=*.cpp"
    - "ls models/          # 只有 stone/"
    - "ls models/logo      # No such file or directory"
    - "ls -d docs/rules    # No such file or directory"
    - "find . -name 'rules.py' -not -path './build/*' -not -path './install/*'   # 空"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_bringup/config + nvwa_br/nvwa_br_bringup/launch"
  required_tests:
    - "tests/unit/ 下加：对全部 launch/yaml/sh 做绝对路径正则扫描，命中即 FAIL"
    - "tests/unit/ 下加：模型/规则/标定文件只能通过 ament share 或环境变量解析，断言解析结果存在"
    - "tests/ros_integration/ 下加：在干净工作区（未设任何 NVWA_* 环境变量）冷启动必须成功"
```

```yaml
issue:
  id: NVWA-AUDIT-019
  source_repository: nvwa_vision
  source_file: "src/custom/control/meic_vision_servo/include/meic_vision_servo/chassis_align.hpp:3"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: VELOCITY_OUTLET
  severity: LOW
  title: chassis_align 整模块除自身与单测外零引用，其头注释却宣称"输出交给 VelocityArbiter 统一仲裁"
  evidence: |
    (1) 注释（`src/custom/control/meic_vision_servo/include/meic_vision_servo/chassis_align.hpp:3`）：
            // 输出 (vx, vy, wz) 交给 VelocityArbiter 统一仲裁（本模块不直接写 cmd_vel）。
    (2) 实测零调用者：
        `grep -rn 'chassis_align\|ChassisAlign' src/ --include=*.cpp --include=*.hpp`
        排除 `chassis_align.hpp`、`chassis_align.cpp`、`test_chassis_align.cpp` 后**无任何命中**；
        `servo_node.cpp` 只用 `AlignmentController`（`:585 align_ = std::make_unique<AlignmentController>(config_);`），
        不用 `ChassisAlign`。
    (3) 也就是说"会交给仲裁器"的那个模块谁都没接，而真正在跑的 `servo_node` 直接发速度
        （NVWA-AUDIT-001）。注释描述的是一个**不存在的架构**。
    (4) 该模块有 6 个测试（`test/test_chassis_align.cpp`），测试通过会让人误以为这条路径是活的。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '1,6p' src/custom/control/meic_vision_servo/include/meic_vision_servo/chassis_align.hpp"
    - "grep -rn 'ChassisAlign' src/ --include=*.cpp --include=*.hpp"
    - "grep -n 'AlignmentController\\|ChassisAlign' src/custom/control/meic_vision_servo/src/servo_node.cpp"
  status: OPEN
  target_module: "nvwa_br/nvwa_br_navigation/visual_docking"
  required_tests:
    - "tests/unit/ 下加：对位算法必须经仲裁器输出（断言 `visual_docking` 模块不出现任何 `create_publisher<geometry_msgs::msg::Twist>`）"
    - "tests/unit/ 下加：若保留 chassis_align 等价实现，必须有一个集成用例证明它被主控制环调用（防死代码复现）"
```

```yaml
issue:
  id: NVWA-AUDIT-020
  source_repository: nvwa_vision
  source_file: "src/custom/perception/meic_vision_core/src/pipeline.cpp:853-857"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: EVENT_SEMANTICS
  severity: LOW
  title: 事件码为 LOW_CONFIDENCE 的 VisionEvent 自身 confidence 被硬写 1.0，按 event.confidence 门控的下游会把"低置信"事件当最高置信
  evidence: |
    (1) 硬写 1.0：`src/custom/perception/meic_vision_core/src/pipeline.cpp:853-857`
            if (observed->truth == common::TruthValue::UNKNOWN)
            {
              common::VisionEvent event;
              event.code = common::EventCode::LOW_CONFIDENCE;
              event.stamp_s = now_s;
              event.source_id = slot_id;
              event.confidence = 1.0;
        同类还有 `:832`（POST_OBSERVATION_MISSING）、`:843`（POST_OBSERVATION_STALE）。
    (2) 可辩护的一面：这三个事件表达的是"**证据缺失**"这件确定性事实，说它 100% 发生了并无错误
        （POST_OBSERVATION_MISSING 确实是确定发生）。因此这不是 bug 的强证据。
    (3) 真正的问题是命名与字段语义撞车：一个 code 叫 `LOW_CONFIDENCE` 的事件带着
        `confidence = 1.0`，任何按 `event.confidence > 0.5` 过滤的下游都会把它当高置信事件处理，
        而它要传达的恰恰是"别信"。这类语义陷阱不会让测试失败——现有 9 个事件用例
        （`test/test_events.cpp`）没有一条断言事件自带的 confidence 字段。
    (4) 对照的正确写法：`pipeline.cpp:974`、`:1008`、`:1058` 在降级时把 `confidence = 0.0`，
        说明同一文件里"事件置信度表示什么"没有统一口径。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '826,860p' src/custom/perception/meic_vision_core/src/pipeline.cpp"
    - "grep -n 'event.confidence = ' src/custom/perception/meic_vision_core/src/pipeline.cpp"
    - "grep -rn 'confidence' src/custom/perception/meic_vision_core/test/test_events.cpp   # 无用例断言该字段"
  status: OPEN
  target_module: "nvwa_common/nvwa_facts（事件定义）"
  required_tests:
    - "tests/unit/ 下加：断言每个事件码的 confidence 语义有单一约定（要么全部表示'该事件为真的置信'，要么新增独立字段 `about_confidence`），并对 LOW_CONFIDENCE 事件断言不出现 confidence=1.0"
    - "tests/unit/ 下加：按 confidence 门控的下游过滤器，对 LOW_CONFIDENCE 事件必须不通过门控（端到端断言语义）"
```

```yaml
issue:
  id: NVWA-AUDIT-021
  source_repository: nvwa_vision
  source_file: "docs/audit/rules_v3_diff.md:82-83"
  source_commit: "7b176a05ff46d915628787916b7c2a8ff8da147c"
  category: RULE_CONSTANT
  severity: LOW
  title: 塔顶重量「正文 220 g±20% vs 附录 200 g±20%」的歧义只在文档里标了 BLOCKED_RULE_AMBIGUITY，代码常量没有 AMBIGUOUS 标记
  evidence: |
    (1) 歧义记录（`docs/audit/rules_v3_diff.md:82-83`）：
        「**塔顶重量正文与附录矛盾**：术语 12 写 220 g±20%，附录 1 写 200 g±20%。
        当前采用正文（176–264 g）。**澄清前不得用重量做品类判据**。标 `BLOCKED_RULE_AMBIGUITY`。」
    (2) 代码里没有任何 `AMBIGUOUS` 标记：
        `grep -rn 'AMBIGUOUS' src/common/meic_vision_common/include/meic_vision_common/rules.hpp src/common/meic_vision_common/src/rules.cpp` → 无输出。
        `TOP` 的 `mass_g` 取自 `extern const BlockSpec TOP;`（`rules.hpp:67`），
        实际值由 `test_rules_v3_snapshot.cpp:47-57`（`V2MassesAreGone`）钉在 `{176, 264}`，
        测试里**没有**任何"该项为歧义项"的声明。
    (3) 缓解因素（必须如实写）：`mass_g` 目前**没有被任何判据使用**——
        `grep -rn 'mass_g' src/ --include=*.cpp --include=*.hpp | grep -v 'rules.hpp\|test_rules'` → 无输出。
        所以"禁止用该项做品类判据"这条目前是被"根本没用"满足的，不是被机制满足的。
    (4) 风险在于新工程：一旦有人开始用 `TOP.mass_g` 做品类区分（AGENTS.md §6 明确禁止在这种歧义项上做判据），
        现有常量与测试都**不会拦**。
  reproduction_steps:
    - "cd /data/workspace/nvwa_vision && sed -n '80,90p' docs/audit/rules_v3_diff.md"
    - "grep -rn 'AMBIGUOUS' src/common/meic_vision_common/include/meic_vision_common/rules.hpp src/common/meic_vision_common/src/rules.cpp   # 无输出"
    - "grep -rn 'mass_g' src/ --include=*.cpp --include=*.hpp | grep -v 'rules.hpp\\|test_rules'   # 无输出（未被使用）"
    - "sed -n '45,60p' src/common/meic_vision_common/test/test_rules_v3_snapshot.cpp"
  status: OPEN
  target_module: "field/official_reference/rules_v3.yaml（+ nvwa_common/nvwa_facts 生成物）"
  required_tests:
    - "tests/unit/ 下加：歧义项必须在生成物里带 `AMBIGUOUS` 标注（常量名或属性位），且对歧义项的访问在编译期或测试期被限制"
    - "tests/unit/ 下加：断言任何品类判据函数都不引用带 AMBIGUOUS 标注的常量（可用静态扫描或 `static_assert` 实现）"
```

---

## 附：7 项重点核实结论对照

| # | 要求核实的内容 | 结论 | 证据位置 |
|---|---|---|---|
| 1 | 相机掉帧（RGB ~2.9 Hz / Depth ~1.2–1.7 Hz）原始记录在哪个文件 | **在** `docs/audit/w1_c1_camera_throughput.md` §3/:65（`170 帧/2.90 Hz`、`68 帧/1.16 Hz`，60 s 单实例仅驱动）、§5 A2/:100（`2.93/1.72`）、A4/:120（`1.12/1.35`）。测量条件＝Azure Kinect `1536P`+`WFOV_UNBINNED`+`point_cloud:true`、fps 目标 5、USB 共享 5 Gbps Hub、32 核 32 负载 9.81。**该结论已被 `docs/audit/dds_frame_delivery.md` 推翻**（相机一直满帧 14.90/14.98 Hz，瓶径是 DDS 投递）。 | NVWA-AUDIT-002 |
| 2 | 相机 TF 不连通 / 用相机帧冒充车体帧的痕迹 | 历史 bug 确实存在且已修（提交 `f2eec48 fix(frames): 位姿的数值与 frame_id 同源，光轴系不再冒充车体系（审查项3）`、`d2fbdb6 feat(frames): 相机外参补齐平移与完整姿态，TF 按采集时刻查询（R3.1）`）。**残留风险**：配置层 `Extrinsic` 无 `measured`/`origin`，绕过 `CameraExtrinsic::usable()` 契约进入 `FrameGraph`；发布头恒写 `base_link`；真机 bag 实测 `/tf=0`。 | NVWA-AUDIT-003、004、011 |
| 3 | 颜色候选误识别背景 → 几何闸门的判据 | 三层闸门（颜色连通域 → 三维实例按深度断开 → 几何证据），两条同时成立才算通过：背景大平面必须 `inst=0`，350 mm 标准件必须仍 `ACCEPTED`。具体判据：RANSAC 平面 `ransac_iterations=120`、正交判据 `\|n1·n2\|<0.25`、尺寸容差 `size_tolerance_m=0.030`、点数上限 200000、`SINGLE_FACE_ONLY` 不补第三维。 | `docs/audit/geometry_gate_evidence.md:1-80`、`geometry_evidence.hpp:70-77`、`geometry_segmentation.cpp:248-249`；缺陷见 NVWA-AUDIT-006/008/013/014 |
| 4 | 追踪时间戳冻结（是否已修、回归测试在哪） | **已修**。根因：`min(prev.stamp_s,cur.stamp_s)` 单调取小。修法：EMA 有效观测时刻夹在 `[上次原始观测, 当前观测]`（`src/custom/perception/meic_vision_core/src/tracking.cpp:117-139`）。回归测试：`test/test_tracking.cpp:349-371`（`ContinuousTrackingDoesNotFreezeTheStamp`）、`:373+`（`LongGapResetsInsteadOfBlendingStaleData`）。判据未放松（`pose_max_age_s=0.10` 不变）。 | NVWA-AUDIT-010 |
| 5 | 单面深度不足无法重建全部角点的限制写在哪 | **代码里写得最硬**：`src/custom/perception/meic_vision_core/src/cuboid.cpp:1306-1316`——`visible_faces.size() <= 1U` → `status="SINGLE_FACE_ONLY"`，且「SINGLE_FACE_ONLY 时画 12 条 OBB 边 = 伪造 8 个角点/三维姿态，禁止」直接 `return`；`geometry_evidence.cpp:548-556` 同样明确 `inferred_height_m` 保持 NaN。文档侧：`docs/audit/geometry_gate_evidence.md:78-79`「目前 `SINGLE_FACE_ONLY` 只给面内两条实测边，第三维不推断」。 | NVWA-AUDIT-008、014 |
| 6 | 旧视觉伺服用像素偏差 PID 的证据（文件:行）+ 直接下发速度的路径 | **像素 PID**：`src/custom/control/meic_vision_servo/src/geometry.cpp:121-128`（`yaw_err_rad = atan(dx_px/fx)`）、`servo_node.cpp:434`（`yaw_pid_.update(yaw_err, dt)`）、`:443`（`vx = range_pid_.update(range_error, dt)`），距离也是像素反推（`geometry.cpp:130-134`）。**直发路径两条**：ROS `Twist` → `/nuwa/br/cmd_vel_logo`（`servo_node.cpp:1015-1018`、`servo_config.hpp:84`）+ `ServoVelocity` → `/nuwa/br/cmd_vel_servo`（`:1013`）；串口结构体直写下位机（`:1022-1062`，默认关闭）。仲裁器 `VelocityArbiter` 无任何运行入口。 | NVWA-AUDIT-001、007、019 |
| 7 | 规则常量 V2/V3 差异现状（`docs/audit/rules_v3_diff.md` 与 `rules.hpp` 是否一致） | **不一致**，三处：① `rules.hpp` 已是 V3（`:50` `RULEBOOK_VERSION="V3"`；`:73-75` 210 mm / 260–280 g），符合 `rules_v3_diff.md` §4 的迁移表；② 但同一文档 §3 仍写「当前仍是 V2 常量」、「本轮未修改这些常量」——§3 是过期章节；③ 运行配置 `vision.yaml:1,11,12` 仍是 `version: V2` 且引用两个不存在的路径，终端面板 `terminal.cpp:96,270` 仍硬写 V2。另：塔顶重量正文/附录歧义未在代码里标 `AMBIGUOUS`。 | NVWA-AUDIT-005、012、021 |

## 附：NOT_VERIFIED 汇总（缺什么证据）

| 项 | 缺什么 |
|---|---|
| R7 当前 HEAD 的 1131 个用例是否全绿 | 只读约束下未构建/未跑测试；`git status` 196 条未提交改动使历史通过记录失效 |
| NVWA-AUDIT-016 的输入饥饿 | 需在可构建环境以 15 条/s 请求速率跑 60 s，读 `/nuwa/vision/debug/input_rate` 与无请求基线对照 |
| NVWA-AUDIT-007 的 30° 侧视测距误差量级 | 需合成投影用例或真机标定真值；文中 +15% 是按 `cos30°` 的解析估算，未实测 |
| NVWA-AUDIT-004 / 011 的实机现象 | 需真机接 Azure Kinect 并按对应 launch 启动，观察 `DEPTH_FRAME_MISMATCH` 与内参订阅 |
| NVWA-AUDIT-009 的静默行为 | 需能改 `FASTRTPS_DEFAULT_PROFILES_FILE` 的环境，先复现「0 帧但进程存活」 |
| NVWA-AUDIT-014 的 `dominant_plane_points` 是否被 `BoxOperator::fit` 消费 | 需逐行追踪 `src/custom/perception/meic_vision_core/src/operators.cpp`（本轮未做） |
| 五色石 `O_ball` 在 V3 0.210 m 下的精度 | R7 自认「没有任何真机测量」（`docs/audit/rules_v3_diff.md:88-89`） |
