# nvwa_devtools

> 离线工具包（**C++17 / ament_cmake**）：**合成场景演示**、**每帧耗时门禁**、
> **命令行入口**、**消费者视角 JSON 导出**。
> 全部不需要 ROS 节点、不需要相机、不需要先把整仓构建完 —— 只要装上本包就能跑。

---

## 1. 包定位

| 层级 | 说明 |
|---|---|
| 工具层 | 赛前自检、性能门禁、给行为树同学看的样例数据 |
| 上游 | `nvwa_facts`（规则/类型/配置/终端）、`nvwa_br_perception_core`（算子/编排/视角/节拍账） |
| 下游 | 无。本包只被 `ros2 run` 与人调用，不被任何包链接 |

## 2. 职责边界

| 做 | 不做 |
|---|---|
| 用合成点云跑通整条事实链 | 假装证明了精度（合成数据无噪声） |
| 量每阶段耗时、卡 20 Hz 预算 | 替代真机 bag 回放 |
| 导出"消费者会收到什么"的 JSON | 驱动任何真实设备 |
| 打印规则映射与自检结果 | 修配置（只报告） |

## 3. 目录结构

```
nvwa_devtools/
├── CMakeLists.txt            # 库 + 4 个可执行文件 + gtest
├── package.xml               # format=3, ament_cmake
├── include/nvwa_devtools/
│   ├── demo.hpp              # 合成点云 + 演示结论（DemoReport）
│   ├── profile.hpp           # StageProfiler / BudgetVerdict / 性能门禁
│   ├── cli.hpp               # 五个子命令 + 赛前自检
│   └── scene_json.hpp        # JsonValue + 事实 -> 消息字段的编码映射
├── src/
│   ├── demo.cpp              # 传递区两件 + 三层塔 + 视角规划 + 保护法则 + 快照
│   ├── profile.cpp           # 六阶段计时 + 20 Hz 预算判定
│   ├── cli.cpp               # --demo / --budget / --rules / --selftest / --profile
│   └── scene_json.cpp        # blocks/towers/world_state/events 导出
└── test/test_devtools.cpp    # 性能门禁 + scene_json 字段 + 演示结论 + 编码契约 + 自检
```

`src/*.cpp` 里同时装着"逻辑"与"可执行入口"：入口宏（`MEIC_VISION_DEVTOOLS_WITH_MAIN_<模块>`）
只在可执行目标里定义，因此同一批源文件既是可链接的库（单测用），也各带一个 `main()`。

## 4. 四个可执行文件

| 可执行文件 | 作用 | 退出码 |
|---|---|---|
| `meic_vision_demo` | 合成点云跑通整条事实链 | 0；配置缺失 1 |
| `meic_vision_profile` | 每阶段耗时 + 20 Hz 预算门禁 | 0 通过 / **1 超预算** / 2 参数错 |
| `meic_vision_cli` | 五个子命令（见 4.1） | 0 / 1 / 2 |
| `meic_vision_scene_json` | 导出消费者视角 JSON | 0；配置缺失 1 |

装上之后（`install(TARGETS ... DESTINATION lib/nvwa_devtools)`，所以 `ros2 run` 直接可用）：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select nvwa_devtools --cmake-args -DBUILD_TESTING=ON
source install/setup.bash

ros2 run nvwa_devtools meic_vision_demo
ros2 run nvwa_devtools meic_vision_profile      # 超预算退出码非 0
ros2 run nvwa_devtools meic_vision_cli --demo
ros2 run nvwa_devtools meic_vision_cli --selftest
ros2 run nvwa_devtools meic_vision_scene_json --frames 3 --compact
```

不 source ROS 也可以直接跑安装目录里的二进制（配置走 `config::resolve_config_path` 的四级回退：

```bash
./install/nvwa_devtools/lib/nvwa_devtools/meic_vision_demo
```

### 4.1 `meic_vision_cli` 的五个子命令

| 子命令 | 说明 |
|---|---|
| `--demo` | 离线演示整条事实链（等价于 `meic_vision_demo`） |
| `--budget` | 180 s 节拍账（`core::BudgetPlanner`） |
| `--rules` | V2 规则到视觉判据的映射（**关掉颜色**，便于 grep） |
| `--selftest` | 配置/规则/后端一致性自检，失败退出码 1 |
| `--profile` | 同 `meic_vision_profile` |
| `--config PATH` | 显式配置文件；留空走四级回退 |

优先级与 Python 版一致：`demo > budget > rules > profile > selftest > help`；
无参数时打印用法并返回 0（与 argparse 的行为一致）。

## 5. `meic_vision_demo` 演示了什么

| 步骤 | 实际输出（本机实测） |
|---|---|
| 传递区两件 | `O_box` TRUE（350 红）；`O_top` TRUE（判出 **MIXED**、给出**需翻转 -> RED**） |
| 建塔处三层塔 | `COMPLETE`：`h=0.900 m`、顶层宽 `0.200 m`、垂直度可测 |
| 视角规划器 | 塔顶（1.50 m）只能用**腕部举到 1.60 m**；中央基座（1.70 m）**无可行视角**（臂展不足） |
| 保护法则 3.6.1 | 1 座本队全塔 -> **未满足**（需要 >=2 座且 >=1 座在公共建塔处） |
| 事件 | `TOWER_OK`、`TOP_NEEDS_FLIP`、`LOW_CONFIDENCE`（边沿触发，不刷屏） |

```
【传递区】候选 2 件，产出稳定事实 2 件
  O_box       TRUE    conf=1.00
  O_top       TRUE    conf=1.00

【建塔处 l1_public_1】TRUE  h=0.900m  顶层宽=0.200m  垂直度=0.00°

【视角规划器】L1 三层塔顶面 z=1.50 m（头部相机 1.28 m -> 在目标下方）
  塔顶六面分类      用【wrist】@z=1.60m 距 0.29 m 方位 0° γ=19.0° 期望 94772 px² 需举臂到 1.60 m
  塔轮廓           用【head】@z=1.28m 距 1.25 m 方位 0° γ=10.0° 期望 31969 px²
  中央基座座孔      无可行视角（需先移动/改变举升高度）

【保护法则 3.6.1】满足=False  本队全塔=1 座  其中公共建塔处=1 座（要求 ≥2 且公共 ≥1）
...
说明：以上全部是**事实**。本包不选目标、不排顺序、不发动作命令 —— 那是行为树的职责。
```

## 6. `meic_vision_profile` 性能门禁

```bash
$ ros2 run nvwa_devtools meic_vision_profile
==========================================================================
  每帧耗时（合成场景，非目标平台实测；仅用于发现代码退化）
==========================================================================
  2D 后端：cv2（cv2 向量化）
  阶段                                        中位       p95       min
  ----------------------------------------------------------------------
  2D 色度 + 连通域（全幅 848×480）               4.75ms    4.90ms    4.56ms
  深度图 -> ROI 点云（100×100 窗口）             0.04ms    0.04ms    0.04ms
  O_transfer：350 件                      0.09ms    0.10ms    0.07ms
  O_top：六面分类 + 翻转方案                     0.09ms    0.10ms    0.08ms
  O_slot：三层塔判读                          0.09ms    0.09ms    0.08ms
  快照 + JSON 序列化（4 话题）                   0.06ms    0.07ms    0.06ms
  ----------------------------------------------------------------------
  最坏路径合计 4.94 ms / 预算 50 ms -> 通过
```

它守的是**两次真实事故**：2D 连通域写成逐像素循环（399 ms/帧）、点云逐点构造（417 ms）。
只要退回那种写法，最坏路径会从 5 ms 跳到数百毫秒，门禁立刻失败（退出码 1），可直接挂进 CI。
上面这份是本机（x86-64，单线程）的实测输出；`colcon.sh` 用 `-DCMAKE_BUILD_TYPE=Release`，
不指定构建类型（-O0）时同一份代码的最坏路径约 6 ms —— 两种情形都在预算内一个数量级以上。

三条**必须**同时成立的口径：

1. **最坏路径** = 全幅 2D + ROI 反投影 + 一次 `O_transfer` + 快照序列化（四件事的中位数之和）；
2. **单算子** <=15 ms（`O_transfer` / `O_top` / `O_slot` 各自断言）；
3. **2D 后端必须是 `cv2`** —— 本移植**没有**纯 Python 回退，后端不可用时连通域恒为空，
   "门禁通过"就成了一句空话。报告第一行与 `--selftest` 都会显式报出这一项。

## 7. `meic_vision_scene_json` 是给谁用的

给**还没迁到自定义消息的消费者**（或行为树同学）：不用装 ROS、不用相机，
就能拿到"感知节点会发出什么"，先把消费端写好、字段对齐、异常分支穷举。

```bash
ros2 run nvwa_devtools meic_vision_scene_json              # 单帧（缩进 2）
ros2 run nvwa_devtools meic_vision_scene_json --frames 3   # 多帧：看得见事件边沿触发
ros2 run nvwa_devtools meic_vision_scene_json --compact | python3 -m json.tool
```

字段读法（整数码与 `Block.msg` / `Tower.msg` 严格一致）：

| 观察点 | 怎么读 |
|---|---|
| 需要翻转的塔顶 | `blocks[i].up_face == 3` 且 `blocks[i].flip.needed == true`，`flip.axis` 就是旋转轴（单位、水平），`angle_deg == 90.0` |
| 需要翻转但看不到纯色侧面 | `up_face == 3` 而 `flip.needed == false`、`flip.axis` 为零向量 —— 必须换视角，不能直放 |
| 塔已建成 | `towers[i].state == 4`，`towers[i].scoring_team` 给归属 |
| 塔歪了 | `towers[i].state == 7`（**7 是 LEANING；6 才是 OCCUPIED_OR_INVALID**），`verticality_deg` 超限 |
| 事件为何只有一帧 | `events` 是**边沿触发**的，同一状态只在第一帧报一次 |

### 7.1 映射为什么在本包内实现（而不是复用 `nvwa_br_detector`）

Python 版 `scene_json.py` 直接 import `nvwa_br_detector.convert` 的纯函数，刻意做到
"字段映射只存在一份"。移植后这条依赖**不能保留**：

* `nvwa_br_detector` 目前仍是 `ament_python` 包（它自己的 C++ 移植尚未落地），
  CMake 侧没有任何可 `find_package` 的导入目标；
* 反过来让它依赖本包会形成环，而本包的四个可执行文件在 detector 移植完成前也必须能构建。

因此编码映射按 `nvwa_interfaces/msg/*.msg` 的注释在本包内逐条实现，并**用 `switch` 写死
每个码值而不是 `static_cast`**：`TowerState` 的 C++ 声明顺序（`LEANING` 在
`OCCUPIED_OR_INVALID` 之前）与消息编码（6 = OCCUPIED_OR_INVALID、7 = LEANING）**不同**，
用 `static_cast` 会把"倾斜超限"读成"塔位被占用"。
`test_devtools` 的 `EnumCodesMatchMessageContract` 逐条盯住这些码值。

## 8. 验收

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select nvwa_devtools --cmake-args -DBUILD_TESTING=ON
colcon test  --packages-select nvwa_devtools
colcon test-result --verbose --test-result-base build/nvwa_devtools   # 0 failure
```

gtest 覆盖（每条都写清"防的是什么事故"）：

| 用例 | 防的事故 |
|---|---|
| `DevtoolsPerformance.WorstPathStaysWithinBudget` | 逐元素写法回归（399 ms / 417 ms 两次事故）；2D 后端退化 |
| `DevtoolsSceneJson.ExportsMessageFields` | 消费者按字段写解析，样本少字段 / 枚举码漂移；翻转轴非单位或不水平 |
| `DevtoolsSceneJson.EventsOnlyOnFirstFrame` | 事件变成电平触发，行为树反复重新规划 |
| `DevtoolsDemo.ReportsExpectedConclusions` | 演示"能跑完但结论变了"（`O_top` UNKNOWN / 塔不是 COMPLETE） |
| `DevtoolsSceneJson.EnumCodesMatchMessageContract` | `TowerState` 声明顺序与消息编码不同，`static_cast` 会让 6/7 互换 |
| `DevtoolsCli.SelftestPasses` | 自检本身失效（永远通过） |

## 9. 依赖

| 类型 | 依赖 | 用途 |
|---|---|---|
| 包内 | `nvwa_facts` | 规则常量、事实类型、配置加载、终端面板 |
| 包内 | `nvwa_br_perception_core` | 六个算子 + `O_transfer` + 编排 + 视角规划 + 节拍账 + 预处理 |
| 系统 | `yaml-cpp` | 读 `vision.yaml` |
| 系统 | OpenCV（core, imgproc） | 2D 连通域（`cv::connectedComponentsWithStats`）；显式链接以保证进程里只有一份 OpenCV 4.10 |

**刻意不依赖** `nvwa_br_detector`（原因见 7.1），也**不依赖** `rclcpp`：
四个可执行文件都不订阅/发布任何话题。
