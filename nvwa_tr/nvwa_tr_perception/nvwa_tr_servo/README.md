# nvwa_tr_servo —— TR logo 视觉伺服（C++）

用头部相机看 TR 上的 logo：YOLO11 出 bbox → 四个角点算中心 → 与相机中线求**像素差**
→ PID 闭环出速度 → 发 ROS 话题 + 串口帧。

```
图像 ──► YOLO11(cv::dnn) ──► bbox ──► 四角点 ──► 中心 ──► 像素差 dx,dy
                                                            │
                                        ┌───────────────────┴───────────────────┐
                                        ▼                                       ▼
                              PID(yaw) ─► wz_radps                    PID(range) ─► vx_mps
                                        │                                       │
                                        └──────────► ServoVelocity / Twist ◄────┘
                                                          │
                                            串口 0x20 速度帧 + 0x21 像素差帧
```

## 1. 职责边界

| 本包做 | 本包不做 |
|---|---|
| 检测 logo、算像素差、闭环出速度 | 决定“要不要对齐”（那是行为树） |
| 发布 `LogoOffset`（事实）/ `ServoVelocity`（指令）/ `Twist` | 直接驱动电机（由下位机按串口协议执行） |
| 按协议把像素差与速度写串口 | 串口协议之外的任何下位机私有逻辑 |

`LogoOffset` 是**事实**（谁都能订阅），`ServoVelocity` 是**指令**（带 `engaged` 语义）。
两者分开，行为树可以只用前者做判断，不必接进控制链路。

## 2. 目录

```
nvwa_tr_servo/
├── include/nvwa_tr_servo/
│   ├── geometry.hpp        # letterbox 映射、四角点→中心→像素差/视线角/距离
│   ├── pid.hpp             # 单轴 PID（限幅/抗饱和/死区/斜率限制/丢帧语义）
│   ├── yolo_postproc.hpp   # YOLO 输出解码 + NMS（两种布局自适应）
│   ├── serial_protocol.hpp # 帧编解码 + CRC16（对外协议）
│   ├── serial_port.hpp     # termios 串口（非阻塞写、断线自愈）
│   ├── logo_detector.hpp   # ONNX 加载 + 预处理 + 前向 + 后处理
│   └── servo_config.hpp    # YAML 配置与校验
├── src/                    # 对应实现 + servo_node.cpp（rclcpp 节点）
├── config/servo.yaml       # 全部参数（带中文注释与取值理由）
├── launch/servo.launch.py
└── test/                   # 4 组 gtest（PID / 几何 / 后处理 / 协议）
```

核心库（`geometry` / `pid` / `yolo_postproc` / `serial_protocol`）**不依赖 ROS**，
所以 34 个 C++ 用例可以在没有 rclcpp 的环境里跑。节点（`servo_node`）是唯一依赖
`rclcpp` + OpenCV 的部分。

## 3. 对 OpenCV 的硬要求：≥ 4.8

**这不是建议，是实测结论**：Ubuntu 22.04 / ROS Humble 自带的 OpenCV **4.5.4 无法前向 YOLO11**：

```
加载成功，forward() 抛：
OpenCV(4.5.4) shape_utils.hpp:170: error: (-215) start <= shape.size() && ... in function 'total'
```

opset 11 / 12 / 13、开不开 `simplify` 都一样；同一个 ONNX 在 OpenCV 4.10 上输出
`(1, 84, 8400)` 正常。因此：

* 本包链接 **`/usr/local` 下的 OpenCV 4.10**（`find_package(OpenCV)` 会先找到它）；
* **不使用 `cv_bridge`**——它是照 4.5.4 编译的，同进程混两个 OpenCV 迟早出事；
  图像消息在节点里手工包成 `cv::Mat`（零拷贝，带编码校验）；
* CMake 里对 `OpenCV_VERSION` 做了硬检查，低于 4.8 直接构建失败。

若目标机没有 4.10：

```bash
# 方式 1：源码编译（推荐，只编需要的模块，约 10–20 分钟）
git clone --branch 4.10.0 --depth 1 https://github.com/opencv/opencv.git
cmake -S opencv -B build_opencv -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_LIST=core,imgproc,dnn -DBUILD_opencv_python3=OFF -DBUILD_TESTS=OFF \
      -DWITH_IPP=OFF -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build build_opencv -j$(nproc) && sudo cmake --install build_opencv

# 方式 2：只给本包指定一份 OpenCV
colcon build --packages-select nvwa_tr_servo \
  --cmake-args -DOpenCV_DIR=/opt/opencv-4.10/lib/cmake/opencv4
```

## 4. 模型导出（conda，只在导出时用）

详见 `docs/env_conda_ros.md`：conda 只做导出/评测，ROS 运行时不需要它。

```bash
# 在 yolo12 环境里导出（固定 640、opset 12、simplify）
env/yolo_run.sh python env/export_logo_onnx.py ~/logo_best.pt

# 立刻用节点实际使用的 OpenCV 验证一遍（能做到这一步再上机）
env/verify_onnx_cpp.sh \
    src/custom/control/nvwa_tr_servo/models/logo_yolo.onnx
```

训练数据要求（决定成败的关键，不是模型结构）：

* 单类别 `logo`（`class_names: ["logo"]`，`class_filter: 0`）；
* 正样本要覆盖：晴天/阴天、TR 远近（0.4–2.5 m）、±30° 斜视、部分遮挡（夹爪/件挡住一角）；
* 负样本要覆盖：场地上的相似红色标牌、我方器材、TR 的其他贴纸（**这些是误检的主要来源**）。

## 5. 运行

```bash
# 闭环沙盘：不需要相机、不需要模型，验证 PID/话题/串口整条链（收敛到 ALIGNED）
ros2 launch nvwa_tr_servo servo.launch.py mock:=true

# 接真相机
ros2 launch nvwa_tr_servo servo.launch.py \
    model_path:=/path/logo_yolo.onnx serial_enabled:=true serial_device:=/dev/ttyUSB0
```

沙盘模式的期望输出（约 5 s 内收敛）：

```
状态 -> ACQUIRING（dx=-153.2 px, yaw_err=-14.32 deg）
状态 -> TRACKING （dx=-153.2 px, yaw_err=-14.32 deg）
状态 -> ALIGNED  （dx=-5.1 px, yaw_err=-0.49 deg）
```

## 6. 话题与协议

| 方向 | 名称 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/nuwa/camera_head/rgb` | `sensor_msgs/Image` | 支持 `bgr8/rgb8/bgra8/rgba8/mono8` |
| 订阅 | `/nuwa/camera_head/camera_info` | `sensor_msgs/CameraInfo` | 运行期覆盖内参（`fx,fy,cx,cy` 就是“相机中线”） |
| 发布 | `/nuwa/vision/logo_offset` | `nvwa_interfaces/LogoOffset` | 像素差、四角点、视线角、距离、状态 |
| 发布 | `/nuwa/br/cmd_vel_servo` | `nvwa_interfaces/ServoVelocity` | 速度指令 + `engaged` + `seq` |
| 发布 | `/nuwa/br/cmd_vel_logo` | `geometry_msgs/Twist` | 给现成底盘驱动的标准接口 |
| 串口 | 见 `docs/serial_protocol.md` | — | **默认**：结构体直发 16 B/帧（`0x5A` magic，速度+像素差同帧）；可选 `serial.mode: framed` 走 `0xAA55`+CRC 帧 |

## 7. 符号约定（改错就“越修越偏”）

设机器人朝向 `psi`、目标方位 `theta`（都按 ROS 惯例逆时针为正），目标相对方位为
`theta - psi`：它 `>0` 表示目标在**左侧**，而图像 `u` 向右为正，所以

```
dx = fx · tan(psi − theta)      yaw_err = psi − theta
```

于是：`dx > 0`（logo 在画面右侧）→ 需要**右转**（顺时针）→ 因为 ROS 的 `+wz` 是逆时针，
所以 `wz = −(yaw PID 输出)`。相机镜像安装时把 `control.invert_yaw` 置 `true`。
沙盘模式与真机走同一条代码路径，也按这条约定积分，因此这条符号错会在沙盘里立刻暴露。

## 8. 安全约束（每条都是一个独立判断）

| 条件 | 行为 |
|---|---|
| 图像时间戳比当前时刻旧 > `stale_image_ms`（默认 300 ms） | 立即按丢目标处理，零速 |
| 连续 `min_stable_frames`（默认 3）帧都有检测 | 才允许发力（单帧误检不得推动底盘） |
| 超过 `lost_timeout_ms`（默认 200 ms）无检测 | `LOST` + PID 复位 + 零速 |
| 输出 | 三重限幅：`pid.*.out_limit`、`control.max_wz_radps/max_vx_mps`、`slew_limit_per_s` |
| 模型未加载 / 串口打不开 / 未使能 | 降级但继续运行，日志只报一次 |
| 配置非法（限幅 ≤0、内参 ≤1 等） | **直接退出**，不拿“被悄悄改成合法值”的参数驱动底盘 |

## 9. 验证

```bash
env/ros_run.sh ./colcon.sh --test        # 57 个用例（19 个 Python + 34 个 C++）
ros2 launch nvwa_tr_servo servo.launch.py mock:=true   # 沙盘收敛到 ALIGNED
```

单测覆盖的都是会真出事的点：PID 微分符号（写成正反馈就振荡）、积分饱和、
死区蠕移、丢帧时的 dt 语义；letterbox 正逆映射一致性（差 0.5 px 就等于中线偏了）；
四角点退化；YOLO 两种输出布局；NMS；CRC 标准检查值 `"123456789" → 0x29B1`；
坏帧/半包/噪声重同步。

## 10. 实测记录

### 10.1 已部署模型（`models/logo_yolo.onnx`）

| 项 | 值 |
|---|---|
| 来源 | Ultralytics YOLO11n，训练集 `/home/yht/Yolo11/ultralytics111/data_meiclogo`（2700 训练 / 300 验证） |
| 类别 | `nc=1`，`names = {0: 'MEIC_logo'}` |
| 输入 | `images: [1,3,640,640] tensor(float16)`（**FP16 导出**，`half=True`） |
| 输出 | `output0: [1,5,8400] tensor(float16)` |
| IR / opset | `ir_version 8`，`opset 18` |
| 体积 | 5.36 MB |

`config/servo.yaml` 的 `model.class_names` 必须是 `["MEIC_logo"]`：数量或名字对不上时
节点会拒绝出框（把通用模型的 class 0 当 logo 会直接驱动底盘）。

### 10.2 与参考实现的一致性（同模型、同图、逐框对比）

用 `ultralytics`（onnxruntime 后端）与**本包的 C++ 路径**跑同一批验证图：

| 图 | 本包 score | 参考 score | 本包框 | 参考框 | 最大边差 |
|---|---|---|---|---|---|
| meic_00001 | 0.928633 | 0.928711 | [245.011, 296.023, 440.318, 537.831] | [245.125, 296.000, 440.500, 538.000] | 0.18 px |
| meic_00011 | 0.969436 | 0.969238 | [207.708, 213.762, 498.890, 487.150] | [207.750, 213.750, 498.750, 487.250] | 0.14 px |
| meic_00021 | 0.973878 | 0.974121 | [147.308, 216.371, 425.424, 571.339] | [147.250, 216.500, 425.250, 571.500] | 0.16 px |

差异 ≤ 0.2 px、score 差 ≤ 2e-4，来源是 FP16 权重与 resize 插值的舍入。**letterbox、通道序、
归一化、解码布局四处都与训练时一致**，这条结论由 `test/test_logo_detector.cpp` 固化：
设置 `MEIC_SERVO_MODEL` / `MEIC_SERVO_TEST_IMAGE` / `MEIC_SERVO_EXPECT_BOX` 后它会把
上面的对比跑成一条会自动失败的断言（不设变量则该用例 SKIP，不会伪装成通过）。

单帧端到端耗时（CPU，640×640，含 letterbox + 解码）：默认线程数 39 ms；按线程数实测
1 线程 96 ms / 2 线程 61 ms / 4 线程 42 ms / 8 线程 44 ms（`model.num_threads` 可配，
实机同时跑定位/行为树时建议限到 2–4）。

**验证集批量评测**（用同一份标签，60 张 val 图）：

```
images=60  hit=60  miss=0  meanIoU=0.977  meanConf=0.963  meanInfer=39.0ms  extra_boxes=0
```

即：IoU≥0.5 口径下 60/60 全部命中，平均 IoU 0.977、平均置信度 0.963，没有多余框。

### 10.2b 串口两种线上格式

| 模式 | 帧 | 说明 |
|---|---|---|
| `struct`（默认） | 16 字节 `SendData` | 一次 `write` 说完速度 + 像素差 + 状态；布局由 `static_assert` 钉死；接收按 magic 重同步 |
| `framed` | `AA 55 \| LEN \| CMD \| SEQ \| PAYLOAD \| CRC16` | 带 CRC，适合长线；见 `docs/serial_protocol.md` §1–§8 |

新增文件：`include/nvwa_tr_servo/usart.hpp`、`src/usart.cpp`、`test/test_usart.cpp`
（6 条用例用 **pty 真跑**：布局/发送字节序/噪声重同步/空读不算错/设备缺失/掉线重连）。

### 10.3 环境与链路

| 项 | 结果 |
|---|---|
| OpenCV 4.5.4 前向 YOLO11 ONNX | **失败**（`shape_utils.hpp:170` 断言），opset 11/12/13 均失败 |
| OpenCV 4.10.0（`/usr/local`） | 成功；FP16 权重也能正确前向，输出为 `CV_32F` |
| 节点 + 真实 ONNX + ROS 图像 | 加载、前向、解码、四角点、像素差、发布全链路通过 |
| 沙盘闭环 | 153 px → 5 px，约 5 s 收敛，`ALIGNED` 后速度归零 |

### 10.4 踩到并修掉的一个真实缺陷（保留说明）

解码器把 `(1, 4+nc, N)` 的行主序当成 `(N, 4+nc)` 来索引，导致**真实模型**上输出框全错：
置信度被读成 634 这种"看起来像坐标"的数，且全部通过阈值 —— 现象是"伺服对着空气转"。
当时的 gtest 是绿的，因为测试数据的摊平顺序与错误下标是同一个错误（自证式测试）。
现在：解码器按真实内存布局索引；`test_yolo_postproc.cpp` 用 `(1,5,8400)` 的真实布局构造
数据；解码器对"置信度不在 (0,1]"的候选直接丢弃并计数，节点在整帧越界时报错。
