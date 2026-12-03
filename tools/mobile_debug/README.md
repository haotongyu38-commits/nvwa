# NVWA 手机网页调试台（v0.1）

给 iPhone / iPad / 电脑浏览器使用的局域网调试工具。推理仍在 Ubuntu / ROS 2 Humble 电脑上完成。
默认连接原 B56 工作区。工具放在独立目录中，不需要改动 CUDA、TensorRT、Conda 或上游驱动。

## 当前功能

- 复用电脑最终绘制的塔体和球 / Logo / AprilTag 调试画面；切换、放大、暂停预览、保存截图。
- ROS 话题发现、最多 8 路按需订阅、接收频率、消息摘要和过期提示。
- 主机 CPU、内存、NVIDIA GPU / 显存 / 温度。缺少 nvidia-smi 时 GPU 显示不可用。
- 启动 / 停止网页托管的视觉进程；ROS 话题 rosbag 录制和停止。
- 发现实际节点的曝光、增益、自动曝光参数，检查只读标志，调用驱动后读回。
- 网关操作日志和网页启动的视觉 / rosbag 输出；导出日志。
- 显式开启的示意演示。真实连接断开时绝不自动转为演示，过期画面会隐藏。

**不包含：** 底盘 / 云台 / 机械臂运动控制、任意终端命令、远程桌面、3D 点云渲染、裸 RGB/深度话题解码显示。
本版显示现有 debug 窗口；原始图像话题可查看头部和元信息。
现有窗口中的鼠标和键盘快捷键尚未映射到手机。

## 获取工具，不切换你正在测试的 B56 分支

在你的原工作区执行，只导出新增工具目录：

~~~bash
cd /data/workspace/nvwa_b56
git fetch origin b56-mobile-web-debug

mkdir -p /data/workspace/nvwa_mobile_web
git archive origin/b56-mobile-web-debug tools/mobile_debug \
  | tar -x -C /data/workspace/nvwa_mobile_web --strip-components=2
~~~

这不会 checkout、reset、合并或覆盖你的视觉源码。工具位置是：
/data/workspace/nvwa_mobile_web

也可以从该分支的 GitHub Actions “Mobile debug gateway” 成功运行中下载 nvwa-mobile-debug artifact，
解压里面的 ZIP。Artifact 仅在 CI 成功且仓库 Actions 可运行时生成。

## 1. 接入已有 debug 画面

先停止正在运行的视觉程序，再在工具目录执行：

~~~bash
cd /data/workspace/nvwa_mobile_web

# 只检查，不修改
python3 install_preview.py --repo /data/workspace/nvwa_b56

# 确认路径正确后安装；会自动备份涉及的文件
python3 install_preview.py --repo /data/workspace/nvwa_b56 --apply
~~~

适配脚本只处理：

- b54_live_node.cpp 的最终塔体画布；
- b54_aux_view.cpp 的 RGB-only 辅助画布；
- br_apriltag_preview.cpp 的联合辅助画布；
- 对应两个包的 OpenCV imgcodecs 链接项；
- 两份本工具的头文件。

它不改变模型、阈值、跟踪、证据链或底盘行为。三个明确的绘制锚点必须全部匹配，否则不会写入。
安装前后会保留你原有文件内容；同版本重复安装不会重复插入。
备份保存在目标工作区 .nvwa-mobile-backups/<时间与随机后缀>/。

## 2. 重新编译界面

使用原工作区、原来的干净终端和驱动环境：

~~~bash
cd /data/workspace/nvwa_b56
bash scripts/b56.sh build
~~~

上面足够重新编译塔体界面。如果要球 / Logo / AprilTag 联合窗口，使用原来的外部 Isaac 驱动环境并执行：

~~~bash
bash scripts/b56.sh build-all
~~~

原 B56 启动器要求分支名为 b56-r9-three-models。因此保留原工作区，只让独立网页工具指向它。
如果你实际使用其他分支、不同窗口代码，适配器可能拒绝安装，需对齐对应绘制位置，不应绕过检测。

## 3. 启动服务

在桌面会话的干净终端执行：

~~~bash
cd /data/workspace/nvwa_mobile_web
bash start.sh /data/workspace/nvwa_b56
~~~

- 默认端口 8765、ROS_DOMAIN_ID=21、启动 profile=b56-three。
- start.sh 加载 /opt/ros/humble/setup.bash、可选 B56_DRIVER_SETUP，以及目标工作区的 install/local_setup.bash。
- 使用独立 .venv，并通过 --system-site-packages 读取系统 ROS Python 包。
- 只在 aiohttp 不存在时安装 requirements.txt；不修改系统 CUDA/TRT/Conda。
- 若系统没有 venv 或 pip，需要先按该电脑现有 Python 管理方式配置；脚本不会自动执行 apt。
- 不要在已经 source 其他 NVWA worktree 的终端启动。B56 自带的冲突检测仍保留。
- 使用其他端口：bash start.sh /data/workspace/nvwa_b56 --port 8766
- 与其他 ROS domain 联调：ROS_DOMAIN_ID=21 bash start.sh /data/workspace/nvwa_b56

三个允许的启动 profile：

| profile | 在目标工作区执行 |
| --- | --- |
| b56-three（默认） | bash scripts/b56.sh run three |
| b56-all | bash scripts/b56.sh run-all three |
| b54-all | bash scripts/b54_all_vision.sh |

选择完整 B56 流程：

~~~bash
bash start.sh /data/workspace/nvwa_b56 --profile b56-all
~~~

注意：run-all 完全沿用仓库现有脚本。检查其输出的 engine 与配置，确认它实际使用的模型符合你当前实验。
默认 b56-three 是你常用的塔体三模型流程，它不会启动辅助模型，因此“球 + Logo”页等待画面是正常的。

## 4. iPhone 连接

1. 电脑和手机连接同一个 Wi-Fi / 可互通热点。
2. 电脑用 hostname -I 或网络设置查看无线网卡的局域网 IP。这里填写电脑 IP，不是 MID360 雷达 IP。
3. Safari 打开 http://电脑IP:8765。
4. 输入服务终端显示的随机连接码。
5. 在“控制”页启动视觉，回到“视觉”页看画面。
6. Safari 分享 → 添加到主屏幕。首次可从 Safari 使用，调试时保持前台。

如果电脑开了防火墙或路由器启用了客户端隔离，需要允许手机访问该电脑的指定端口。
本版不自动改防火墙，也不做公网穿透。局域网 HTTP 连接仅用于可信 Wi-Fi。
需要跨网使用时应另外配置受认证的 VPN / HTTPS，不要直接把控制端口公开到公网。

页面内“查看演示”只能展示示意数据；不会发送控制请求。它与真实会话有明确标识。
未启动网关时，从静态服务器打开 web/ 也可以查看界面演示。

## 5. 接入你手动启动的视觉进程

如果不想通过网页启动，在原视觉终端先设置输出目录，再运行你原来的命令：

~~~bash
export NVWA_WEB_PREVIEW_DIR="/dev/shm/nvwa-web-debug-$(id -u)"
bash scripts/b56.sh run three
~~~

网页网关应由同一用户启动，目录必须一致。网关的 --preview-dir 可修改读取路径。
网页可以观察这个外部进程的画面和话题，但不会停止它。

保留你现有的本地 debug 窗口，因此需要有效桌面会话和 DISPLAY；headless 模式不是本版目标。
原 RGB-only 辅助预览与联合光学预览会写同一路 aux.jpg，请只启动其中一种。

## 实时性与状态含义

- 画面输出最高 10 FPS，宽度最多 1440，JPEG quality=78；独立编码线程、最新帧邮箱，避免网络积压。
- GUI 线程仍有最多 10 FPS 的画布拷贝开销，需要实机确认不会影响原约 30 Hz 推理。
- 手机“预览 FPS”是实际收到的不同画面数，不是推理 FPS。
- 相机是否有数据要看话题接收，而不是仅凭窗口画面更新。窗口也可能在绘制“等待相机”的提示。
- 窗口超过 3 秒不更新就隐藏；电脑状态超过 4 秒未刷新则禁用操作。
- 网页后台暂停取图。回前台后重新检查新鲜度。
- 话题默认 best effort、volatile、depth=1；频率为订阅后的接收频率，未订阅时未知。
- 大图像 / 点云数组不展开；消息预览最多约 2 Hz 转换。
- /tf_static 等 transient-local 历史数据不由默认订阅回放。

## 控制边界与返回值

- 允许的进程命令写死在 server.py 的 PROFILES 中，不接受浏览器输入任意 shell。
- 只管理本网关启动的进程组。已有相机发布者时拒绝重复启动。
- “启动请求已发出”不等于模型和相机可用，需观察进程日志、话题和画面。
- 终端 Ctrl+C 会停止本网关启动的视觉和录制进程。服务正常退出会让 rosbag 完成关闭。
- 录制文件在目标工作区 logs/mobile_bags/；本版不从手机下载 rosbag。
- 参数写入仅允许 exposure、gain、enable_auto_exposure、auto_exposure（可带命名空间前缀）。
- 参数范围、动态可写性与真实硬件支持由节点确认；自动曝光启用时手动曝光可能被忽略或拒绝。
- 参数服务超时视为结果不确定，不自动重试写入。重新读取确认状态。
- 所有控制要求登录，Cookie 为 HttpOnly / SameSite Strict；禁用跨源控制；登录有频率限制。
- 随机连接码仅在本次服务启动有效；可用 NVWA_WEB_TOKEN 设置固定码，但不要写入仓库。

## 回滚

先停止视觉，使用安装时打印的备份目录：

~~~bash
python3 /data/workspace/nvwa_mobile_web/install_preview.py \
  --repo /data/workspace/nvwa_b56 \
  --restore /data/workspace/nvwa_b56/.nvwa-mobile-backups/实际备份目录
~~~

随后重新编译界面。若文件在安装后又被你或其他 Agent 修改，恢复操作会拒绝覆盖，需手动合并。

## 验证

~~~bash
python3 -m pip install -r requirements.txt
python3 -m unittest discover -s tests -p 'test_*.py' -v
node --check web/app.js
bash -n start.sh
~~~

可选浏览器烟雾测试：

~~~bash
python3 -m pip install playwright
python3 -m playwright install chromium
python3 tests/browser_smoke.py
~~~

测试覆盖：登录、过期会话、跨站拒绝、白名单命令、旧画面拒绝、参数返回、日志、进程管理、
安装幂等性、代码不匹配拒绝和回滚冲突；浏览器检查手机/桌面布局、登录与演示分离、控制和话题交互。

**验证边界：** 这些测试使用假 ROS 接口或无 ROS 的浏览器服务，不代表 D455 / TensorRT / 实际 ROS 参数服务验收。
C++ 导出头文件和 ROS 节点集成仍需在你的 Ubuntu 工作区编译及实机验证。

## 给后续集成 Agent

工具是可独立导出的新增目录，不要覆盖用户当前 B56 改动。
先核对当前 commit 与三个 GUI 绘制锚点；只适配最终显示画布。
不改变推理后端、阈值、塔体融合或电控逻辑，不修改 vendored 驱动。
验收：原视觉构建和既有测试通过；实际手机双画面可见；网络断开不会拖住推理；
摄像头服务返回值可读回；模块启停不会误杀外部运行进程；rosbag 可正常关闭。
