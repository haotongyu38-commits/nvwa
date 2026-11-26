# Livox SDK 预编译库入库说明（A53-F10）

`nvwa_br/nvwa_br_localization/livox_ros_driver2/Livox-SDK2/lib/amd64/liblivox_lidar_sdk_shared.so`
是**厂商预编译**的共享库，不是本仓库的构建产物。它被纳入版本控制，是为了让
干净检出可以不经网络直接链接（CI 因此不需要额外拉取 SDK 源码）。

## 记录在案的事实

| 项目 | 值 |
|---|---|
| 来源包 | Livox ROS Driver 2 **v1.2.4**（`nvwa_br/.../livox_ros_driver2/CHANGELOG.md` 顶部版本） |
| SDK 头文件版本 | **1.2.5**（`Livox-SDK2/include/livox_lidar_def.h` 的 `LIVOX_LIDAR_SDK_{MAJOR,MINOR,PATCH}_VERSION`） |
| 许可证 | **MIT**（`livox_ros_driver2/LICENSE.txt`：*"portions … are made available to you under the terms of the MIT License"*），允许再分发 |
| 文件大小 | 1,210,128 字节 |
| SHA256 | `514ff1c16904589cf7a0b69585397d9a054e4ac72041087053fcb3ff726673d9` |
| 架构 | **仅 x86-64（amd64）** |
| 导出符号 | 1503 个（`nm -D --defined-only`） |
| ABI 一致性 | 头文件声明的关键入口 `LivoxLidarSdkInit` / `LivoxLidarSdkStart` / `LivoxLidarSdkUninit` / `SetLivoxLidarPointCloudCallBack` 在 `.so` 中都**有**导出（`nm -D` 命中，`livox_lidar_api.h` 有声明） |

校验方式（可重复执行）：

```bash
sha256sum nvwa_br/nvwa_br_localization/livox_ros_driver2/Livox-SDK2/lib/amd64/liblivox_lidar_sdk_shared.so
python3 scripts/check_livox_sdk.py
```

## 必须说清楚的限制

**1. 只验证了 amd64。**
`livox_ros_driver2/CMakeLists.txt` 有两条分支：

```cmake
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")   # -> lib/amd64/...
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")  # -> lib/arm64/...
```

入库的只有 `amd64` 那一份。本仓库**不含** `lib/arm64/liblivox_lidar_sdk_shared.so`，
因此在 aarch64 上干净检出会链接失败。

工作树里我本机看到过一份 `arm64`（5,241,264 字节）是**未跟踪的本地文件**，
不进仓库，也不能拿来当作"arm64 已支持"的证据。

**结论：amd64 的编译通过不能推广成"所有平台都支持"。**
若将来要在 Jetson/Orin 上构建，需要另外提供 arm64 库并在此表补记其来源与 SHA256。

**2. ABI 一致性只做到"符号存在"这一层。**
上面验证的是声明与导出符号对得上，属于**链接期**保证。
它不能证明运行期行为正确——那要靠真机跑通，与本次结论无关。

**3. 许可证判断依据的是随包 LICENSE.txt。**
按该文件表述，随驱动分发的这部分代码以 MIT 授权，允许再分发。
如果后续确认许可范围不覆盖 `Livox-SDK2/lib/` 下的二进制，
应改回"构建时下载/编译官方 SDK 源码"的方案，并把本文件删除。

## 为什么不做成构建期下载

`colcon build` 在 CI 与本地都要在无网络假设下可重复。
构建期拉取会把网络波动变成构建失败，而且版本会静默漂移
（没有 SHA 校验的下载等于"今天能编，明天编出别的东西"）。
入库 + SHA256 记录是这两种风险都更低的选择。
