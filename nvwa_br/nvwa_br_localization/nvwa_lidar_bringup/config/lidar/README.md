# 自有雷达配置 JSON 放这里

profile 里写 `lidar/xxx.json` 相对路径时，就是从这个目录解析。

**两台雷达切换最常见的场景**：再买一台 MID360，两台 IP 不同。做法：

```bash
cp <vendored>/livox_ros_driver2/config/MID360_config.json \
   config/lidar/MID360_b_config.json
```

然后改 `MID360_b_config.json` 里的两处：

- `host_net_info.*_ip` → 本机网卡 IP（Lidox 要求与雷达同网段）
- `lidar_configs[0].ip` → 第二台雷达的实际 IP

再到 `config/lidar_profiles.yaml` 里加一段 profile 指过来，并在 `frame_id`
填与 URDF link 一致的帧名。

**注意本仓库 URDF 只有 `${prefix}mid360` 一个雷达 link。** 第二台雷达如果物理
装在别的位置，需要在 xacro 里补一个 link、配好外参；否则两台共用一个 frame_id
只是"能跑"，传感器位姿是错的，不要当成精确外参用。
