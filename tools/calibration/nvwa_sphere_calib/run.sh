#!/usr/bin/env bash
# 球靶联合标定 —— 一键入口。
#
#   ./run.sh selftest              合成自检（不用硬件、不用 ROS，验证算法与输出）
#   ./run.sh observer              起观测节点（不需要 colcon build）
#   ./run.sh solve <obs.json>      求解外参
#   ./run.sh build                 用 colcon 构建（想要 `ros2 launch` 时才需要）
#   ./run.sh launch                colcon build 之后用 ros2 launch 起
#   ./run.sh test                  跑全部测试
#
# 为什么 observer 不需要构建：这是个纯 Python 包，rclpy 节点用
# `python3 -m` 直接跑就行。colcon 只是为了能用 `ros2 launch` / `ros2 run`。

set -o pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

source_ros() {
  # ROS 的 setup.bash 在 set -u 下会因未定义变量直接退出
  local had_u=0
  case "$-" in *u*) had_u=1; set +u ;; esac
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
  [ "$had_u" = 1 ] && set -u
  return 0
}

need_ros() {
  if [ ! -f "$ROS_SETUP" ]; then
    echo "✗ 找不到 $ROS_SETUP。设置 ROS_SETUP=/path/to/setup.bash 再试。" >&2
    exit 2
  fi
}

cmd="${1:-help}"
shift || true

case "$cmd" in
  selftest)
    # 纯 numpy，不需要 ROS
    exec python3 -m nvwa_sphere_calib.selftest "$@"
    ;;

  observer)
    need_ros
    source_ros
    cfg="${1:-$HERE/config/sphere_calib.yaml}"
    shift || true
    echo "配置: $cfg"
    echo "采集: ros2 service call /sphere_calib_observer/capture std_srvs/srv/Trigger"
    echo "落盘: ros2 service call /sphere_calib_observer/save std_srvs/srv/Trigger"
    exec python3 -m nvwa_sphere_calib.observer_node \
      --ros-args -p "config_file:=$cfg" "$@"
    ;;

  solve)
    [ -z "${1:-}" ] && { echo "用法: ./run.sh solve <observations.json> [--reference ...]" >&2; exit 2; }
    exec python3 -m nvwa_sphere_calib.solve "$@"
    ;;

  build)
    need_ros
    source_ros
    cd "$HERE" || exit 2
    echo "构建 nvwa_sphere_calib ..."
    colcon build --packages-select nvwa_sphere_calib \
      --build-base "$HERE/build" --install-base "$HERE/install" \
      --cmake-args -DPYTHON_EXECUTABLE="$(command -v python3)"
    rc=$?
    if [ $rc -eq 0 ]; then
      echo
      echo "✓ 构建完成。用之前先 source："
      echo "    source $HERE/install/setup.bash"
      echo "  然后："
      echo "    ros2 launch nvwa_sphere_calib sphere_calib.launch.py"
      echo "    ros2 run nvwa_sphere_calib sphere_calib_solve <obs.json>"
    fi
    exit $rc
    ;;

  launch)
    need_ros
    source_ros
    if [ -f "$HERE/install/setup.bash" ]; then
      # shellcheck disable=SC1091
      source "$HERE/install/setup.bash"
    else
      echo "✗ 还没有 install/，先跑 ./run.sh build" >&2
      exit 2
    fi
    exec ros2 launch nvwa_sphere_calib sphere_calib.launch.py "$@"
    ;;

  test)
    need_ros
    source_ros
    cd "$HERE" || exit 2
    exec python3 -m pytest test/ -q "$@"
    ;;

  *)
    sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    ;;
esac
