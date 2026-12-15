#!/usr/bin/env bash
# B132 编译/验证进度监听。
#
#   bash scripts/b132_progress.sh          # 看一次快照
#   bash scripts/b132_progress.sh --watch  # 每 2 秒刷新（Ctrl+C 退出）
#   watch -n 2 bash scripts/b132_progress.sh
#
# 只读，不碰编译进程。
set -uo pipefail
cd "$(dirname "$0")/.." || exit 1
root="$PWD"
BUILD_LOG="${B132_BUILD_LOG:-/tmp/b132_build.log}"
GUARD_LOG=/tmp/b132_memguard.log
FLAG=/tmp/b132_done.flag

pkg_total=3
pkgs_done=$(grep -c "Finished <<<" "$BUILD_LOG" 2>/dev/null); pkgs_done=${pkgs_done:-0}
pkgs_failed=$(grep -c "Failed   <<<" "$BUILD_LOG" 2>/dev/null); pkgs_failed=${pkgs_failed:-0}
current=$(grep "Starting >>>" "$BUILD_LOG" 2>/dev/null | tail -1 | sed 's/Starting >>> //')
obj=$(find "$root/build" -name '*.o' -newermt '-6 hours' 2>/dev/null | wc -l); obj=${obj:-0}
compiling=$(pgrep -x cc1plus 2>/dev/null | wc -l); compiling=${compiling:-0}
paused=$(ps -eo stat,comm 2>/dev/null | awk '$2=="cc1plus" && $1 ~ /T/{c++} END{print c+0}' | head -1)
paused=${paused:-0}
maxrss=$(ps -eo rss,comm --sort=-rss 2>/dev/null | awk '$2=="cc1plus"{printf "%.1f", $1/1048576; exit}')
avail=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)
used=$(awk '/MemTotal/{printf "%.1f", $2/1048576}' /proc/meminfo)
swapp=$(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{printf "%.1f", (t-f)/1048576}' /proc/meminfo)
elapsed=$(ps -eo etime=,args 2>/dev/null | grep -E "b123\.sh build|colcon build" | grep -v grep | head -1 | awk '{print $1}')

logtail=$(tail -1 "$BUILD_LOG" 2>/dev/null | cut -c1-70)

if [[ "${1:-}" == "--watch" ]]; then
  while true; do
    clear
    B132_ONCE=1 bash "$0"
    sleep 2
  done
fi

echo "════ B132 状态  $(date +%H:%M:%S) ════"
if (( pkgs_failed > 0 )); then
  echo "  结果     : ✗ 编译失败（$pkgs_failed 个包）"
elif [[ -f "$FLAG" ]] && grep -q BUILD_OK "$FLAG"; then
  echo "  结果     : ✓ 编译完成"
elif (( pkgs_done >= pkg_total )); then
  echo "  结果     : ✓ $pkg_total 个包完成"
elif [[ -n "$elapsed" ]]; then
  echo "  结果     : 编译中 ($pkgs_done/$pkg_total 包完成)"
else
  echo "  结果     : 未在编译（也没完成）"
fi
printf "  当前包   : %s\n" "${current:-—}"
printf "  目标文件 : %s 个（近 6 小时）\n" "$obj"
printf "  编译任务 : %s 个 cc1plus%s  最大单进程 %s GB\n" "$compiling" \
  "$( ((paused>0)) && echo "（其中 $paused 个被暂停）" )" "${maxrss:-0}"
printf "  运行时长 : %s\n" "${elapsed:-—}"
printf "  内存     : 可用 %s MB / 共 %s GB，swap 已用 %s GB\n" "$avail" "$used" "$swapp"
if [[ -s "$GUARD_LOG" ]]; then
  printf "  内存守护 : %s\n" "$(tail -1 "$GUARD_LOG")"
fi
printf "  日志尾   : %s\n" "${logtail:-—}"
if [[ -s /tmp/b132_supervise.log ]]; then
  echo "  ── 验证阶段（check / 节点） ──"
  tail -4 /tmp/b132_supervise.log | sed 's/^/    /'
fi
