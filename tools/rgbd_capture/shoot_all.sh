#!/usr/bin/env bash
# ============================================================================
# 一次连拍 150 张有效帧 × 15 个场景（每个场景按 Enter 开始，拍完自动体检）
#
#     ./shoot_all.sh              # 每类 150 张有效帧
#     ./shoot_all.sh 80           # 每类 80 张
#     ./shoot_all.sh --dry-run    # 只打印不拍
#
# 跳过规则：
#   1) 已拍过（../raw/sessions/Sxx_* 存在）—— 要重拍先 rm -rf
#   2) 块不够（scenarios.yaml 的 available=false，由 DEFAULT_INVENTORY 算出来）
# ============================================================================
set -uo pipefail
cd "$(dirname "$0")" || exit 1

COUNT=150
DRY=0
for a in "$@"; do
  case "$a" in
    --dry-run) DRY=1 ;;
    ''|*[!0-9]*) echo "未知参数：$a" >&2; exit 2 ;;
    *) COUNT="$a" ;;
  esac
done

SESSIONS=../raw/sessions

# 输出 "标题|备注|可拍(1/0)"。场景表只存在 scenarios.yaml 一份，shell 不重复维护。
scenario_info() {
  python3 - "$1" <<'PY'
import sys, pathlib, yaml
sid = sys.argv[1]
d = yaml.safe_load(pathlib.Path("scenarios.yaml").read_text(encoding="utf-8"))
row = next(r for r in d["scenarios"] if r["sid"] == sid)
print("%s|%s|%s" % (row["title"], row.get("note") or "",
                    "1" if row.get("available", True) else "0"))
PY
}

for SID in S01 S03 S04 S05 S06 S07 S08 S09 S10 S11 S02 S12 S13 S14 S15; do
  info=$(scenario_info "$SID") || { echo "[FATAL] 读不到 scenarios.yaml" >&2; exit 3; }
  title="${info%%|*}"
  rest="${info#*|}"
  note="${rest%|*}"
  avail="${rest##*|}"

  if [ "$avail" != "1" ]; then
    echo "=== $SID $title —— 块不够，跳过（补块后 --inventory red=2,blue=2,top=1 再 --emit）"
    continue
  fi
  if compgen -G "$SESSIONS/${SID}_*" >/dev/null; then
    echo "=== $SID $title —— 已拍过，跳过（要重拍：rm -rf $SESSIONS/${SID}_*）"
    continue
  fi

  echo
  echo "=== $SID $title —— 本场景 $COUNT 张 ==="
  [ -n "$note" ] && echo "    摆放：$note"
  if [ "$DRY" -eq 1 ]; then
    echo "    [dry-run] ./capture.sh --scenario $SID --count $COUNT"
    continue
  fi
  echo "    摆好后按 Enter 开始（拍的过程中绕塔走一圈，每个角度停稳 1 秒）"
  read -r _

  ./capture.sh --scenario "$SID" --count "$COUNT" \
    || { echo "    [警告] 本场景采集异常，继续下一个"; continue; }

  sess=$(ls -dt "$SESSIONS"/${SID}_* 2>/dev/null | head -1)
  [ -n "$sess" ] && python3 ../evaluation/inspect_batch.py "$sess" --step 10
done

echo
echo "=== 全部完成，总进度 ==="
python3 ../taxonomy/capture_plan.py --progress
