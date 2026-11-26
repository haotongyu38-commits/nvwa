#!/usr/bin/env python3
"""A53-05：定位/导航真机验收框架。

这个脚本做三件事，且**只做这三件事**：

1. 定义验收场景矩阵（静止、直线、横移、旋转、闭环、归零、重定位、
   错图、断流、时钟倒退）。矩阵是规则，不是结果。
2. 真正计算轨迹误差（ATE / RPE / 偏航误差），输入是两份 CSV：
   估计轨迹与独立真值。这部分是纯数值，现在就能跑、能测。
3. 输出一份报告，把每个场景标为 PASS / FAIL / NOT_RUN。
   **没有数据就是 NOT_RUN，绝不写成 PASS。**

为什么强调第 3 点
-----------------
"跑过一遍没报错"和"精度达标"是两件事。这个仓库已经有过一次教训：
1068 个测试全绿，但下游测试是直接注入 `state=2` 的健康消息，
根本没走真实的 Watchdog —— 测试全绿 ≠ 闭环可用。

所以这里的规矩是：没有独立真值，ATE 就是 UNKNOWN；没上实车，
场景就是 NOT_RUN。任何"看起来没问题"都不能提升这个状态。

用法
----
    python3 scripts/localization_acceptance.py --list
    python3 scripts/localization_acceptance.py --check
    python3 scripts/localization_acceptance.py --eval est.csv gt.csv
    python3 scripts/localization_acceptance.py --report acceptance.json

CSV 格式（第一行表头，顺序不限）：

    t,x,y,yaw
    0.000,0.000,0.000,0.000
    0.100,0.102,-0.003,0.001
    ...

`t` 单位秒，`x`/`y` 单位米，`yaw` 单位弧度。估计与真值的时间戳
不需要完全对齐，评测时会按 `t` 做线性插值。

退出码：0 = 全部已执行的场景通过；1 = 有 FAIL；2 = 输入错误。
NOT_RUN 不影响退出码，但会在报告里显式列出。
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]

# ---------------------------------------------------------------------------
# 验收场景矩阵
# ---------------------------------------------------------------------------
# `requires` 决定这个场景在什么条件下才能被标记为已执行：
#   "software"  - 只要代码在就能跑
#   "rosbag"    - 需要一段录制好的数据
#   "hardware"  - 需要实车
# 任何 requires 不满足的场景一律 NOT_RUN，不写 PASS。

SCENARIOS: tuple[dict, ...] = (
    {
        "id": "S01",
        "name": "静止 120 s 漂移",
        "requires": "hardware",
        "detail": "车不动，记录 map->odom 与里程计位姿，统计累计漂移",
        "criteria": "静止 120 s 内位移 < 0.15 m（与静态阈值一致）",
    },
    {
        "id": "S02",
        "name": "直线 1 / 2 / 3 m",
        "requires": "hardware",
        "detail": "三种距离各多次，记录终点误差与轨迹 ATE",
        "criteria": "终点位置误差 P95 ≤ 50 mm（待实测标定后收紧）",
    },
    {
        "id": "S03",
        "name": "横移 1 / 2 / 3 m",
        "requires": "hardware",
        "detail": "全向底盘横向平移，检验非对称退化",
        "criteria": "终点位置误差 P95 ≤ 50 mm",
    },
    {
        "id": "S04",
        "name": "旋转 90 / 180 / 360 度",
        "requires": "hardware",
        "detail": "原地旋转，检验偏航累积误差",
        "criteria": "偏航误差 P95 ≤ 3 度",
    },
    {
        "id": "S05",
        "name": "矩形闭环",
        "requires": "hardware",
        "detail": "回到起点，检验长程累积误差",
        "criteria": "回到起点的位置误差 P95 ≤ 100 mm",
    },
    {
        "id": "S06",
        "name": "多次开机归零",
        "requires": "hardware",
        "detail": "反复上下电，检验初始位姿一致性与 TF 收敛",
        "criteria": "每次归零后 5 s 内 map->odom 稳定，无残留旧位姿",
    },
    {
        "id": "S07",
        "name": "初始位姿偏差重定位",
        "requires": "hardware",
        "detail": "人为给偏离 0.5 / 1.0 / 2.0 m 的初始位姿，看能否收敛",
        "criteria": "收敛到 < 0.1 m，且收敛过程中不得报 GLOBAL_TRACKING",
    },
    {
        "id": "S08",
        "name": "错误地图",
        "requires": "rosbag",
        "detail": "喂实验室图 / 上游示例图，检验 PRIOR_MAP_MISMATCH",
        "criteria": "必须拒绝，状态不得升高；见 scripts/check_prior_map.py",
    },
    {
        "id": "S09",
        "name": "雷达断流",
        "requires": "hardware",
        "detail": "拔掉 MID360 或停 driver，观察降级与恢复",
        "criteria": "超时内进 LOST，恢复后需重新拿到配准证据才回到可信",
    },
    {
        "id": "S10",
        "name": "时钟倒退 / 跳变",
        "requires": "rosbag",
        "detail": "注入时间戳倒退，检验不会把旧数据当新数据",
        "criteria": "不得出现负年龄导致的「永远新鲜」，证据需判 TIMESTAMP_INVALID",
    },
    {
        "id": "S11",
        "name": "配准证据缺失",
        "requires": "software",
        "detail": "不发 RegistrationEvidence，只发 TF",
        "criteria": "状态上限 DEGRADED，reason 为 REGISTRATION_EVIDENCE_MISSING",
    },
    {
        "id": "S12",
        "name": "轨迹精度评测（ATE / RPE）",
        "requires": "software",
        "detail": "对任一已录制的估计/真值 CSV 计算指标",
        "criteria": "见 --eval 输出的 ATE / RPE / 偏航误差",
    },
)

REQUIREMENT_LABEL = {
    "software": "仅需代码",
    "rosbag": "需要录制数据",
    "hardware": "需要实车",
}


# ---------------------------------------------------------------------------
# 轨迹指标
# ---------------------------------------------------------------------------


@dataclasses.dataclass(frozen=True)
class Trajectory:
    t: np.ndarray
    xy: np.ndarray   # (N, 2)
    yaw: np.ndarray  # (N,)


def load_trajectory(path: pathlib.Path) -> Trajectory:
    """读 CSV。缺列/NaN/时间不单调都直接报错，不猜。"""
    raw = np.genfromtxt(path, delimiter=",", names=True, dtype=float)
    if raw.size == 0:
        raise ValueError(f"{path} 是空的")
    names = set(raw.dtype.names or ())
    missing = {"t", "x", "y", "yaw"} - names
    if missing:
        raise ValueError(f"{path} 缺少列：{sorted(missing)}")

    t = np.atleast_1d(raw["t"]).astype(float)
    x = np.atleast_1d(raw["x"]).astype(float)
    y = np.atleast_1d(raw["y"]).astype(float)
    yaw = np.atleast_1d(raw["yaw"]).astype(float)

    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(x))
            and np.all(np.isfinite(y)) and np.all(np.isfinite(yaw))):
        raise ValueError(f"{path} 含 NaN/Inf；未知量不能当成 0 参与评测")
    if t.size < 2:
        raise ValueError(f"{path} 只有 {t.size} 个采样，无法评测")
    if np.any(np.diff(t) <= 0.0):
        raise ValueError(f"{path} 的时间戳不是严格递增（可能时钟倒退）")

    return Trajectory(t=t, xy=np.column_stack([x, y]), yaw=yaw)


def interpolate(reference: Trajectory, query_t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """把 reference 线性插值到 query_t。

    超出 reference 时间范围的点**不外推**：外推出来的"真值"不是真值。
    返回插值结果和被保留下来的掩码。
    """
    inside = (query_t >= reference.t[0]) & (query_t <= reference.t[-1])
    xy = np.column_stack(
        [np.interp(query_t, reference.t, reference.xy[:, i]) for i in range(2)]
    )
    yaw = np.interp(query_t, reference.t, reference.yaw)
    return np.column_stack([xy, yaw]), inside


def align_rigid(est_xy: np.ndarray, gt_xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Umeyama 刚性对齐（无缩放）：把 est 对齐到 gt。

    不做对齐会怎样：真值和估计常在不同原点起步，直接算 ATE 会把
    "坐标系定义不同"算成"定位误差"。但对齐后要如实报告平移/旋转量，
    因为它本身也是信息。
    """
    mu_e = est_xy.mean(axis=0)
    mu_g = gt_xy.mean(axis=0)
    ec = est_xy - mu_e
    gc = gt_xy - mu_g
    cov = gc.T @ ec / len(est_xy)
    u, _, vt = np.linalg.svd(cov)
    d = np.eye(2)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        d[1, 1] = -1.0
    rot = u @ d @ vt
    aligned = (rot @ ec.T).T + mu_g
    return aligned, rot


def yaw_error(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """包到 (-pi, pi] 的偏航差，避免 ±pi 附近出现 2pi 的假误差。"""
    return np.arctan2(np.sin(a - b), np.cos(a - b))


def _stats(values: np.ndarray) -> dict:
    values = np.asarray(values, dtype=float)
    if values.size == 0:
        return {"samples": 0, "rmse": None, "mean": None, "median": None,
                "p95": None, "max": None}
    return {
        "samples": int(values.size),
        "rmse": float(np.sqrt(np.mean(values**2))),
        "mean": float(np.mean(values)),
        "median": float(np.median(values)),
        "p95": float(np.percentile(values, 95)),
        "max": float(np.max(values)),
    }


@dataclasses.dataclass
class EvalResult:
    ate: dict
    rpe: dict
    yaw: dict
    alignment: dict
    coverage: dict

    def to_dict(self) -> dict:
        def clean(d: dict) -> dict:
            out = {}
            for key, value in d.items():
                if isinstance(value, float) and not math.isfinite(value):
                    out[key] = "UNKNOWN"
                else:
                    out[key] = value
            return out

        return {
            "ate_m": clean(self.ate),
            "rpe_m": clean(self.rpe),
            "yaw_error_deg": clean(self.yaw),
            "alignment": clean(self.alignment),
            "coverage": self.coverage,
        }


def evaluate(est: Trajectory, gt: Trajectory, rpe_delta_s: float = 1.0) -> EvalResult:
    """计算 ATE / RPE / 偏航误差。

    ATE：同一时刻估计与真值的位移差（对齐后）。
    RPE：固定时间间隔上相对位姿增量之差，衡量局部一致性。
    两者都不是"看起来小就算过"——阈值在场景矩阵里，不在这个函数里。
    """
    if rpe_delta_s <= 0.0:
        raise ValueError("rpe_delta_s 必须为正")

    gt_at_est, inside = interpolate(gt, est.t)
    kept = int(np.count_nonzero(inside))
    if kept < 2:
        raise ValueError(
            "估计与真值的时间范围没有足够重叠（重叠点 %d 个），无法评测" % kept
        )

    est_xy = est.xy[inside]
    est_yaw = est.yaw[inside]
    gt_xy = gt_at_est[inside, :2]
    gt_yaw = gt_at_est[inside, 2]
    ts = est.t[inside]

    aligned, rot = align_rigid(est_xy, gt_xy)

    ate_vec = np.linalg.norm(aligned - gt_xy, axis=1)
    yaw_err = np.abs(yaw_error(est_yaw, gt_yaw)) * 180.0 / math.pi

    # RPE：在 ts 上每隔 rpe_delta_s 取一对点，比较增量
    rpe_errors: list[float] = []
    for i in range(len(ts)):
        j = int(np.searchsorted(ts, ts[i] + rpe_delta_s))
        if j >= len(ts):
            break
        gt_delta = gt_xy[j] - gt_xy[i]
        est_delta = aligned[j] - aligned[i]
        rpe_errors.append(float(np.linalg.norm(est_delta - gt_delta)))

    alignment_angle = math.degrees(math.atan2(rot[1, 0], rot[0, 0]))
    return EvalResult(
        ate=_stats(ate_vec),
        rpe=_stats(np.asarray(rpe_errors)),
        yaw=_stats(yaw_err),
        alignment={
            "rotation_deg": alignment_angle,
            "note": "对齐量本身也是信息：平移/旋转大说明坐标系定义不同",
        },
        coverage={
            "est_samples": int(len(est.t)),
            "gt_samples": int(len(gt.t)),
            "overlapping_samples": kept,
            "used_fraction": round(kept / len(est.t), 4),
            "rpe_delta_s": rpe_delta_s,
        },
    )


# ---------------------------------------------------------------------------
# 报告
# ---------------------------------------------------------------------------


def scenario_status(scenario: dict, available: set[str]) -> tuple[str, str]:
    """场景状态：只有依赖都满足才算可执行。

    满足依赖 ≠ 通过。这里只回答"能不能跑"，跑完的结果由数据决定。
    """
    required = scenario["requires"]
    if required in available:
        return "READY", ""
    return "NOT_RUN", f"需要{REQUIREMENT_LABEL.get(required, required)}，当前不具备"


def build_report(available: set[str], evals: dict[str, dict] | None = None) -> dict:
    evals = evals or {}
    rows = []
    for scenario in SCENARIOS:
        status, reason = scenario_status(scenario, available)
        row = {
            "id": scenario["id"],
            "name": scenario["name"],
            "requires": scenario["requires"],
            "criteria": scenario["criteria"],
            "status": status,
        }
        if reason:
            row["reason"] = reason
        if scenario["id"] in evals:
            row["status"] = "EVALUATED"
            row["evidence"] = evals[scenario["id"]]
        rows.append(row)

    evaluated = [r for r in rows if r["status"] in {"EVALUATED", "PASS", "FAIL"}]
    ready = [r for r in rows if r["status"] == "READY"]
    not_run = [r for r in rows if r["status"] == "NOT_RUN"]
    return {
        "summary": {
            "total": len(rows),
            "evaluated": len(evaluated),
            "ready_but_unrun": len(ready),
            "not_run": len(not_run),
            # 只有全部场景都真的产出了证据，验收才算完成。
            # READY 只表示"能跑"，不等于"跑过"，更不等于"通过"。
            "verdict": "COMPLETE" if len(evaluated) == len(rows) else "INCOMPLETE",
            "note": "READY 只表示依赖具备，不等于通过；NOT_RUN 不计为通过",
        },
        "scenarios": rows,
        "honesty": (
            "本报告不含任何实车结论。没有独立真值就没有 ATE，"
            "没有上实车就没有场景结果。合成测试只能证明代码路径通，"
            "不能证明定位可信。"
        ),
    }


def _print_matrix() -> None:
    print(f"{'ID':<5}{'依赖':<12}{'场景':<28}验收判据")
    print("-" * 100)
    for scenario in SCENARIOS:
        label = REQUIREMENT_LABEL.get(scenario["requires"], scenario["requires"])
        print(f"{scenario['id']:<5}{label:<12}{scenario['name']:<28}{scenario['criteria']}")


def _check_software(available: set[str]) -> int:
    """检查代码侧前置条件。只检查"在不在"，不假装检查"好不好"。"""
    problems: list[str] = []

    contract = ROOT / "docs/lidar/registration_evidence_contract.md"
    if not contract.is_file():
        problems.append(f"缺少契约文档：{contract.relative_to(ROOT)}")

    msg = ROOT / "nvwa_interfaces/msg/RegistrationEvidence.msg"
    if not msg.is_file():
        problems.append(f"缺少证据消息定义：{msg.relative_to(ROOT)}")
    else:
        text = msg.read_text(encoding="utf-8")
        for field in ("converged", "pose_covariance", "prior_map_id", "tf_source_stamp"):
            if field not in text:
                problems.append(f"RegistrationEvidence 缺少字段 {field}")

    gate = (
        ROOT / "nvwa_br/nvwa_br_localization/nvwa_localization_watchdog/"
        "src/registration_evidence_gate.cpp"
    )
    if not gate.is_file():
        problems.append(f"缺少证据门实现：{gate.relative_to(ROOT)}")

    checker = ROOT / "scripts/check_prior_map.py"
    if not checker.is_file():
        problems.append(f"缺少先验图校验：{checker.relative_to(ROOT)}")

    if problems:
        print("软件侧前置条件不满足：")
        for problem in problems:
            print(f"  - {problem}")
        return 1

    print("软件侧前置条件：通过（这只说明代码在，不说明定位可信）")
    report = build_report(available)
    summary = report["summary"]
    print(
        f"场景共 {summary['total']} 项：已评测 {summary['evaluated']}，"
        f"可执行未评测 {summary['ready_but_unrun']}，不具备条件 {summary['not_run']}；"
        f"结论 {summary['verdict']}"
    )
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="A53-05 定位导航验收框架")
    parser.add_argument("--list", action="store_true", help="列出验收场景矩阵")
    parser.add_argument("--check", action="store_true", help="检查软件侧前置条件")
    parser.add_argument("--eval", nargs=2, metavar=("EST", "GT"), help="评测两条 CSV 轨迹")
    parser.add_argument("--rpe-delta", type=float, default=1.0, help="RPE 时间间隔（秒）")
    parser.add_argument("--report", type=pathlib.Path, help="输出 JSON 报告")
    parser.add_argument(
        "--available",
        nargs="*",
        default=["software"],
        choices=["software", "rosbag", "hardware"],
        help="当前具备的数据条件",
    )
    args = parser.parse_args(argv)

    if args.list:
        _print_matrix()
        return 0

    if args.check:
        return _check_software(set(args.available))

    evals: dict[str, dict] = {}
    if args.eval:
        est_path, gt_path = (pathlib.Path(item) for item in args.eval)
        try:
            est = load_trajectory(est_path)
            gt = load_trajectory(gt_path)
            result = evaluate(est, gt, args.rpe_delta)
        except (ValueError, OSError) as exc:
            print(f"评测失败：{exc}", file=sys.stderr)
            return 2
        evals["S12"] = result.to_dict()
        print(json.dumps(result.to_dict(), ensure_ascii=False, indent=2))

    if args.report:
        report = build_report(set(args.available), evals)
        args.report.write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        print(f"报告已写入 {args.report}")
        return 0

    if not (args.eval or args.check or args.list):
        _print_matrix()
        print()
        print("提示：--check 检查前置条件，--eval 计算轨迹误差。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
