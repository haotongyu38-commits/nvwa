"""A53-03：先验点云来源校验的回归测试。

守的核心命题：**没有可证明来源的图，不能用于定位；示例图在任何用途下都不能用。**

这不是形式主义。图错了，GICP 依然会收敛得很好，依然会给出漂亮的
inlier / 协方差 / fitness —— 只是位姿对的不是真实场地，而且下游
没有任何指标会报警。唯一能挡住这种错误的，就是来源校验。
"""

from __future__ import annotations

import hashlib
import importlib.util
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts/check_prior_map.py"
MANIFESTS = ROOT / "field/prior_map_manifests"


def _load():
    spec = importlib.util.spec_from_file_location("check_prior_map", SCRIPT)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    # dataclass/typing 在 exec_module 期间需要模块已注册，否则前向引用解析失败
    sys.modules["check_prior_map"] = module
    spec.loader.exec_module(module)
    return module


cpm = _load()


def _write_pcd(path: pathlib.Path, payload: bytes = b"PCD v0.7 fake") -> None:
    path.write_bytes(payload)


def _write_manifest(directory: pathlib.Path, pcd: pathlib.Path, source_class: str, **extra) -> None:
    digest = hashlib.sha256(pcd.read_bytes()).hexdigest()
    lines = [
        f"source_class: {source_class}",
        f"sha256: {extra.get('sha256', digest)}",
        "frame_id: map",
        "captured_at: '2026-11-20T10:00:00+08:00'",
        "sensor: MID360",
        "operator: test",
    ]
    directory.mkdir(parents=True, exist_ok=True)
    (directory / f"{digest[:16]}.yaml").write_text("\n".join(lines) + "\n", encoding="utf-8")


def test_missing_pcd_is_reported(tmp_path: pathlib.Path) -> None:
    ok, reason, _ = cpm.check(tmp_path / "nope.pcd", "lab", tmp_path / "m")
    assert not ok
    assert reason == "PCD_NOT_FOUND"


def test_no_manifest_means_unverified_not_allowed(tmp_path: pathlib.Path) -> None:
    """没有登记不等于「默认能用」。"""
    pcd = tmp_path / "map.pcd"
    _write_pcd(pcd)
    ok, reason, detail = cpm.check(pcd, "lab", tmp_path / "m")
    assert not ok, "没有来源记录就必须拒绝，不能默认放行"
    assert reason == "PRIOR_MAP_UNVERIFIED"
    assert detail["sha256"] == hashlib.sha256(pcd.read_bytes()).hexdigest()


def test_field_survey_passes_for_competition(tmp_path: pathlib.Path) -> None:
    pcd = tmp_path / "field.pcd"
    _write_pcd(pcd)
    _write_manifest(tmp_path / "m", pcd, "field_survey")
    ok, reason, detail = cpm.check(pcd, "competition", tmp_path / "m")
    assert ok, reason
    assert detail["source_class"] == "field_survey"


def test_lab_map_cannot_be_used_for_competition(tmp_path: pathlib.Path) -> None:
    """实验室图定位到实验室坐标系，比赛时系统会稳定地「找错房间」。"""
    pcd = tmp_path / "lab.pcd"
    _write_pcd(pcd)
    _write_manifest(tmp_path / "m", pcd, "lab_scan")
    ok, reason, detail = cpm.check(pcd, "competition", tmp_path / "m")
    assert not ok
    assert reason == "PRIOR_MAP_UNSUITABLE_FOR_PURPOSE"
    assert detail["allowed"] == ["field_survey"]

    ok_lab, reason_lab, _ = cpm.check(pcd, "lab", tmp_path / "m")
    assert ok_lab, reason_lab


def test_upstream_sample_is_rejected_everywhere(tmp_path: pathlib.Path) -> None:
    """上游示例连「我们的实验室」都不是，任何有定位语义的用途都不能用。"""
    pcd = tmp_path / "sample.pcd"
    _write_pcd(pcd)
    _write_manifest(tmp_path / "m", pcd, "upstream_sample")
    for purpose in ("competition", "lab", "offline"):
        ok, reason, _ = cpm.check(pcd, purpose, tmp_path / "m")
        assert not ok, f"{purpose} 用途下居然放过了上游示例图"
        assert reason == "PRIOR_MAP_IS_UPSTREAM_SAMPLE"


def test_sha_mismatch_is_detected(tmp_path: pathlib.Path) -> None:
    """manifest 与文件不是同一份，说明其中一方被换过。"""
    pcd = tmp_path / "map.pcd"
    _write_pcd(pcd)
    _write_manifest(tmp_path / "m", pcd, "field_survey", sha256="0" * 64)
    ok, reason, detail = cpm.check(pcd, "lab", tmp_path / "m")
    assert not ok
    assert reason == "PRIOR_MAP_SHA_MISMATCH"
    assert detail["recorded"] == "0" * 64


def test_swapping_the_file_invalidates_the_manifest(tmp_path: pathlib.Path) -> None:
    """换掉 PCD 内容后，原来的 manifest 必须失效（按 sha256 查找）。"""
    pcd = tmp_path / "map.pcd"
    _write_pcd(pcd, b"original")
    _write_manifest(tmp_path / "m", pcd, "field_survey")
    assert cpm.check(pcd, "competition", tmp_path / "m")[0]

    _write_pcd(pcd, b"swapped in something else")
    ok, reason, _ = cpm.check(pcd, "competition", tmp_path / "m")
    assert not ok
    assert reason == "PRIOR_MAP_UNVERIFIED", (
        '新内容没有对应 manifest，必须回到「没有来源记录」状态'
    )


def test_invalid_manifest_is_rejected_not_ignored(tmp_path: pathlib.Path) -> None:
    pcd = tmp_path / "map.pcd"
    _write_pcd(pcd)
    digest = hashlib.sha256(pcd.read_bytes()).hexdigest()
    directory = tmp_path / "m"
    directory.mkdir()
    (directory / f"{digest[:16]}.yaml").write_text(
        f"source_class: nonsense\nsha256: {digest}\n", encoding="utf-8"
    )
    ok, reason, _ = cpm.check(pcd, "lab", directory)
    assert not ok
    assert reason == "PRIOR_MAP_MANIFEST_INVALID"


def test_unknown_purpose_is_rejected() -> None:
    ok, reason, _ = cpm.check(pathlib.Path("/dev/null"), "whatever")
    assert not ok
    assert reason == "UNKNOWN_PURPOSE"


def test_repository_registers_no_prior_map_yet() -> None:
    """仓库当前没有登记任何先验图 —— 与文档里的 UNKNOWN 保持一致。

    如果这个测试失败了，说明有人加了一份 manifest。那时候请一并更新
    docs/lidar/A_LINE_STATUS.md 的 A53-03 状态，不要只改一处。
    """
    manifests = sorted(MANIFESTS.glob("*.yaml")) if MANIFESTS.is_dir() else []
    assert manifests == [], (
        f"突然出现了 manifest：{[p.name for p in manifests]}。"
        "先确认它记录的是真实采集，再同步更新 A 线状态文档。"
    )
