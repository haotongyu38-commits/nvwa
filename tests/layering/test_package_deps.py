"""守"package.xml 必须声明工作区内依赖"这条规则。

为什么值得单独立一条用例
------------------------
这类缺陷的症状极隐蔽：本机能编、单元测试全过、CI 之外的任何检查都发现不了，
只有**干净检出**（CI、新同事的机器）才会失败。而失败信息是

    CMake Error at CMakeLists.txt:16 (find_package):
      By not providing "Findnvwa_interfaces.cmake" ...

它指向的是 CMakeLists，看不出真正原因是 package.xml 少了一行。

实际发生过：`point_lio_adapter` 的 CMakeLists 里 `find_package(nvwa_interfaces)`，
package.xml 却只声明了 `ament_cmake` / `eigen` / `ament_cmake_gtest`。
本地一直能编，因为 `/tmp/im` 里早就装好了 nvwa_interfaces——直到临时目录
被清掉、真正从零构建时才暴露。这和 Livox SDK2 那份 `.so` 属于同一类问题。
"""

from __future__ import annotations

import importlib.util
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts/check_package_deps.py"


def _load_module():
    spec = importlib.util.spec_from_file_location("check_package_deps", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    # dataclass/typing 需要模块已注册，否则 exec 时解析不到 __dict__
    sys.modules["check_package_deps"] = module
    spec.loader.exec_module(module)
    return module


def test_repo_declares_all_workspace_dependencies() -> None:
    """真实仓库不得有未声明的工作区内依赖。"""
    module = _load_module()
    problems = module.audit(ROOT)
    assert not problems, "以下包用了工作区内的包但没在 package.xml 声明：" + "; ".join(
        f"{name} 缺 {', '.join(missing)}" for name, missing in problems
    )


def test_script_exits_zero_on_clean_repo() -> None:
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--quiet"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr


def test_audit_detects_missing_declaration(tmp_path: pathlib.Path) -> None:
    """反向验证：故意漏声明必须被抓到。抓不到这个守卫就是摆设。"""
    module = _load_module()

    # 先造出被依赖的那个包本身：只有"工作区内存在"的包才在检查范围内
    # （/opt/ros 里的包不会因为排序失败，那是 rosdep 的问题，另说）
    base = tmp_path / "pkg_base"
    base.mkdir()
    (base / "package.xml").write_text(
        '<package format="3"><name>pkg_base</name></package>', encoding="utf-8"
    )

    good = tmp_path / "pkg_good"
    good.mkdir()
    (good / "package.xml").write_text(
        '<package format="3"><name>pkg_good</name>'
        "<depend>pkg_base</depend></package>",
        encoding="utf-8",
    )
    (good / "CMakeLists.txt").write_text(
        "find_package(pkg_base REQUIRED)\n", encoding="utf-8"
    )

    bad = tmp_path / "pkg_bad"
    bad.mkdir()
    (bad / "package.xml").write_text(
        '<package format="3"><name>pkg_bad</name>'
        "<depend>eigen</depend></package>",
        encoding="utf-8",
    )
    (bad / "CMakeLists.txt").write_text(
        "find_package(pkg_base REQUIRED)\n", encoding="utf-8"
    )

    problems = module.audit(tmp_path)
    assert problems == [("pkg_bad", ["pkg_base"])], problems


def test_commented_out_find_package_is_ignored(tmp_path: pathlib.Path) -> None:
    """注释掉的 find_package 不该算依赖，否则会逼着人声明用不到的东西。"""
    module = _load_module()

    pkg = tmp_path / "pkg"
    pkg.mkdir()
    (pkg / "package.xml").write_text(
        '<package format="3"><name>pkg</name></package>', encoding="utf-8"
    )
    (pkg / "CMakeLists.txt").write_text(
        "# find_package(pkg_base REQUIRED)  ← 早就删掉了\n",
        encoding="utf-8",
    )
    assert module.audit(tmp_path) == []
