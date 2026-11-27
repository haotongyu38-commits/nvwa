"""odom_accuracy_test 大屏仪表盘的纯函数与结构守卫。

为什么不直接 import 模块：`odom_accuracy_ui_node` 在模块顶层 import
matplotlib，而测试机上的 matplotlib/numpy 未必能加载（实测有
`numpy.core.multiarray failed to import` 的情况）。这里用 AST 只抽出
目标函数执行，既测的是真实源码，又不依赖 GUI 栈。
"""

import ast
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
UI_PATH = (ROOT / "nvwa_br" / "nvwa_br_localization" / "odom_accuracy_test"
           / "odom_accuracy_test" / "odom_accuracy_ui_node.py")


def _load(names):
    """从真实源码里抽出指定函数/赋值，返回它们的命名空间。"""
    source = UI_PATH.read_text(encoding="utf-8")
    tree = ast.parse(source)
    namespace = {"math": math}
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in names:
            module = ast.Module(body=[node], type_ignores=[])
            exec(compile(module, str(UI_PATH), "exec"), namespace)
        elif isinstance(node, ast.Assign):
            targets = [t.id for t in node.targets if isinstance(t, ast.Name)]
            if any(name in names for name in targets):
                module = ast.Module(body=[node], type_ignores=[])
                exec(compile(module, str(UI_PATH), "exec"), namespace)
    missing = set(names) - set(namespace)
    assert not missing, f"源码里找不到: {missing}"
    return namespace


@pytest.fixture(scope="module")
def ui():
    return _load({
        "signed_angle_error", "rotation_direction", "grade_color",
        "UI_TITLE", "AUTO_START_DELAY_S",
    })


def test_title_is_meic_nvwa(ui):
    assert ui["UI_TITLE"] == "MEIC_nvwa 雷达精度测试"


def test_auto_start_within_five_seconds(ui):
    assert ui["AUTO_START_DELAY_S"] == 5.0


@pytest.mark.parametrize("measured,target,expected", [
    # 用户实测场景：顺时针转一圈，里程计报 358°，误差应该是 -2°，不是 358。
    (358.0, 360.0, -2.0),
    # 同一个动作逆时针转：必须按 -360 比较，直接相减会得到 -718° 这种垃圾值。
    (-358.0, 360.0, +2.0),
    # 转过头
    (362.0, 360.0, +2.0),
    (-362.0, 360.0, -2.0),
    # 只转了一半
    (180.0, 360.0, -180.0),
    # 完全没动
    (0.0, 360.0, -360.0),
    # 差 0.4°，属于很准
    (359.6, 360.0, -0.4),
])
def test_signed_angle_error_is_direction_aware(ui, measured, target, expected):
    got = ui["signed_angle_error"](measured, target)
    assert got == pytest.approx(expected, abs=1e-9), (
        f"已转 {measured}° 目标 {target}° 的误差应为 {expected}°，实际 {got}°")


def test_signed_angle_error_never_explodes(ui):
    """任何组合都不该出现"两个值相加"量级的荒谬误差。"""
    error_of = ui["signed_angle_error"]
    for measured in (-720.0, -360.0, -358.0, -1.0, 0.0, 1.0, 358.0, 360.0, 720.0):
        for target in (0.0, 90.0, 180.0, 360.0, -360.0):
            error = error_of(measured, target)
            assert abs(error) <= max(abs(measured), abs(target)) + 1e-9, (
                f"已转 {measured}° 目标 {target}° 得到误差 {error}°，超出合理范围")


@pytest.mark.parametrize("measured,expected", [
    (358.0, "顺时针"),
    (-358.0, "逆时针"),
    (0.0, "未转动"),
    (0.01, "未转动"),
])
def test_rotation_direction(ui, measured, expected):
    assert ui["rotation_direction"](measured) == expected


def test_grade_color_thresholds(ui):
    color_of = ui["grade_color"]
    assert color_of(1.0, 2.0, 5.0) == "#7CFC8A", "2° 以内应为绿色"
    assert color_of(3.0, 2.0, 5.0) == "#FFD166", "5° 以内应为黄色"
    assert color_of(9.0, 2.0, 5.0) == "#FF7373", "超过 5° 应为红色"


def test_bottom_panels_collapsed():
    """底部原来三块面板（连接/节点/话题）挤占绘图区，已压成一条状态栏。"""
    text = UI_PATH.read_text(encoding="utf-8")
    for gone in ("ax_nodes", "ax_topics", "nodes_text", "topics_text"):
        assert gone not in text, (
            f"{gone} 仍然存在：底部面板没有压成一条状态栏")
    assert "ax_status" in text and "status_text" in text, "缺少统一状态栏"


def test_keyboard_and_auto_start_are_wired():
    text = UI_PATH.read_text(encoding="utf-8")
    assert "key_press_event" in text, "没有绑定键盘事件"
    assert "def on_key" in text, "没有键盘处理函数"
    assert "def _begin_fresh" in text, "自动开始与按键开始没有共用同一条路径"
    assert "_auto_started" in text and "_t_launch" in text, "没有自动开始的状态记录"


def test_angle_card_shows_error_first():
    """角度卡片第一行必须是误差，不是"已转角度"。"""
    text = UI_PATH.read_text(encoding="utf-8")
    assert "angle_err_card = f'{err:+.1f}°\\n已转" in text, (
        "角度卡片第一行不是误差：用户反馈 358° 时希望直接看到 -2°")


def test_update_only_touches_attributes_that_exist():
    """update() 里用到的每个 self.X 都必须在类里被赋值过。

    这是 GUI 起不来最常见的死法：改了布局、删了某个面板的创建代码，
    但 update() 还在引用 self.status_text / self.ros_text 之类的旧属性，
    结果第一帧就 AttributeError。没有图形界面的环境跑不了 UI，
    所以用静态检查兜住这一类。
    """
    tree = ast.parse(UI_PATH.read_text(encoding="utf-8"))

    assigned: set[str] = set()
    loaded_in_update: set[str] = set()

    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name):
            if node.value.id != "self":
                continue
            if isinstance(node.ctx, ast.Store):
                assigned.add(node.attr)

    for cls in [n for n in tree.body if isinstance(n, ast.ClassDef)]:
        # 方法名也算"存在"，否则 self._set_card(...) 会被误判
        for item in cls.body:
            if isinstance(item, ast.FunctionDef):
                assigned.add(item.name)
        for func in [n for n in cls.body if isinstance(n, ast.FunctionDef)
                     and n.name == "update"]:
            for node in ast.walk(func):
                if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name):
                    if node.value.id == "self" and isinstance(node.ctx, ast.Load):
                        loaded_in_update.add(node.attr)

    assert loaded_in_update, "没找到 update() 里对 self 的读取，检查函数名是否改了"
    missing = loaded_in_update - assigned
    assert not missing, (
        f"update() 引用了从未赋值的属性: {sorted(missing)}——"
        f"第一帧就会 AttributeError")


# ---- 命令行版的角度误差也必须方向感知 ----
#
# 实测踩过：逆时针转一圈，里程计累计 -358°，真值填 360，
# naive 相减得到 -718°，荒谬到没法解读。

CONSOLE_PATH = (ROOT / "nvwa_br" / "nvwa_br_localization" / "odom_accuracy_test"
                / "odom_accuracy_test" / "odom_accuracy_test_node.py")


@pytest.fixture(scope="module")
def console():
    tree = ast.parse(CONSOLE_PATH.read_text(encoding="utf-8"))
    namespace = {"math": math}
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == "signed_angle_error":
            module = ast.Module(body=[node], type_ignores=[])
            exec(compile(module, str(CONSOLE_PATH), "exec"), namespace)
    assert "signed_angle_error" in namespace, (
        "命令行版没有 signed_angle_error：逆时针转一圈会报 -718°")
    return namespace


@pytest.mark.parametrize("measured,target,expected", [
    (358.0, 360.0, -2.0),
    (-358.0, 360.0, +2.0),
    (362.0, 360.0, +2.0),
    (-362.0, 360.0, -2.0),
    (180.0, 360.0, -180.0),
    (0.0, 360.0, -360.0),
])
def test_console_signed_angle_error(console, measured, target, expected):
    got = console["signed_angle_error"](measured, target)
    assert got == pytest.approx(expected, abs=1e-9)


def test_console_relative_error_uses_abs_target():
    """相对误差的分母必须是 |真值|，否则逆时针时符号会翻。"""
    text = CONSOLE_PATH.read_text(encoding="utf-8")
    assert "err / abs(self.target_angle_deg) * 100" in text, (
        "相对误差仍用带符号的真值做分母，逆时针时符号会翻")

