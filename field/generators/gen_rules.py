#!/usr/bin/env python3
"""规则常量单一来源的"镜像生成 + 漂移检测"工具。

为什么不是"从 yaml 生成 C++"
---------------------------
R7 的 `nvwa_facts/include/nvwa_facts/rules.hpp` 已经是被 13 个快照测试
（`test_rules_v3_snapshot.cpp`）钉死的编译期来源：每条常量带条号注释、派生几何和
交接/计分语义。把它改成"由 yaml 生成"等于重写一个已经验证正确的规则层，
工作书要求的是**重构而不是重写**。

因此本工程让二者互补：

  rules.hpp + rules.cpp  —— 编译期唯一来源（C++ 直接用，带条号注释）
  rules_v3.yaml          —— 它的机器可读镜像（审计、脚本、跨语言引用都读它）

`gen_rules.py --check` 保证两者永不漂移：谁手改了 hpp/cpp 里的数值却没重新生成镜像，
`tests/rules/test_rules_single_source.py` 会红。

注意：真实数值来自 `rules.cpp` 里的聚合初始化（`const BlockSpec FOUNDATION{...}`），
本脚本按 struct 成员顺序做位置映射，不是猜名字。

用法
----
  python3 field/generators/gen_rules.py --emit     # 重新生成 rules_v3.yaml
  python3 field/generators/gen_rules.py --check    # 漂移检测
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import Any

import yaml

REPO = Path(__file__).resolve().parent.parent.parent
PKG = REPO / "nvwa_common/nvwa_facts"
RULES_HPP = PKG / "include/nvwa_facts/rules.hpp"
RULES_CPP = PKG / "src/rules.cpp"
RULES_YAML = REPO / "field/official_reference/rules_v3.yaml"

CLAUSE_PATTERN = re.compile(r"(术语\s*\d+|[0-9]+(?:\.[0-9]+)+[a-z]?)")
STRUCT_PATTERN = re.compile(r"^struct\s+(?P<name>\w+)\s*\{")
# 成员两种写法都要吃：`double x = 0.5;` 与 `std::array<double, 3> x{{0.5,0.5,0.5}};`
MEMBER_PATTERN = re.compile(
    r"^\s+(?P<type>std::array<(?:double|int),\s*\d+>|double|int|bool|std::string)"
    r"\s+(?P<name>[A-Za-z_]\w*)\s*(?P<rest>[={\[].*)?;\s*$"
)


def member_default(rest: str | None) -> Any:
    """从 `= 0.5` / `{{0.5,0.5,0.5}}` 里取默认值；无初值返回 None。"""
    if not rest:
        return None
    rest = rest.strip()
    if rest.startswith("="):
        return parse_scalar(rest[1:])
    return parse_scalar(rest)
INSTANCE_PATTERN = re.compile(r"^const\s+(?P<type>\w+)\s+(?P<instance>\w+)\s*\{", re.MULTILINE)
FREE_CONST_PATTERN = re.compile(
    r"^inline const(?:expr)?\s+(?P<type>const char \*|double|int|bool|"
    r"std::array<double,\s*\d+>)\s+(?P<name>[A-Za-z_]\w*)\s*(?:=\s*(?P<value>.+?)"
    r"|(?P<braced>\{.+?\}));\s*$"
)

# 显式歧义登记表：只有规则正文与附录真的冲突的常量才进这里。
#
# 为什么不用"注释里出现'矛盾'就标红"的启发式：rules.cpp 里讨论塔顶重量冲突的注释块
# 恰好写在 FOUNDATION 实例上方，启发式会把**塔基**（600 g±20%，毫无歧义）也标成歧义，
# 于是"歧义"这个标记就失去了判别力。歧义必须逐条人工登记。
AMBIGUITY_REGISTRY: dict[str, str] = {
    "TOP.mass_g": (
        "正文术语 12 写 220 g±20%，附录 1 写 200 g±20%，两处冲突；"
        "澄清前禁止用重量做品类判据。见 docs/audit/rules_v3_diff.md"
    ),
}


def split_top_level(text: str) -> list[str]:
    """按顶层逗号切分，忽略 {} 与 () 内部的逗号。"""
    pieces: list[str] = []
    depth = 0
    current: list[str] = []
    for char in text:
        if char in "{(":
            depth += 1
        elif char in "})":
            depth -= 1
        if char == "," and depth == 0:
            pieces.append("".join(current))
            current = []
            continue
        current.append(char)
    if current:
        pieces.append("".join(current))
    return [piece.strip() for piece in pieces if piece.strip()]


def parse_scalar(raw: str) -> Any:
    raw = raw.strip()
    if raw.startswith("{"):
        inner = raw
        while inner.startswith("{") and inner.endswith("}") and len(inner) > 1:
            inner = inner[1:-1].strip()
        return [parse_scalar(item) for item in split_top_level(inner)]
    if (raw.startswith('"') and raw.endswith('"')) or (raw.startswith("'") and raw.endswith("'")):
        return raw[1:-1]
    for cast in (int, float):
        try:
            return cast(raw.rstrip("fFuUlL"))
        except ValueError:
            continue
    return raw


def extract_block(text: str, start_index: int) -> str:
    """从 '{' 之后开始，返回块内容。支持嵌套花括号。"""
    depth = 1
    index = start_index
    while index < len(text):
        if text[index] == "{":
            depth += 1
        elif text[index] == "}":
            depth -= 1
            if depth == 0:
                return text[start_index:index]
        index += 1
    raise ValueError("花括号不平衡")


def struct_members() -> dict[str, list[dict[str, Any]]]:
    lines = RULES_HPP.read_text(encoding="utf-8").splitlines()
    structs: dict[str, list[dict[str, Any]]] = {}
    current: str | None = None
    depth = 0
    for index, line in enumerate(lines, start=1):
        start = STRUCT_PATTERN.match(line)
        if start and current is None:
            current = start.group("name")
            structs.setdefault(current, [])
            depth = 0
        if current is None:
            continue
        depth += line.count("{") - line.count("}")
        member = MEMBER_PATTERN.match(line)
        if member:
            comment: list[str] = []
            back = index - 2
            while back >= 0 and lines[back].strip().startswith("//"):
                comment.insert(0, lines[back].strip().lstrip("/").strip())
                back -= 1
            found = CLAUSE_PATTERN.findall(" ".join(comment))
            structs[current].append(
                {
                    "type": re.sub(r"\s+", "", member.group("type")),
                    "name": member.group("name"),
                    "default": member_default(member.group("rest")),
                    "clause": found[-1] if found else None,
                    "comment": " ".join(comment)[:200],
                    "line": index,
                }
            )
        if current is not None and depth <= 0:
            current = None
    return structs


def instances(structs: dict[str, list[dict[str, Any]]]) -> dict[str, dict[str, Any]]:
    text = RULES_CPP.read_text(encoding="utf-8")
    lines = text.splitlines()
    result: dict[str, dict[str, Any]] = {}
    for match in INSTANCE_PATTERN.finditer(text):
        try:
            body = extract_block(text, match.end())
        except ValueError:
            continue
        items = split_top_level(body)
        members = structs.get(match.group("type"), [])
        values: dict[str, Any] = {}
        for position, member in enumerate(members):
            values[member["name"]] = (
                parse_scalar(items[position]) if position < len(items) else member["default"]
            )
        start_line = text.count("\n", 0, match.start()) + 1
        comment_lines: list[str] = []
        back = start_line - 2
        while back >= 0 and lines[back].strip().startswith("//"):
            comment_lines.insert(0, lines[back].strip().lstrip("/").strip())
            back -= 1
        result[match.group("instance")] = {
            "struct": match.group("type"),
            "values": values,
            "line": start_line,
            "comment": " ".join(comment_lines)[:400],
        }
    return result


def build_document() -> dict[str, Any]:
    structs = struct_members()
    facts = instances(structs)

    entries: list[dict[str, Any]] = []
    for instance in sorted(facts):
        spec = facts[instance]
        block_ambiguous = False  # 见 AMBIGUITY_REGISTRY 的说明：不做注释启发式
        struct_clause = spec["values"].get("clause")
        if not isinstance(struct_clause, str):
            struct_clause = None
        for member in structs.get(spec["struct"], []):
            comment = member["comment"] or ""
            entries.append(
                {
                    "id": f"{instance}.{member['name']}",
                    "instance": instance,
                    "struct": spec["struct"],
                    "value": spec["values"].get(member["name"], member["default"]),
                    "clause": (struct_clause or member["clause"]),
                    "cpp_line": spec["line"],
                    "ambiguous": f"{instance}.{member['name']}" in AMBIGUITY_REGISTRY,
                    "ambiguity_reason": AMBIGUITY_REGISTRY.get(
                        f"{instance}.{member['name']}"
                    ),
                }
            )

    for index, line in enumerate(RULES_HPP.read_text(encoding="utf-8").splitlines(), start=1):
        free = FREE_CONST_PATTERN.match(line)
        if free:
            entries.append(
                {
                    "id": free.group("name"),
                    "instance": "-",
                    "struct": "-",
                    "value": parse_scalar(
                        free.group("value") if free.group("value") is not None
                        else free.group("braced")
                    ),
                    "clause": None,
                    "cpp_line": index,
                    "ambiguous": free.group("name") in AMBIGUITY_REGISTRY,
                    "ambiguity_reason": AMBIGUITY_REGISTRY.get(free.group("name")),
                }
            )

    known_ids = {entry["id"] for entry in entries}
    unknown = sorted(set(AMBIGUITY_REGISTRY) - known_ids)
    if unknown:
        print(
            "歧义登记表里的 id 在 rules.hpp/rules.cpp 里找不到（常量改名了？）："
            + ", ".join(unknown),
            file=sys.stderr,
        )

    return {
        "meta": {
            "rulebook": "V3",
            "revision_date": "2026-11-05",
            "source_of_truth": "nvwa_common/nvwa_facts/include/nvwa_facts/rules.hpp",
            "generator": "field/generators/gen_rules.py",
            "generated": True,
            "note": "自动生成的镜像，禁止手改；改规则请改 rules.hpp/rules.cpp 后重新 --emit。",
            "entry_count": len(entries),
        },
        "constants": entries,
    }


def render(document: dict[str, Any]) -> str:
    header = (
        "# 本文件由 field/generators/gen_rules.py 自动生成，禁止手改。\n"
        "# 编译期来源：nvwa_common/nvwa_facts/{include/nvwa_facts/rules.hpp,src/rules.cpp}\n"
        "# 校验：python3 field/generators/gen_rules.py --check\n"
    )
    return header + yaml.safe_dump(document, allow_unicode=True, sort_keys=False, width=100)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--emit", action="store_true")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()

    document = build_document()
    generated = render(document)

    if args.emit:
        RULES_YAML.parent.mkdir(parents=True, exist_ok=True)
        RULES_YAML.write_text(generated, encoding="utf-8")
        print(f"已生成 {RULES_YAML.relative_to(REPO)}：{document['meta']['entry_count']} 条常量")
        return 0

    if args.check:
        if not RULES_YAML.is_file():
            print("rules_v3.yaml 不存在，先跑 --emit", file=sys.stderr)
            return 2
        committed = RULES_YAML.read_text(encoding="utf-8")
        if committed == generated:
            print(f"规则常量一致（{document['meta']['entry_count']} 条）")
            return 0
        committed_doc = yaml.safe_load(committed) or {}
        live = {entry["id"]: entry["value"] for entry in document["constants"]}
        old = {entry["id"]: entry["value"] for entry in committed_doc.get("constants", [])}
        print("规则常量与 rules_v3.yaml 不一致（改规则必须重新 --emit）", file=sys.stderr)
        for label, items in (
            ("新增", sorted(set(live) - set(old))),
            ("删除", sorted(set(old) - set(live))),
            ("改值", sorted(k for k in set(live) & set(old) if live[k] != old[k])),
        ):
            if items:
                print(f"  {label}：" + ", ".join(items), file=sys.stderr)
        return 1

    parser.print_help()
    return 0


if __name__ == "__main__":
    sys.exit(main())
