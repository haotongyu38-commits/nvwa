# 规则常量的单一来源（以及为什么不是"从 YAML 生成 C++"）

## 结论

| 角色 | 文件 | 说话份量 |
| --- | --- | --- |
| 编译期唯一来源 | `nvwa_common/nvwa_facts/include/nvwa_facts/rules.hpp` + `src/rules.cpp` | C++ 只用它 |
| 机器可读镜像 | `field/official_reference/rules_v3.yaml`（自动生成） | 审计/脚本/跨语言引用 |
| 漂移检测 | `python3 field/generators/gen_rules.py --check` | 二者不一致即失败 |

## 为什么不反过来（yaml → hpp）

R7 的 `rules.hpp` 不是"一堆数字"，它带着：

1. **条号注释**（`术语 10` / `3.5.1` / `8.1.6a` …），每改一个数都要能对回规则原文；
2. **派生几何**（`TowerSpec::center_z()`、`FieldSpec::central_base_rim_z_m()` 等），
   这些是"由规则推出的量"，用 YAML 表达要写代码，等于把 C++ 逻辑塞进配置；
3. **13 个快照测试**（`test_rules_v3_snapshot.cpp`）已经把它钉死，任何回退都会红。

把这份头文件改成"由 YAML 生成"，等于重写一个已经被验证过的规则层 —— 工作书的要求是
**重构而不是重写**。所以这里选择"镜像 + 漂移检测"，两个目标都达成：

- 想改规则 → 改 `rules.hpp`/`rules.cpp`（带条号）→ 跑 `--emit` 更新镜像 → 提交两者；
- 忘了更新镜像 → `tests/rules/test_rules_single_source.py` 直接红。

## 歧义怎么处理

塔顶重量：正文术语 12 写 220 g±20%，附录 1 写 200 g±20%，**两处冲突**。
镜像里该条目标 `ambiguous: true` 并写清 `ambiguity_reason`。
配套测试还有一条反向断言：塔基/中段（600 g±20%，无歧义）**不许**被顺手标红 ——
否则"歧义"这个标记就失去判别力。

## 生成器生成什么

- 从 `rules.cpp` 的聚合初始化里按 **struct 成员顺序**取真实值（不是猜名字）；
- 从 `rules.hpp` 的成员默认值取未被覆盖的项；
- 每条带 `clause`（条号）、`cpp_line`（源码行）、`ambiguous`/`ambiguity_reason`。
