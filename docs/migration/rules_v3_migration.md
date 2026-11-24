# V3 比赛规则常量迁移清单（R7 `rules.hpp` / R8 `field_v3.yaml` → 新工程 `nvwa`）

> **摘要**：本文件是只读审计产物，逐条把 V3 规则常量钉到 `V3.pdf` 原文页/行，并核对 R7
> `meic_vision_common/rules.hpp` 现有值。共登记 **75 条常量**（C01–C75），其中 R7 侧**缺失 14 处（涉及 17 条常量）**；
> 确认 **11 项歧义**（最关键是**塔顶重量正文 220g±20% vs 附录 200g±20%**，`AMBIGUOUS`，澄清前**不得**用作品类判据）。
> 本次审计**未修改** R7/R8 任何文件；新工程侧只写了本 md 与 `interface_migration.md`。

---

## 0. 证据头

### 0.1 被审仓库与版本

| 项 | 值 | 采集方式 |
|---|---|---|
| R7 路径 | `/data/workspace/nvwa_vision`（`git rev-parse --show-toplevel` 确认） | `git rev-parse --show-toplevel` |
| R7 HEAD | `7b176a05ff46d915628787916b7c2a8ff8da147c` | `git rev-parse HEAD` |
| R7 HEAD 提交 | `2026-11-22 16:23:29 +0800`，`perf(bench): 扫描节拍不再被请求有效期拖回 idle（1.9 -> 7.2 Hz）` | `git log -1` |
| R7 分支 | `integration/w1` | `git rev-parse --abbrev-ref HEAD` |
| R7 未提交数 | **196**（195 `??` 未跟踪 + 1 ` D` 删除：`nvwa_meic_Codex_视觉整改任务书.md`） | `git status --porcelain \| wc -l` |
| R8 路径 | `/data/workspace/nvwa_update/r8`；**git 顶层实际是 `/data/workspace/nvwa_update`**，`r8/` 是其子目录 | `git rev-parse --show-toplevel` |
| R8 HEAD | `716dd040354c08a015f662d145b7059a557ed2c8` | `git rev-parse HEAD` |
| R8 HEAD 提交 | `2026-11-22 20:08:38 +0800`，`R8 定案：不用 AprilTag，参考系靠 TABLE_EDGE / MAP / JIG，定不出来就 UNKNOWN` | `git log -1` |
| R8 分支 | `main` | `git rev-parse --abbrev-ref HEAD` |
| R8 未提交数 | **8**（全部 `??`：`.yolo11n-pose.pt.*.part`、`r8/datasets/my_train.py`、`r8/datasets/tower_pose_68k/`、`r8/datasets/tower_pose_smoke/`、`r8/env_overlay/`、`r8/runs/`、`r8/scripts/`、`yolo11n-pose.pt`） | `git status --porcelain` |
| 审计时间 | `2026-11-23T18:37:39+08:00`（`date -Iseconds`） | — |
| 新工程路径 | `/data/workspace/nvwa`；分支 `main`，**尚无任何提交**（`git rev-parse HEAD` 报「未知的版本或路径」），未跟踪 4 项 | `git status --porcelain` |

> 上述 196 / 8 项未提交改动**均为审计开始前既存**，本次审计全程只读，未产生任何工作区变化。

### 0.2 V3 规则原文来源（存在性已核实）

| 项 | 值 | 证据 |
|---|---|---|
| V3 原文 | `/data/workspace/V3.pdf` **在本机** | `ls -la` → 1 631 812 B，`11月16 19:35`；`file` → `PDF document, version 1.7, 33 pages` |
| V3 md5 | `637406219f043190501e624ae0ebffae` | `md5sum` |
| V3 元数据 | Author `JW GONG`，Producer `Microsoft® Word 2021`，CreationDate `2026-11-02 14:20:19 CST` | `pdfinfo` |
| V2 对照件 | `/data/workspace/jingsai_V2.txt` **在本机** | 49 064 B，805 行，`Unicode text, UTF-8`；md5 `383975e1cb08736c99cc3c9bf1ef1f60` |
| V2 PDF | `/data/workspace/jingsai_V2.pdf` 也在（13 708 122 B） | `ls -la` |
| V3 提取命令 | `pdftotext -layout /data/workspace/V3.pdf /tmp/v3audit/v3_layout.txt`（1110 行） | 本地执行 |
| 判定 | **V3 正文已取得，不标 `BLOCKED_RULE_PDF`** | — |

**引用格式约定（贯穿全文）**

- `V3.pdf p.NN`＝PDF 物理页码（33 页文档，`pdftotext -f N -l N` 可直接复现该页）。
- `layout:NNN`＝上述 `pdftotext -layout` 输出的行号（可复现）。
- 两项同时给出，任何读者都能在 PDF 与本机文本间交叉核对。
- R7 代码引用为 `文件:行`，R8 引用为 `文件:行`，均为真实行号。

**置信度口径（三级，全文统一）**

| 标记 | 含义 |
|---|---|
| `HIGH` | `V3.pdf` 正文逐字可核，且已给页/行 |
| `MED` | 由 V3 正文数值几何推导，或仅二手文档写明而正文无数值 |
| `NOT_VERIFIED` | 正文找不到依据（附录图为图像无法文本化 / 只有二手文档 / 数值无条号），已写明缺什么 |

> **本次审计的能力限制（必须声明）**：本会话模型不支持图像输入，`read_image` 报
> `model "deepseek-v4-flash" does not declare image input`。因此**附录 3「比赛场地尺寸」
> （`V3.pdf` p.33，整页为尺寸图，`pdftotext` 只提取到标题）无法由我逐线读数**。凡依赖该图的
> 数值一律标 `NOT_VERIFIED`，并说明需要「人工/具视觉能力者读图 或 现场实测」补齐。

---

## 1. V3 常量全表

说明：
- 「V3 值」列保留原文单位写法；「单位」列给规范化单位。
- 「原文摘录」为 `pdftotext -layout` 的逐字输出（含全角 `～`、`×`、`±`），未做改写。
- 「R7 现状」列中 `未编码` 表示 `rules.hpp` / `rules.cpp` 里没有对应字段（详见 §3 缺失清单）。

### 1.1 参赛用品：塔基 / 中段 / 塔顶

| ID | 常量名 | V3 值 | 单位 | 条号/术语号 | 原文摘录 | 证据来源(文件:行) | 置信度 |
|---|---|---|---|---|---|---|---|
| C01 | 方块边长（塔基） | 350 × 350 × 350 | mm | 术语 10 | 「用作塔基的 350 mm × 350 mm × 350 mm 瓦楞纸盒，表 / 面有哑光背胶贴纸，重 600g±20%。」 | `V3.pdf p.12` / `layout:417-418`；R7 `src/common/meic_vision_common/src/rules.cpp:66` | `HIGH` |
| C02 | 方块边长（中段） | 350（「与塔基完全相同」） | mm | 术语 11 | 「与塔基完全相同的瓦楞纸盒。把这个纸盒堆叠在建塔处 / 内的塔基上面，它就是中段。」 | `V3.pdf p.13` / `layout:426-427`；R7 `rules.cpp:68` | `HIGH` |
| C03 | 塔顶边长 | 200 × 200 × 200 | mm | 术语 12 | 「放在中段上方的 200 mm × 200 mm × 200 mm 瓦楞纸 / 盒」 | `V3.pdf p.13` / `layout:428-429`；R7 `rules.cpp:70` | `HIGH` |
| C04 | 塔顶相对中段单边退让 `cap_inset` | 75（= (350−200)/2） | mm | **无条号** | **V3 正文无「塔顶居中/退让」任何表述**；正文只给两个外廓尺寸与 3.5.2 的堆叠顺序 | 仅二手：`/data/workspace/nvwa_update/r8/datasets/tower_pose_68k/metadata/config_snapshot/field_v3.yaml:16-17`「塔顶相对 350 中段四边各退 75 mm」；R7 `rules.hpp` **未编码** | `NOT_VERIFIED` |
| C05 | 塔顶重量（正文口径） | 220±20% → 176–264 | g | 术语 12 | 「盒，重 220g±20%。4 个侧面半红半蓝，顶面和底面一红 / 一蓝，形成半红半蓝的立方体。」 | `V3.pdf p.13` / `layout:429-430`；R7 `rules.cpp:70`（`{{176.0, 264.0}}`） | `HIGH`（但与 C06 冲突 → A01） |
| C06 | 塔顶重量（附录口径） | 200±20% → 160–240 | g | **附录 1**（非术语条） | 「重约 200 g±20%」（附录 1 比赛用品表「塔顶」行） | `V3.pdf p.31` / `layout:1046` | `HIGH`（原文确实如此） |
| C07 | 塔基重量 | 600±20% → 480–720 | g | 术语 10 | 「面有哑光背胶贴纸，重 600g±20%。」 | `V3.pdf p.12` / `layout:418`；R7 `rules.cpp:66`（`{{480.0, 720.0}}`） | `HIGH` |
| C08 | 中段重量 | 600±20% → 480–720 | g | 术语 11（引用术语 10「完全相同」） | 「与塔基完全相同的瓦楞纸盒。」 | `V3.pdf p.13` / `layout:426`；R7 `rules.cpp:68` | `HIGH` |
| C09 | 塔基数量 | 红、蓝**各** 20 | 个/色 | 术语 10 + §1.2 | 「红、蓝两种颜色的 / 塔基各 20 个，分别由两队使用。」；§1.2「红、蓝各有 20 个塔基/中段」 | `V3.pdf p.12` /`layout:418-419`；`V3.pdf p.10` /`layout:366`；R7 `rules.cpp:66`（`count_total = 20`） | `HIGH`（数值）；计数口径见 A02 |
| C10 | 塔顶数量 | 12 | 个 | 术语 12 + 4.1.4 | 「比赛开始前，地面第一公共区中有 12 个塔顶。」；4.1.4「志愿者将 12 个塔顶放置在地面第一公共区中，每个塔顶的某一侧面向上。」 | `V3.pdf p.13` /`layout:430-431`；`V3.pdf p.18` /`layout:626`；R7 `rules.cpp:70`（`count_total = 12`） | `HIGH` |
| C11 | 塔顶面构成 | 4 侧面半红半蓝；顶面与底面一红一蓝（互为对面） | — | 术语 12 | 「4 个侧面半红半蓝，顶面和底面一红 / 一蓝，形成半红半蓝的立方体。」 | `V3.pdf p.13` /`layout:429-430`；R7 `rules.cpp:70`（`side_face_pattern="MIXED"`）、`rules.hpp:157-158` | `HIGH` |
| C12 | 开赛时塔顶朝向 | 「某一侧面向上」（不得是纯色顶面向上） | — | 4.1.4 | 「志愿者将 12 个塔顶放置在地面第一公共区中，每个塔顶的某 / 一侧面向上。」 | `V3.pdf p.18` /`layout:626-627`；R7 `rules.hpp:159`（`initial_face_up="MIXED"`） | `HIGH` |

### 1.2 五色石

| ID | 常量名 | V3 值 | 单位 | 条号/术语号 | 原文摘录 | 证据来源(文件:行) | 置信度 |
|---|---|---|---|---|---|---|---|
| C13 | 五色石直径（**范围**） | 207–213 | mm | 术语 13 | 「的神器。直径 207～213 mm，周径 650～670mm，重 / 260～280g。」 | `V3.pdf p.13` /`layout:435-436`；R7 `rules.hpp:74`（`{0.207, 0.213}`） | `HIGH` |
| C14 | 五色石直径（**名义值/中值**） | 210 | mm | 术语 13（**推导**，非原文数值） | 原文只给区间 207～213；210 为区间中点 | R7 `rules.hpp:73`（`STONE_DIAMETER_M = 0.210`）+ 注释 `rules.hpp:71-72`「单值取区间中位数……不能把中位数当成实测上界或下界」 | `MED` |
| C15 | 五色石周径 | 650–670 | mm | 术语 13 | 「周径 650～670mm」 | `V3.pdf p.13` /`layout:435`；R7 **未编码** | `HIGH`（原文）／R7 缺失 |
| C16 | 五色石重量 | 260–280 | g | 术语 13 | 「重 260～280g。可采用 V300W 排球」 | `V3.pdf p.13` /`layout:435-436`；R7 `rules.hpp:75`（`{260.0, 280.0}`） | `HIGH` |
| C17 | 五色石实物型号 | V300W 排球（非 4 号足球） | — | 术语 13 | 「可采用 V300W 排球，购买链接：」 | `V3.pdf p.13` /`layout:436`；V2 为「4 号足球」（见 A-结语：V2 差异） | `HIGH` |

### 1.3 场地与固定设施

| ID | 常量名 | V3 值 | 单位 | 条号/术语号 | 原文摘录 | 证据来源(文件:行) | 置信度 |
|---|---|---|---|---|---|---|---|
| C18 | 场地边长 | 11000 × 11000 | mm | 术语 1 | 「机器人运行的地方，尺寸为 11000 mm × 11000 mm。」 | `V3.pdf p.11` /`layout:378`；R7 `rules.hpp:95`（`field_m = 11.0`） | `HIGH` |
| C19 | L1 高度（高出地面） | 600 | mm | 术语 14 + §1.1 | 「一个架高的平台，高出地面区 600 mm」；§1.1「L1 高出地面 600mm」 | `V3.pdf p.13` /`layout:438`；`V3.pdf p.10` /`layout:335`；R7 `rules.hpp:97`（`l1_height_m = 0.600`） | `HIGH` |
| C20 | L1 区尺寸 | 6000 × 6000（**含**四周围栏） | mm | 术语 14 | 「尺寸为 6000 / mm × 6000 mm（含四周的围栏，围栏厚 50mm，内高 / 50mm）。」 | `V3.pdf p.13` /`layout:438-440`；R7 `rules.hpp:96`（`l1_size_m = 6.0`） | `HIGH` |
| C21 | **L1 围栏**厚度 | 50 | mm | 术语 14 | 「围栏厚 50mm」 | `V3.pdf p.13` /`layout:439`；R7 `rules.hpp:98`（`l1_fence_m = 0.050`） | `HIGH` |
| C22 | **L1 围栏**内高 | 50 | mm | 术语 14 | 「内高 / 50mm」 | `V3.pdf p.13` /`layout:439-440`；R7 `rules.hpp:119`（`l1_fence_height_m = 0.050`） | `HIGH`（R7 注释条号错，见 §3 行 R-42） |
| C23 | L1 公共区尺寸 | 每块 1000 × 750，共 2 块 | mm | 术语 14 | 「但也有 / 两块 1000 mm × 750 mm 的区域是两队共用的。」 | `V3.pdf p.13` /`layout:440-441`；R7 **未编码** | `HIGH` |
| C24 | L2 高度（高于 L1） | 300 | mm | 术语 16 + §1.1 | 「高于 L1 区 300 mm」；§1.1「L2 高出 L1 300mm」 | `V3.pdf p.13` /`layout:446`；`V3.pdf p.10` /`layout:337`；R7 **未单列**（隐含于 C25） | `HIGH` |
| C25 | L2 高度（**高于地面**，代码采用口径） | 900 | mm | 术语 16 | 「高于地面 / 区 900 mm」 | `V3.pdf p.13` /`layout:446-447`；R7 `rules.hpp:100`（`l2_height_m = 0.900`，注释 `rules.hpp:123-124` 用作 `l2_build_floor_z_m`） | `HIGH` |
| C26 | L2 区尺寸 | 3000 × 3000 | mm | 术语 16 | 「尺寸为 3000 mm × 3000 mm。」 | `V3.pdf p.13` /`layout:447`；R7 `rules.hpp:99`（`l2_size_m = 3.0`） | `HIGH` |
| C27 | L2 围栏 | **没有任何围栏**；L2 中央也没有隔板 | — | 术语 16 + §1.1 | 「L2 没有任何围栏。」；§1.1「四周没有围栏，L2 中央也没有隔板」 | `V3.pdf p.13` /`layout:449`；`V3.pdf p.10` /`layout:337` | `HIGH`（R7 无常量，属语义缺失，不构成缺陷） |
| C28 | **L1 与 L2 之间无阶梯** | 无阶梯（BR 可从 L1 任何位置登上 L2） | — | 术语 16 + 修订表 V3 行 | 「L1 与 L2 之 / 间没有阶梯。机器人 BR 可从 L1 的任何位置登上 L2。」；修订表「2.16 撤销了 L1 与 L2 之间的阶梯」「图 1 去掉 L1 与 L2 之间的阶梯」 | `V3.pdf p.13` /`layout:447-448`；`V3.pdf p.6` /`layout:219`、`layout:209`；R7 **无显式布尔常量**（仅 `stair_count=3` 描述地面→L1，易误读） | `HIGH` |
| C29 | 坡道 | 长 3500、宽 1000、高 600 | mm | 术语 15 | 「坡道长 3500 mm、宽 1000mm、高 600 / mm。」 | `V3.pdf p.13` /`layout:443-444`；R7 `rules.hpp:101-103` | `HIGH` |
| C30 | 阶梯（地面→L1） | 三级，每级长 300、宽 1000、高 150 | mm | 术语 15 | 「三级阶梯每级长 300 mm、宽 1000 mm、高 150 / mm。」 | `V3.pdf p.13` /`layout:444-445`；R7 `rules.hpp:104-106`（`stair_count=3`） | `HIGH` |
| C31 | 传递区 | 1000 × 1000（水平区域） | mm | 术语 18 | 「L1 区边界处坡道与阶梯之间 1000 mm × 1000 mm 的水 / 平区域是传递区。」 | `V3.pdf p.14` /`layout:458-459`；R7 `rules.hpp:107` | `HIGH` |
| C32 | 建塔处尺寸 | 500 × 500 | mm | 术语 19 | 「尺寸为 500 mm×500 mm，建筑机器人必须在此处建 / 塔。」 | `V3.pdf p.14` /`layout:460-462`；R7 `rules.hpp:108`（`build_zone_edge_m = 0.500`） | `HIGH` |
| C33 | 建塔处数量 **L2** | 4 | 个 | 术语 16 | 「两队开放，共有 4 个建塔处。」 | `V3.pdf p.13` /`layout:450`；R7 **未编码** | `HIGH` |
| C34 | 建塔处数量 **L1** | 6（正文只给「公共 2」，其余 4 不在正文） | 个 | 术语 19（仅公共数） | 「L1（专属和公共）和 L2（全公共）中的绿色正方形」；「L1 公共建塔处位于 L1 区中的两个公共区中。」→ 正文可核 = **公共 2 个** | `V3.pdf p.14` /`layout:460-462`；「6」只见于 `V3.pdf p.33` 附录 3（**整页尺寸图，无文本**）+ 二手 `field_v3.yaml:44`（`L1_count: 6`） | `NOT_VERIFIED` |
| C35 | 建塔处数量 **合计** | 10（=6+4） | 个 | 无条号 | V3 正文无「合计 10」表述 | 仅二手：`field_v3.yaml:46`（`total: 10`，同文件 `:42` 称依据「附录3」） | `NOT_VERIFIED` |
| C36 | 中央基座高度 | 800（**含托座**） | mm | 术语 20 | 「高 800mm（含托座），直径 270 mm，顶 / 部有凹形圆柱托座」 | `V3.pdf p.14` /`layout:463-466`；R7 `rules.hpp:109` | `HIGH` |
| C37 | 中央基座直径 | 270 | mm | 术语 20 | 「直径 270 mm」 | `V3.pdf p.14` /`layout:465`；R7 `rules.hpp:110` | `HIGH` |
| C38 | **中央基座托座**内径 | 180 | mm | 术语 20 | 「部有凹形圆柱托座（直径 180mm，深度不小于 60 mm）」 | `V3.pdf p.14` /`layout:466`；R7 `rules.hpp:111` | `HIGH` |
| C39 | **中央基座托座**深度 | **不小于** 60（下界，无上限） | mm | 术语 20 | 「深度不小于 60 mm」 | `V3.pdf p.14` /`layout:466`；R7 `rules.hpp:112-113`（`= 0.060`，注释已注明「这是**下界**，不是典型值」） | `HIGH`（下界）；编码见 A06 |
| C40 | 五色石基座高度 | 500（含托座） | mm | 术语 7 | 「立于地面第二公共区中央的高 500 mm（含托座）、直径 / 270 mm 圆柱形基座」 | `V3.pdf p.12` /`layout:404-405`；R7 `rules.hpp:114`（`stone_base_height_m = 0.500`） | `HIGH` |
| C41 | 五色石基座直径 | 270 | mm | 术语 7 | 「直径 / 270 mm 圆柱形基座」 | `V3.pdf p.12` /`layout:404-405`；R7 **未编码**（`stone_base_*` 只有高度与孔深） | `HIGH`（原文）／R7 缺失 |
| C42 | 五色石基座 PVC 内径 | 约 240 | mm | 术语 7 | 「用 PVC 管制成（内径约 240mm。」 | `V3.pdf p.12` /`layout:405-406`；R7 **未编码** | `HIGH`（原文，但带「约」字） |
| C43 | **五色石基座托座**内径 | 180 | mm | 术语 7 | 「放置于基座顶部的直径 180 / mm、深度不小于 60 mm 的凹形圆柱托座（包含在 500 / mm 高度内，托座顶面外径 270 mm）」 | `V3.pdf p.12` /`layout:407-409`；R7 **未编码**（仅 `stone_base_hole_depth_m`） | `HIGH`（原文）／R7 缺失 |
| C44 | **五色石基座托座**深度 | 不小于 60 | mm | 术语 7 | 「深度不小于 60 mm」 | `V3.pdf p.12` /`layout:407-408`；R7 `rules.hpp:115`（`= 0.060`） | `HIGH`（下界）；编码见 A06 |
| C45 | **中央隔板**厚度 | 30 | mm | 术语 21 | 「木条。隔板厚 30mm，高 50mm。」 | `V3.pdf p.14` /`layout:471-472`；R7 `rules.hpp:117` | `HIGH` |
| C46 | **中央隔板**高度 | 50 | mm | 术语 21 | 「隔板厚 30mm，高 50mm。」 | `V3.pdf p.14` /`layout:472`；R7 `rules.hpp:118` | `HIGH` |
| C47 | 比赛场地围栏（第三种围栏） | 内高 80、厚 50（木质） | mm | §1.1（**术语 21 只命名不给尺寸**） | 「场地四周有内高 80mm、厚 / 50mm 的木质围栏」；术语 21「比赛场地围栏：环绕比赛场地外缘的护栏。」 | `V3.pdf p.9` /`layout:320-321`；`V3.pdf p.14` /`layout:468-473`；R7 **未编码** | `HIGH`（原文）／R7 缺失 |

### 1.4 建塔、保护法则与计分

| ID | 常量名 | V3 值 | 单位 | 条号/术语号 | 原文摘录 | 证据来源(文件:行) | 置信度 |
|---|---|---|---|---|---|---|---|
| C48 | 建塔顺序 | 塔基 → 中段 → 塔顶 | — | 3.5.2 | 「全塔必须按特定顺序组装：垂直堆叠塔基和中段，并在顶部放置一个塔顶。」 | `V3.pdf p.15` /`layout:531`；R7 `SCORING.no_score_if_order_wrong`（`rules.hpp:172`） | `HIGH` |
| C49 | 全塔判据（不合格线） | 塔上各件在地面的**垂直投影**均不得超出建塔处 | — | 3.5.1 + 8.1.2 | 「从严要求，可以理解为“塔上的塔基/中段/塔顶在地面的垂 / 直投影均不超出建塔处”。如有超出，这座塔被视为不合格。」 | `V3.pdf p.15` /`layout:525-528`；R7 `LayerAlignment.max_extent_m` 注释（`msg/LayerAlignment.msg:19`） | `HIGH` |
| C50 | **计分：L1** | 塔基 10 / 中段 20 / 塔顶 40 | 分 | 8.1.3 | 表：「塔基/塔底部 10 分 20 分」「中段/塔中部 20 分 40 分」「塔顶/塔上部 40 分 80 分」 | `V3.pdf p.24` /`layout:846-851`；R7 `rules.hpp:167`（`{10,20,40}`） | `HIGH` |
| C51 | **计分：L2** | 塔基 20 / 中段 40 / 塔顶 80 | 分 | 8.1.3 | 同上表右侧列 | `V3.pdf p.24` /`layout:846-851`；R7 `rules.hpp:168`（`{20,40,80}`） | `HIGH` |
| C52 | 计分：五色石放中央基座 | 250 | 分 | 8.1.5 | 「成功 / 放置五色石的参赛队获得 250 分。成功放置的判断标准：BR 与五色石脱离后，五色 / 石停留在中央基座上。」 | `V3.pdf p.25` /`layout:860-862`；R7 `rules.hpp:169`；附录 2 第 9 项同为 250（`layout:1080`） | `HIGH` |
| C53 | **五色石无搬运分** | 无（搬运分仅覆盖塔基/中段/塔顶） | — | 8.1.1 + 修订表 | 8.1.1「TR 成功搬运塔基/中段/塔顶，每个记 5 分。」（**枚举中不含五色石**）；修订表「8.1.1 修改文字，五色石没有搬运分」 | `V3.pdf p.24` /`layout:835-838`；`V3.pdf p.7` /`layout:265`；R7 **无反向常量**（`transfer_points=5`，`rules.hpp:170`） | `HIGH` |
| C54 | 搬运分（三种塔件） | 5 / 件 | 分 | 8.1.1 | 「TR 成功搬运塔基/中段/塔顶，每个记 5 分。」 | `V3.pdf p.24` /`layout:835`；R7 `rules.hpp:170` | `HIGH` |
| C55 | 塔顶得分归属 | 按**结束时刻顶面颜色**归同色队；侧面（半红半蓝）朝上则**两队均不得分** | — | 3.5.6 + 8.1.4 | 8.1.4「如果塔顶的侧面（半红半蓝）朝上。两队均不得分。」 | `V3.pdf p.24` /`layout:855-859`；`V3.pdf p.15` /`layout:546-548`；R7 `rules.hpp:171` | `HIGH` |
| C56 | 不予计分：仍与机器人接触 | 不计分 | — | 8.1.6a | 「a. 比赛结束时，任何仍与机器人接触的比赛用品。」 | `V3.pdf p.24` /`layout:863-864`；R7 `rules.hpp:173` | `HIGH` |
| C57 | 不予计分：顺序错 | 不计分（塔顶直接放塔基上不得分） | — | 8.1.6b | 「b. 未按要求的全塔顺序放置的任何塔基/中段/塔顶（必须严格遵循：塔基 → 中 段 → 塔顶的顺序）。」 | `V3.pdf p.24` /`layout:865-866`；R7 `rules.hpp:172` | `HIGH` |
| C58 | 不予计分：被撞出场地 | 不计分 | — | 8.1.6c | 「c. 被撞出比赛场地的塔基/中段/塔顶。」 | `V3.pdf p.24` /`layout:867`；R7 **未编码** | `HIGH`（原文）／R7 缺失 |
| C59 | 保护法则门槛 | 同时 ≥2 座全塔，其中 ≥1 座在 L1 公共建塔处或 L2 | 座 | 3.6.1 + 术语 23 | 3.6.1「某一参赛队至少要有同时耸立的两座全塔，且其中至少一座位于公共区（L1 的 / 公共区或 L2）的建塔处中，才能视为满足保护法则。」 | `V3.pdf p.15` /`layout:557-558`；`V3.pdf p.14` /`layout:477-479`；R7 `rules.hpp:145-146` | `HIGH` |
| C60 | 保护法则永久性 | 一旦满足即永久满足（对手改动塔也不失效） | — | 3.6.2 | 「一旦满足保护法则，即使该队的塔随后被对手修改，该法则也被视为永久满 / 足。」 | `V3.pdf p.16` /`layout:563-564`；R7 `rules.hpp:148` | `HIGH` |
| C61 | 塔顶翻转 | 允许；塔顶只能离开原塔翻转后**放回同一座塔** | — | 3.5.8 | 「允许参赛队翻转塔顶，以确保与本队同色的顶面朝上……塔顶只能从塔上被抬起后翻转，然后必须重新放置在同一个塔上」 | `V3.pdf p.15` /`layout:550-555`；R7 `rules.hpp:160-161` | `HIGH` |
| C62 | 翻转角 | 90° | ° | **无条号**（由术语 12 的立方体结构推导） | V3 未给角度数值 | R7 `rules.hpp:161`（`flip_axis_deg = 90.0`）；推导依据 `msg/FlipPlan.msg:7-11` | `MED` |

### 1.5 机器人限制、通信禁令与赛程

| ID | 常量名 | V3 值 | 单位 | 条号/术语号 | 原文摘录 | 证据来源(文件:行) | 置信度 |
|---|---|---|---|---|---|---|---|
| C63 | TR 携带上限 | 3 | 个 | 3.4.3 | 「机器人 TR 在启动后的任何时候最多只能携带 3 个塔基/中段/塔顶。」 | `V3.pdf p.15` /`layout:513`；R7 `rules.hpp:136` | `HIGH` |
| C64 | BR 携带上限 | 2（L1/L2 内）；地面区**不得携带任何** | 个 | 3.4.4 | 「机器人 BR 在 L1 和 L2 中最多只能携带 2 个塔基/中段/塔顶，但在地面区，不 / 得携带任何塔基/中段/塔顶。」 | `V3.pdf p.15` /`layout:514-515`；R7 `rules.hpp:135`；`rules.cpp:153`（`storage` 禁止区理由引 3.4.4） | `HIGH` |
| C65 | 携带五色石时禁止同携塔件 | 不得同携 | — | 3.4.6 + 3.6.8 | 3.4.6「携带五色石时不得同时携带其它比赛用品。」；3.6.8「携带五色石的机器人不得携带任何塔基/中段/塔顶。」 | `V3.pdf p.15` /`layout:521`；`V3.pdf p.17` /`layout:592-593`；R7 **无显式常量** | `HIGH`（原文）／R7 缺失 |
| C66 | 五色石人手数 | 每次只能拥有 1 颗 | 颗 | 3.6.8 | 「一支参赛队的 TR 或 / BR 每次只能拥有一颗五色石。」 | `V3.pdf p.17` /`layout:592-593`；R7 **未编码** | `HIGH`（原文）／R7 缺失 |
| C67 | **TR/BR 禁止通信**（V3 正文条号） | 严禁任何方式相互通信；BR 可自主用自带传感器观测 | — | **11.11**（正文）；11.9/11.10 为射频与信号质量条款 | 「11.11 严禁 TR 和 BR 在比赛期间以任何方式相互通信。为明确起见，／(a) BR 可使用其自带的传感器自主观测场地环境……(c) 比赛期间，除用于启动开关和远程暂停/恢复功能外，任何人或外部设备不得向 BR 发送信息。」 | `V3.pdf p.27` /`layout:933-937`；修订表 `V3.pdf p.5` /`layout:208`（**写的是 11.10**，见 A11）；R7 `CLAUSE` 表 **无 11.11 条目**（`src/common/meic_vision_common/src/rules.cpp:11-46`） | `HIGH`（原文）／R7 缺失 |
| C68 | 两台机器人总重 | ≤ 60 | kg | 11.8 | 「两台机器人（包括其各自的电池、控制器和电缆）的总重量不得超过 60kg。」 | `V3.pdf p.27` /`layout:927`；R7 `rules.hpp:139` | `HIGH` |
| C69 | TR 完全伸展尺寸 | ≤ 1400 × 1000 × 1200（宽×长×高） | mm | 11.6 | 「比赛中，当完全伸展时，TR 的尺寸不得超过 1400 mm×1000 mm×1200 mm（宽 / ×长×高）。」 | `V3.pdf p.27` /`layout:923-924`；R7 `rules.hpp:138`（仅编码高 1.200） | `HIGH` |
| C70 | BR 完全伸展尺寸 | ≤ 1400 × 1000 × 1200（宽×长×高） | mm | 11.7 | 「比赛中，当完全伸展时，BR 的尺寸不得超过 1400 mm×1000 mm×1200 mm」 | `V3.pdf p.27` /`layout:925-926`；R7 `rules.hpp:137`（仅编码高 1.200） | `HIGH` |
| C71 | 赛前尺寸 | ≤ 700 × 700 × 700 | mm | 11.5 | 「比赛开始前，TR 和 BR 的尺寸不得超出 700 mm × 700 mm × 700 mm（长×宽× / 高）的立方体空间。」 | `V3.pdf p.27` /`layout:921-922`；R7 **未编码** | `HIGH`（原文）／R7 缺失 |
| C72 | 比赛时长 | 180 | s | 3.1.2 / 4.2.2 | 3.1.2「比赛时长为 3 分钟。」；4.2.2「每场比赛时长为 3 分钟（180 秒）。」 | `V3.pdf p.14` /`layout:494`；R7 `rules.hpp:181` | `HIGH` |
| C73 | 设置时间 | 60 | s | 4.1.1 | 「比赛开始前，参赛队有 1 分钟时间在场上设置机器人并最终确定策略。」 | `V3.pdf p.18` /`layout:611`；R7 `rules.hpp:182` | `HIGH` |
| C74 | 结束释放余量 | 2.0 | s | **无条号** | V3 全文无限定「结束前 N 秒必须释放」的数值 | R7 `rules.hpp:183`（`end_release_margin_s = 2.0`）；被 `src/custom/mission/nuwa_mission_runner/src/clock.cpp:37` 使用 | `NOT_VERIFIED` |
| C75 | 修订版本标识 | V3；修订行 `3  5/11/2026` | — | 修订历史表 | 「3   5/11/2026   图 1 去掉 L1 与 L2 之间的阶梯」 | `V3.pdf p.6` /`layout:209`；R7 `rules.hpp:50-51`（`"V3"` / `"2026-11-05"`） | `HIGH` |

**合计 75 条**（C01–C75）。其中 R7 侧**无对应常量**的共 17 条：C04、C15、C23、C24、C28、C33、C34、C35、C41、C42、C43、C47、C58、C65、C66、C67、C71
（对应 §3 的 **14 行 `缺失`**，因一行可覆盖多条 C，例如 R-41 覆盖 C41/C42/C43）。

---

## 2. 已知歧义 / 待澄清

| ID | 歧义/冲突 | 双方证据 | 状态 | 澄清前的处置（硬约束） |
|---|---|---|---|---|
| **A01** | **塔顶重量：正文 220g±20% vs 附录 200g±20%** | 正文：`V3.pdf p.13` /`layout:429`「盒，重 220g±20%」；附录 1：`V3.pdf p.31` /`layout:1046`「重约 200 g±20%」 | **`AMBIGUOUS`** | **澄清前不得用重量做品类判据。** 两区间（176–264 g / 160–240 g）有 64 g 重叠区（176–240 g），重叠区内任何重量都无法区分来源；更要紧的是：**350 件下限 480 g 与塔顶任何口径上限（264 或 240）都无重叠**，「塔基下限 > 塔顶上限」这一条**两种口径下都成立**，可继续用；但「精确重量落在 X」不能作为品类/真伪判据。R7 已在 `rules.hpp` 注释（`:70-72`）与 `docs/audit/rules_v3_diff.md:82-83` 登记同一冲突，采用正文值 176–264 g |
| **A02** | 塔基/中段数量口径：「各 20 个」是**每色**还是**每队**，`count_total` 是**合计**还是**每队** | 术语 10「红、蓝两种颜色的塔基各 20 个，分别由两队使用」；§1.2「红、蓝各有 20 个塔基/中段」 | `AMBIGUOUS` | R7 `BlockSpec::count_total`（`rules.hpp:60`）语义是「总数」，但填 20 = 每队/每色值。**新工程禁止用该字段做「场上总件数」推算**（场上真实可用量由 4.1.3「数量由参赛队自定」决定，见 `V3.pdf p.18` /`layout:618-619`），字段须改名为 `count_per_team` |
| **A03** | 计分：正文 8.1.3 的 10/20/40、20/40/80 vs 附录 2 记分表的 15/25/40、25/45/80 | 8.1.3 `V3.pdf p.24` /`layout:848-851`；附录 2 `V3.pdf p.32` /`layout:1068-1078`；注 1 `layout:1082-1083`「本表中 4、5、7、8、10 项的分值与第 8 节略有区别，这是把建塔得分的塔基/中段的搬运分自动加上了」 | `AMBIGUOUS`（附录自带解释） | **程序判分只能采用 8.1.3 的基础分值**（10/20/40、20/40/80），搬运分（5/件）单独累加；**禁止直接把附录 2 的 15/25/40 当「塔基分值」写进常量**，否则会与 8.1.3 双计 |
| **A04** | 建塔处数量 L1=6 / 合计 10 无正文依据 | 正文只有 L2=4（`layout:450`）与 L1 公共=2 处公共区（`layout:462`）；「6」只见于附录 3 尺寸图（`V3.pdf p.33`，`pdftotext` 仅得标题「附录 3 比赛场地尺寸」，页面为图像）+ 二手 `field_v3.yaml:44` | `NOT_VERIFIED` | 新工程若要写 `l1_build_site_count: 6`，必须标注 `evidence: SECONDARY(附录3 图)` 且附**读图截图/现场实测**为证；在补齐前该值只可作为「拓扑预注册数量」，**不得**作为「对手占位推断」的完备性前提 |
| **A05** | 塔顶**居中**（`cap_inset=75`）无正文依据 | V3 只给 C01/C03 两个外廓与 3.5.2 顺序；8.1.2c 只要求「塔顶在地面的正投影没有超出绿色地面的边界」（`layout:844-845`）——**未要求居中** | `AMBIGUOUS` | 合成数据/残差模型可用 75 mm 作为**先验分布中心**，但**不得**把「偏离 75 mm」判为不合格；合格判据只能用 3.5.1/8.1.2 的「投影不超出 500×500」 |
| **A06** | 「深度不小于 60 mm」是下界，被编码成定值 0.060 | 术语 20 `layout:466`、术语 7 `layout:407-408`；R7 `rules.hpp:113`/`:115` 均为 `= 0.060` | `AMBIGUOUS`（范围语义） | 常量须改成 `min_depth_m`（下界）+ 显式 `max_depth_m = UNKNOWN`；任何「球落座深度」判定不得用 60 mm 作等值比较，只能用 `depth >= 60 mm` 作**必要条件** |
| **A07** | V3 正文的「详见 2.N」交叉引用**仍是 V2 编号** | §1.1 `layout:347-350`：「第一公共区（详见 2.7）」「五色石基座（详见 2.8）」「中央基座（详见 2.20）」「托座（详见 2.8、2.20）」；§1.2 `layout:366-367`：「塔基/中段（详见 2.11 和 2.12）」「12 个塔顶（详见 2.13）」。而 V3 术语表实际为：6=地面公共区、7=五色石基座、10=塔基、11=中段、12=塔顶、13=五色石（`layout:398-436`） | `AMBIGUOUS`（条文缺陷） | **禁止**把正文「详见 2.N」直接当作 V3 术语号。V3 术语号只能取术语表左列（`layout:378-480`）。此条也是「约 60 处注释仍引用 V2 术语号」的根源之一（R7 已登记 `docs/audit/rules_v3_diff.md:84-85`） |
| **A08** | 塔顶翻转角 90° 无条号 | 3.5.8 只规定「允许翻转、须放回同一塔」；术语 12 只给「4 侧面半红半蓝，顶底一红一蓝」 | `MED`（几何必然） | 90° 可作**几何常量**写入，但须标 `DERIVED_FROM_GEOMETRY`（依据 C11 的立方体面结构），不得标成「规则条号」 |
| **A09** | L1 公共区（1000×750，2 块）无 R7 常量 | 术语 14 `layout:440-441`；R7 `FieldSpec` 无对应字段（`rules.hpp:94-128`） | 缺失 | 新工程 `rules_v3.yaml` 须补 `l1_public_zone_m: {1.000, 0.750}`、`l1_public_zone_count: 2` |
| **A10** | 比赛用品颜色不能按 RGB 硬编码 | 术语 10/12 两处均注「颜色与附录 1 的规定稍有差别」（`layout:424-425`、`layout:432-433`）；附录 1 给 sRGB（`layout:1036-1048`） | `AMBIGUOUS` | 颜色判据必须有**现场标定/自适应阈值**通路；`rules_v3.yaml` 里的 RGB 只能作**渲染/合成数据**用途，禁止直接当检测阈值（R8 `field_v3.yaml:21-40` 的用法即为渲染用途，可接受） |
| **A11** | 「禁止通信」的条号：修订表写 11.10，正文是 11.11 | 修订表 `layout:208`「11.10 明确禁止两机器人之间的任何通信」（该行属 V2→V3 的 2 号修订，编号沿用 V2 语境）；正文 `layout:933`「11.11 严禁 TR 和 BR 在比赛期间以任何方式相互通信」；正文 11.10 实为「组委会不控制或保证……信号质量」（`layout:932`） | `AMBIGUOUS`（条号） | 引用该禁令**必须写 11.11**；`rules_v3.yaml` 中该条 `clause: "11.11"`，并在 `notes` 里注明修订表编号不一致 |

---

## 3. 旧代码与 V3 的一致性核对

核对对象：`/data/workspace/nvwa_vision/src/common/meic_vision_common/include/meic_vision_common/rules.hpp`（195 行）
与 `.../src/rules.cpp`（158 行）。判定口径：`OK`＝与 V3 正文一致；`需改`＝有值但语义/命名/条号有缺陷；
`缺失`＝V3 有该项而 R7 无对应常量。

### 3.1 道具与五色石

| 行 | R7 位置 | 现值 | V3 应为值 | 判定 | 说明 |
|---|---|---|---|---|---|
| R-01 | `rules.cpp:66` `FOUNDATION.edge_m` | `{0.350,0.350,0.350}` | 350³ mm | `OK` | 术语 10 |
| R-02 | `rules.cpp:66` `FOUNDATION.mass_g` | `{480.0,720.0}` | 600±20% → 480–720 | `OK` | 术语 10 |
| R-03 | `rules.cpp:66` `FOUNDATION.count_total` | `20` | 「红、蓝各 20」 | `需改` | 字段名 `count_total` 与「每队 20」语义不符（A02） |
| R-04 | `rules.cpp:66` `FOUNDATION.side_face_pattern` | `"PURE"` | 单色（哑光背胶贴纸） | `OK` | 术语 10 + 附录 1 |
| R-05 | `rules.cpp:68` `MIDDLE.edge_m` / `mass_g` | 同塔基 | 术语 11「完全相同」 | `OK` | — |
| R-06 | `rules.cpp:68` `MIDDLE.count_total` | `20` | 同 R-03 | `需改` | 同 A02 |
| R-07 | `rules.cpp:70` `TOP.edge_m` | `{0.200,0.200,0.200}` | 200³ mm | `OK` | 术语 12 |
| R-08 | `rules.cpp:70` `TOP.mass_g` | `{176.0,264.0}` | 正文 220±20% → 176–264 | `需改`（标 `AMBIGUOUS`） | 数值符合正文，但**必须随常量一起输出 `AMBIGUOUS` 标记**；当前仅注释提及（`rules.cpp:57-62`），程序不可读，无法阻止下游把它当判据 |
| R-09 | `rules.cpp:70` `TOP.count_total` | `12` | 12 | `OK` | 术语 12 + 4.1.4 |
| R-10 | `rules.cpp:70` `TOP.side_face_pattern` | `"MIXED"` | 4 侧半红半蓝 + 顶底一红一蓝 | `OK` | 术语 12 |
| R-11 | `rules.hpp:73` `STONE_DIAMETER_M` | `0.210` | 名义 210（区间中点） | `OK` | 推导值，`MED` |
| R-12 | `rules.hpp:74` `STONE_DIAMETER_RANGE_M` | `{0.207,0.213}` | 207–213 mm | `OK` | 术语 13 |
| R-13 | `rules.hpp:75` `STONE_MASS_G` | `{260.0,280.0}` | 260–280 g | `OK` | 术语 13 |
| R-14 | — | **无** | 周径 650–670 mm | `缺失` | C15 |
| R-15 | — | **无** | 五色石「每次只能拥有 1 颗」（3.6.8）、「不得同携塔件」（3.4.6） | `缺失` | C65/C66 |
| R-16 | — | **无** | 五色石**无搬运分**（8.1.1 反向条款） | `缺失` | C53；`transfer_points=5` 无作用域说明，容易被误用成「任何件都 5 分」 |

### 3.2 全塔与塔顶朝向

| 行 | R7 位置 | 现值 | V3 应为值 | 判定 | 说明 |
|---|---|---|---|---|---|
| R-17 | `rules.hpp:81-82` `TOWER.layer_heights_m`/`layer_edges_m` | `{0.350,0.350,0.200}` | 350/350/200 | `OK` | 术语 10/11/12/22 |
| R-18 | `rules.hpp:157-159` `TOP_ORIENTATION` | `sides_mixed=true, opposite_faces_pure=true, initial_face_up="MIXED"` | 术语 12 + 4.1.4 | `OK` | — |
| R-19 | `rules.hpp:161` `flip_axis_deg` | `90.0` | 无条号，几何推导 | `需改` | 须标 `DERIVED_FROM_GEOMETRY`（A08），不得视作条文值 |
| R-20 | — | **无** | `cap_inset = 75 mm`（若采用居中先验） | `缺失`（且 `NOT_VERIFIED`） | C04 / A05 |

### 3.3 场地与固定设施

| 行 | R7 位置 | 现值 | V3 应为值 | 判定 | 说明 |
|---|---|---|---|---|---|
| R-21 | `rules.hpp:95` `field_m` | `11.0` | 11000 mm | `OK` | 术语 1 |
| R-22 | `rules.hpp:96` `l1_size_m` | `6.0` | 6000 mm（含围栏） | `OK` | 术语 14 |
| R-23 | `rules.hpp:97` `l1_height_m` | `0.600` | 600 mm | `OK` | 术语 14 |
| R-24 | `rules.hpp:98` `l1_fence_m` | `0.050` | 围栏**厚** 50 mm | `需改` | 字段名未表明是「厚度」，与 `l1_fence_height_m` 成对但命名不对称；建议 `l1_fence_thickness_m` |
| R-25 | `rules.hpp:99` `l2_size_m` | `3.0` | 3000 mm | `OK` | 术语 16 |
| R-26 | `rules.hpp:100` `l2_height_m` | `0.900` | 高于地面 900 mm | `OK` | 口径已由 `l2_build_floor_z_m()`（`rules.cpp:99-102`）固定为「绝对高度」；建议改注释显式写「相对地面，= L1 600 + 300」 |
| R-27 | `rules.hpp:101-103` 坡道 | `3.5 / 1.0 / 0.6` | 3500/1000/600 | `OK` | 术语 15 |
| R-28 | `rules.hpp:104-106` 阶梯 | `0.300 / 0.150 / 3` | 三级 300/1000/150 | `OK` | 术语 15；**但缺「L1↔L2 无阶梯」语义常量**，`stair_count=3` 只描述地面→L1 |
| R-29 | — | **无** | `l1_l2_has_stairs = false` | `缺失` | C28 |
| R-30 | `rules.hpp:107` `transfer_zone_m` | `{1.0,1.0}` | 1000×1000 | `OK` | 术语 18 |
| R-31 | `rules.hpp:108` `build_zone_edge_m` | `0.500` | 500×500 | `OK` | 术语 19 |
| R-32 | — | **无** | 建塔处数量 L2=4 | `缺失` | C33 |
| R-33 | — | **无** | 建塔处数量 L1=6 / 合计 10 | `缺失`（`NOT_VERIFIED`） | C34/C35/A04 |
| R-34 | — | **无** | L1 公共区 1000×750 ×2 | `缺失` | C23/A09 |
| R-35 | `rules.hpp:109` `central_base_height_m` | `0.800` | 800 mm（含托座） | `OK` | 术语 20 |
| R-36 | `rules.hpp:110` `central_base_diameter_m` | `0.270` | 270 mm | `OK` | 术语 20 |
| R-37 | `rules.hpp:111` `central_base_hole_diameter_m` | `0.180` | 180 mm | `OK` | 术语 20 |
| R-38 | `rules.hpp:113` `central_base_hole_depth_m` | `0.060` | **≥**60 mm（下界） | `需改` | 编码为定值；注释已说明是下界（`rules.hpp:112`）但程序不可读（A06） |
| R-39 | `rules.hpp:114` `stone_base_height_m` | `0.500` | 500 mm | `OK` | 术语 7 |
| R-40 | `rules.hpp:115` `stone_base_hole_depth_m` | `0.060` | **≥**60 mm | `需改` | 同 R-38 |
| R-41 | — | **无** | 五色石基座直径 270 / 托座内径 180 / PVC 内径 ~240 | `缺失` | C41/C42/C43 |
| R-42 | `rules.hpp:117-118` 隔板 | `0.030` / `0.050` | 厚 30 / 高 50 | `OK` | 术语 21 |
| R-43 | `rules.hpp:119` `l1_fence_height_m` | `0.050` | 内高 50 mm（**术语 14**） | `需改`（条号） | 数值正确，但 `rules.hpp:116` 注释写「V3 术语 21：……L1 防护栏厚 50 mm、内高 50 mm」——**术语 21 只给三种围栏的命名，不给尺寸**；尺寸来源是术语 14（`layout:439-440`）。注释条号须改，否则赛后复盘会翻不到原文 |
| R-44 | — | **无** | 比赛场地围栏 内高 80 / 厚 50 | `缺失` | C47 |

### 3.4 机器人、保护法则、计分与赛程

| 行 | R7 位置 | 现值 | V3 应为值 | 判定 | 说明 |
|---|---|---|---|---|---|
| R-45 | `rules.hpp:135-136` | `br_max_items=2` / `tr_max_items=3` | 2 / 3 | `OK` | 3.4.3/3.4.4 |
| R-46 | `rules.hpp:137-138` | `br_max_height_m=1.200` / `tr_max_height_m=1.200` | 完全伸展高 ≤1200 | `OK`（仅高度） | 11.6/11.7 还给宽/长 1400/1000，R7 未编码（对视觉无必要，登记为 `缺失-非阻塞`） |
| R-47 | `rules.hpp:139` `two_robot_mass_kg` | `60.0` | ≤60 kg | `OK` | 11.8 |
| R-48 | — | **无** | 赛前 700×700×700 | `缺失-非阻塞` | C71 |
| R-49 | `rules.hpp:145-148` `PROTECTION` | `towers_required=2`, `public_required=1`, `strict_own_color=true`, `permanent_once_qualified=true` | 3.6.1/3.6.2/3.5.6 | `OK` | — |
| R-50 | `rules.hpp:167-168` | `{10,20,40}` / `{20,40,80}` | 8.1.3 | `OK` | 与附录 2 的差异见 A03 |
| R-51 | `rules.hpp:169` `stone_points` | `250` | 250 | `OK` | 8.1.5 |
| R-52 | `rules.hpp:170` `transfer_points` | `5` | 5/件（**仅塔基/中段/塔顶**） | `需改` | 缺作用域；须加 `transfer_points_applies_to = {FOUNDATION, MIDDLE, TOP}` 与 `STONE_TRANSFER_POINTS = 0`（C53） |
| R-53 | `rules.hpp:171-173` | `top_scoring_by_face_color` / `no_score_if_order_wrong` / `no_score_if_in_contact_at_end` | 3.5.6/8.1.4、8.1.6b、8.1.6a | `OK` | — |
| R-54 | — | **无** | 8.1.6c「被撞出场地不计分」 | `缺失` | C58 |
| R-55 | — | **无** | 8.1.4「侧面朝上两队均不得分」的**显式**三值表述 | `缺失` | `top_scoring_by_face_color=true` 隐含但未显式区分「混色顶 = 双方 0 分 ≠ 未观测」 |
| R-56 | `rules.hpp:181-183` `MATCH` | `180 / 60 / 2.0` | 180 / 60 / **无条号** | `end_release_margin_s` 为 `需改`（无依据） | C74；前两项 `OK` |
| R-57 | `rules.cpp:11-46` `CLAUSE` 表 | 34 条映射 | 术语 1–25 + 关键条款 | `缺失` | 缺 `术语 17 失误`、`术语 21 围栏/隔板`、`术语 24 比赛用品`、`术语 25 禁用`、`11.11 禁止通信`、`8.1.6c`、`3.4.6/3.6.8 五色石携带`、`3.6.2 保护法则永久性`（R7 用 `PROTECTION.permanent_once_qualified` 承载但未进 `CLAUSE`） |
| R-58 | `rules.hpp:50-51` | `"V3"` / `"2026-11-05"` | 修订行 `3  5/11/2026` | `OK` | 日期已由 5/11/2026 规范化为 2026-11-05 |
| R-59 | `rules.cpp:149-156` `BR_OBSERVATION_REGIONS` / `BR_FORBIDDEN_REGIONS` | 4 观测区 / 3 禁止区（含条号理由） | 3.4.1/3.4.4/4.1.4/3.6.3 | `OK` | 语义化常量，建议整体迁移到新工程 `nvwa_facts` 的 region 枚举 |

**核对小结**（共 59 行，R-01…R-59）：`OK` **35** 项、`需改` **10** 项（R-03、R-06、R-08、R-19、R-24、R-38、R-40、R-43、R-52、R-56）、`缺失` **14** 项（R-14、R-15、R-16、R-20、R-29、R-32、R-33、R-34、R-41、R-44、R-48、R-54、R-55、R-57）。
**没有发现任何一项 R7 现值「数值上违反 V3 正文」** —— 全部 `需改` 都是**语义/命名/条号/可机读性**问题，不是数值错误。
这一点与 R7 自己的结论一致（`docs/audit/rules_v3_diff.md:53-78` 记录常量迁移已完成、快照测试 13 例）。

---

## 4. 新工程落地建议

### 4.1 单一来源：`field/official_reference/rules_v3.yaml`

**现状核实**：`/data/workspace/nvwa/field/official_reference/` **当前为空目录**（`ls -la` 仅 `.`/`..`），
`field/generators/` 同样为空。即本建议对应的两个文件均 **`NOT_IMPLEMENTED`**。

建议结构（每条常量必须自带证据与置信度，否则不能生成）：

```yaml
# field/official_reference/rules_v3.yaml
rulebook:
  version: "V3"
  revision_row: "3  5/11/2026"
  source_pdf: "/data/workspace/V3.pdf"
  source_md5: "637406219f043190501e624ae0ebffae"
  source_pages: 33

constants:
  foundation_edge_m:      {value: 0.350, unit: "m", clause: "术语 10",
                           quote: "用作塔基的 350 mm × 350 mm × 350 mm 瓦楞纸盒",
                           evidence: "V3.pdf p.12 / layout:417", confidence: "HIGH"}
  top_mass_g:             {value: [176.0, 264.0], unit: "g", clause: "术语 12",
                           quote: "盒，重 220g±20%",
                           evidence: "V3.pdf p.13 / layout:429", confidence: "HIGH",
                           ambiguity: "A01",
                           ambiguous_with: "appendix1_top_mass_g = [160,240]",
                           forbid_use_as: ["kind_classifier"]}   # 硬约束落地
  central_base_hole_depth_min_m: {value: 0.060, unit: "m", clause: "术语 20",
                           quote: "深度不小于 60 mm",
                           evidence: "V3.pdf p.14 / layout:466", confidence: "HIGH",
                           bound: "lower", max: "UNKNOWN"}
  l1_build_site_count:    {value: 6, unit: "count", clause: null,
                           evidence: "V3.pdf p.33 附录3 图（图像，未文本化）",
                           confidence: "NOT_VERIFIED",
                           secondary_source: "R8 field_v3.yaml:44"}
```

要求：
1. **每条都要 `clause` + `quote` + `evidence` + `confidence`**；`clause: null` 时 `confidence` 必须为 `NOT_VERIFIED` 或 `MED`。
2. 歧义项用 `ambiguity: A01..A11` 交叉引用本文件 §2，并带 `forbid_use_as`（机读的禁用清单）。
3. 区间语义用 `[lo, hi]` 而非中点；下界语义用 `bound: lower`，禁止把下界写成定值。
4. 条号只用 V3 术语表左列（`layout:378-480`），**禁止**用正文「详见 2.N」（A07）。

### 4.2 生成器：`field/generators/gen_rules.py`

职责（单一方向，禁止反向手改）：
1. 读 `rules_v3.yaml`，生成 `nvwa_common/nvwa_facts/include/nvwa_facts/rules_v3_generated.hpp`：每常量一个 `inline constexpr`，`AMBIGUOUS` / `NOT_VERIFIED` / `bound:lower` 生成**独立标记常量**（例如 `TOP_MASS_IS_AMBIGUOUS = true`、`CENTRAL_BASE_HOLE_DEPTH_IS_LOWER_BOUND = true`），使这些语义**在编译期可查**，而不是只活在注释里（即修 R-08/R-38/R-40/R-52）。
2. 同步生成 `rules_v3_generated.py`（供视觉/离线分析脚本用），两者由同一次解析产生，避免两套数。
3. 生成 `docs/rules/rules_v3_table.md`（人读表，内容 = 本文件 §1 的机读版）。
4. **生成物文件头写 `AUTO-GENERATED FROM field/official_reference/rules_v3.yaml; DO NOT EDIT`**；CI 里跑 `gen_rules.py --check`，生成物与仓库内不一致即失败。
5. 纯 Python、无 ROS 依赖（符合 AGENTS.md §2 分层约束）；不 `#include` 任何 rclcpp。

### 4.3 快照测试用例清单（一条一句话，逐条钉住一个 V3 值）

`tests/unit/test_rules_v3_snapshot.cpp`（或 `.py`），每条必须能打印出 `clause` 与 `evidence`：

1. `RulebookVersion`：`version=="V3"` 且 `revision_row=="3  5/11/2026"`。
2. `FoundationEdge`：塔基边长 == 0.350 m（术语 10）。
3. `MiddleEdgeEqualsFoundation`：中段边长严格等于塔基边长（术语 11「完全相同」）。
4. `TopEdge`：塔顶边长 == 0.200 m（术语 12）。
5. `FoundationMassRange`：塔基重量区间 == [480, 720] g（600±20%）。
6. `MiddleMassEqualsFoundation`：中段重量区间等于塔基区间。
7. `TopMassIs220PlusMinus20`：塔顶区间 == [176, 264] g（术语 12 正文）。
8. `TopMassIsMarkedAmbiguous`：`TOP_MASS_IS_AMBIGUOUS == true`，且记录的附录值 == [160, 240] g（A01 可机读）。
9. `TopMassForbiddenAsKindClassifier`：`forbid_use_as` 含 `kind_classifier`，调用品类判据 API 时传入重量必须被拒绝或返回 `UNKNOWN`。
10. `MassesDistinguishTwoKinds`：`foundation_lo(480) > top_hi(264)` —— 两种口径下都成立，故可作为**唯一**允许的重量型判据。
11. `BlockEdgeDiffersFromTop`：塔基/塔顶边长差 == 0.150 m，且不作为「层位」判据（视觉只分两种品类）。
12. `StoneDiameterRange`：五色石区间 == [0.207, 0.213] m（术语 13）。
13. `StoneDiameterNominalInsideRange`：名义值 0.210 严格落在区间内部（防手改成区间外值）。
14. `StoneMassRange`：五色石重量区间 == [260, 280] g。
15. `StoneCircumferenceConsistent`：`π·[0.207,0.213]` 落在 [650, 670] mm 内（周径与直径自洽，派生校验）。
16. `StoneIsV300WVolleyball`：记录型号字符串 `V300W`，且**不等于** V2 的 `4号足球`（回退检测）。
17. `StoneNoTransferPoints`：`STONE_TRANSFER_POINTS == 0`（8.1.1 枚举只含三种塔件，A/C53）。
18. `TransferPointsAppliesToThreeKinds`：`transfer_points==5` 且作用域恰为 `{FOUNDATION, MIDDLE, TOP}`。
19. `CentralBaseSocketIsLowerBound`：`central_base_hole_depth_min_m == 0.060` 且 `CENTRAL_BASE_HOLE_DEPTH_IS_LOWER_BOUND == true`。
20. `CentralBaseDimensions`：高 0.800 / 直径 0.270 / 托座内径 0.180 m（术语 20）。
21. `StoneBaseDimensions`：高 0.500 / 直径 0.270 / 托座内径 0.180 / 托座深 ≥0.060 m（术语 7）。
22. `DividerDimensions`：隔板厚 0.030 / 高 0.050 m（术语 21）。
23. `L1FenceDimensions`：L1 围栏厚 0.050 / 内高 0.050 m，且**条号断言为「术语 14」**（钉住 R-43 的条号修正）。
24. `FieldFenceDimensions`：比赛场地围栏内高 0.080 / 厚 0.050 m（§1.1）。
25. `L1L2HasNoStairs`：`l1_l2_has_stairs == false`（术语 16 + 修订表 V3 行）。
26. `GroundToL1Stairs`：`stair_count==3` 且每级 长 0.300 / 宽 1.000 / 高 0.150 m（术语 15），并断言该常量**只**描述地面→L1。
27. `L1AndL2Heights`：L1 高 0.600 m（地面基准）、L2 高 0.900 m（地面基准）且 `0.900-0.600==0.300`（术语 14/16 自洽）。
28. `ZoneSizes`：L1 6.0 / L2 3.0 / 场地 11.0 / 传递区 1.0×1.0 / 建塔处 0.5×0.5 m。
29. `BuildSiteCounts`：`L2_count==4`（`HIGH`）；`L1_count==6` 与 `total==10` 必须**带 `NOT_VERIFIED` 标记**，测试断言的是「带标记」而不是「值为真」。
30. `ScoringL1`：`[10, 20, 40]`（8.1.3 左侧列）。
31. `ScoringL2`：`[20, 40, 80]`（8.1.3 右侧列）。
32. `ScoringIsNotAppendixTable`：L1 塔基分值 `!= 15`、中段 `!= 25`（防把附录 2 的含搬运分值混入，A03）。
33. `StonePlacementPoints`：250 分（8.1.5，同时与附录 2 第 9 项一致）。
34. `TopScoringByFaceColor`：`top_scoring_by_face_color==true` 且「混色顶 = 双方 0 分」为**显式**取值而非 `UNKNOWN`。
35. `NoScoreCases`：8.1.6 a/b/c 三项（含**新增** c「被撞出场地」）都编码为 `true`/枚举存在（钉住 R-54）。
36. `ProtectionRule`：`towers_required==2`、`public_required==1`、`permanent_once_qualified==true`（3.6.1/3.6.2）。
37. `CarryLimits`：`tr_max_items==3`、`br_max_items==2`、BR 地面区携带上限 == 0（3.4.3/3.4.4）。
38. `NoTRBRCommunicationClause`：`CLAUSE["tr_br_no_commution"]`（或 `no_comm`）== `"11.11"`，且**不等于** `"11.10"`（钉住 A11）。
39. `NoV2ClauseNumbers`：`CLAUSE` 表中不得出现任何 V2 术语号（术语 11 指塔基、12 指中段、13 指塔顶、14 指五色石这类错位），对 `CLAUSE` 全表做集合断言。
40. `EveryConstantHasEvidence`：遍历生成物，任何常量的 `evidence` 为空 → 测试失败（防止新增常量无出处）。
41. `AmbiguousConstantsAreMarked`：`A01..A11` 每一项在生成物里都能找到对应的 `ambiguity` 标记（防止歧义表与代码脱钩）。
42. `GeneratedFilesAreInSync`：`gen_rules.py --check` 返回 0（禁止手改生成物）。

---

## 5. 未核实项

以下数值**只有二手文档或只有推导**，我没有在 `V3.pdf` 正文里逐字核到。逐条写明缺什么。

| ID | 未核实内容 | 现有唯一来源 | 缺的证据 |
|---|---|---|---|
| N-01 | `cap_inset = 75 mm`（塔顶相对中段单边退让）与「塔顶居中」这一前提 | R8 `field_v3.yaml:16-17`（该文件 `:1` 自称依据「V3(1).pdf」）；R7 `rules.hpp` 无此常量 | `V3.pdf` 正文无任何「居中/退让」表述。需要：①官方 Q&A 或补充通知；②或附录 3 尺寸图的读图证据；③或现场实测塔顶-中段装配位置 |
| N-02 | 建塔处数量 L1=6、合计 10 | R8 `field_v3.yaml:44-46`（称依据「附录3」） | `V3.pdf p.33` 附录 3 整页为**图像**，`pdftotext` 只提取到标题「附录 3 比赛场地尺寸」。本次会话模型不支持图像输入（`read_image` 被拒），**无法读图**。需要：具视觉能力者读 p.33 并截图留证，或现场实测。正文可核实的只有：L2=4（`layout:450`）、L1 公共建塔处位于 2 个公共区（`layout:462`） |
| N-03 | 塔顶重量最终取 220 还是 200 g±20% | 正文 `layout:429` 与附录 `layout:1046` 互相矛盾 | 官方澄清（组委会问答/规则勘误）。在此之前按 A01 处理：**不得用作品类判据** |
| N-04 | 附录 1 的精确 sRGB 数值与「颜色与附录 1 的规定稍有差别」的幅度 | 附录 1 `V3.pdf p.30-31` / `layout:993-1048`；正文两处自认有色差（`layout:424-425`、`layout:432-433`） | 实物比色/现场标定。合成数据可用附录值，检测阈值不可 |
| N-05 | `end_release_margin_s = 2.0` 的依据 | R7 `rules.hpp:183` 自带，`src/custom/mission/nuwa_mission_runner/src/clock.cpp:37` 使用 | V3 全文无「结束前 N 秒必须释放」的数值条款。需要：R7 该常量的引入记录/实车经验依据，或删掉它并改为配置项 |
| N-06 | `flip_axis_deg = 90°` 的条文依据 | 几何推导（术语 12 的立方体面结构） | 3.5.8 只说「允许翻转」，无数值。可作为 `DERIVED_FROM_GEOMETRY`，但**不得**标条款号 |
| N-07 | 「6000×6000 含围栏」时，围栏是否计入建塔可放置区 | 术语 14 `layout:438-440` 只给外形 | 3.5.1 只给 500×500 建塔处。L1 平台**可用**面积的精确值需附录 3 图（同 N-02） |
| N-08 | 官方 Q&A / 规则勘误是否已发布 | — | 本次审计**未检索**组委会官网（`https://www.robocon.org.cn`，见 `V3.pdf p.1`）。规则 13.4「对比赛规则的任何更改、更新或附录，将在组委会官方网站上正式发布」（`layout:985`）—— 这意味着 **PDF 不是终局权威**。需要：一次官网/公告抓取并留档 |
| N-09 | V2 对照件的完备性 | `/data/workspace/jingsai_V2.txt`（805 行）在机 | 本文件只把 V2 用作「差异背景」，未逐条比对 V2/V3 全文；V2→V3 的逐条差异以 R7 `docs/audit/rules_v3_diff.md` 为准（该文件已做过对照） |

> **N-08 值得单独强调**：规则 13.4（`layout:985`）明确「更改、更新或附录将在组委会官方网站上正式发布」。
> 因此上表所有 `HIGH` 置信度也只代表「与 2026-11-02 生成的这份 `V3.pdf` 一致」，不代表「与当前官方口径一致」。
> 新工程的 `rules_v3.yaml` 应记录 `source_md5`（本文件 §4.1 已建议），一旦换版就必然触发 `GeneratedFilesAreInSync` 与快照测试全红 —— 这正是想要的行为。
