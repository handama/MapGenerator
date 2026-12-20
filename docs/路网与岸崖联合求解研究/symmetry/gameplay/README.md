# 岸崖与通行功能对称实验

[研究结论](../../26-岸崖与通行功能对称.md) · [原始 YRM 和核对结果](evidence/maps.zip) · [回读用阶段快照](evidence/stages.tar.xz) · [两个早期对照](evidence/controls.zip)

实验基线为 `3a3afcb`。只使用温和。正式 CLI 不接受这里的测试选项。所有命令均在 MapGenerator 根目录的 PowerShell 中运行，路径允许包含中文。每次创建独立输出目录，已有目录不会覆盖。

## 成图目录

在原始包内进入 `main/<样本名>/map.yrm`。同目录的 `args.json` 记录参数和实验开关，机器路径改为相对路径。`audit.json` 包含实际曲线、坡口、桥、维修屋、资源、入口与各自的距离数据，`run.log` 为原生成日志。

| 对应方式 | 内陆 184×184 | 群岛 150×150 | 中继混合桥 150×150 |
|---|---|---|---|
| 左右镜像 M | [inland-M-164-184](evidence/views/inland-m.jpg) | [archipelago-M-164-150](evidence/views/archipelago-m.jpg) | [mixed-M-164-150](evidence/views/mixed-m.jpg) |
| 上下镜像 V | [inland-V-164-184](evidence/views/inland-v.jpg) | [archipelago-V-164-150](evidence/views/archipelago-v.jpg) | [mixed-V-164-150](evidence/views/mixed-v.jpg) |
| 改变 x 的轴镜像 X | [inland-X-164-184](evidence/views/inland-x.jpg) | [archipelago-X-259-150](evidence/views/archipelago-x.jpg) | 单桥直跨 |
| 改变 y 的轴镜像 Y | [inland-Y-164-184](evidence/views/inland-y.jpg) | [archipelago-Y-259-150](evidence/views/archipelago-y.jpg) | 单桥直跨 |
| 半周旋转 R | [inland-R-259-184](evidence/views/inland-r.jpg) | [archipelago-R-259-150](evidence/views/archipelago-r.jpg) | 单桥直跨 |

`gap/` 是同参的独立强制损伤测试，不能计入普通生成成功率。预期内陆 Y 两桥同时出现真缺口，跨海必要桥的缺口会被否决。木桥和公路桥能形成等效通路，但可用损伤图案不同。可检查 `stages/bridge-damage.tsv` 的 `condition`，不要把被拒绝的 `broken=1` 请求算成实际断桥。

## 直接核对冻结结果

第一条检查只用 Python 标准库，读取压缩包并对照哈希、原始坡口、道路记录、告警和损伤，不需游戏资源。预期主组 12 张、26 种桥状态，强制组 5 张、16 种状态。它不重新执行地形检查或求最短路。

```powershell
$study = 'docs/路网与岸崖联合求解研究/symmetry/gameplay'
python -B -X utf8 "$study/Check.py"
```

下面的独立测量需要本仓库的 [NewGenerator/Tests](../../../../NewGenerator/Tests/) 和 [Tools](../../../../Tools/)，以及 `相关INI/temperatmd.ini` 与 `../Release/MapGenerator-master/Tile资源/温和`。无需重新编译。两个包解到同一个目录。压缩包只含本次核对所需的快照，完整阶段回归需使用下一节重新生成的目录。

```powershell
$dest = 'Release/PortQA/Replay26-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
New-Item -ItemType Directory -Path $dest -ErrorAction Stop
Expand-Archive -LiteralPath "$study/evidence/maps.zip" -DestinationPath $dest
tar.exe -xf "$study/evidence/stages.tar.xz" -C $dest
python -B -X utf8 "$study/checks/GameplayAudit.py" "$dest/main" --out "$dest/ordinary"
python -B -X utf8 "$study/checks/GameplayAudit.py" "$dest/gap" --out "$dest/injected"
python -B -X utf8 "$study/checks/Cuts.py" "$dest/main" --out "$dest/cuts.tsv"
python -B -X utf8 "$study/checks/Cuts.py" "$dest/gap" --out "$dest/cuts-gap.tsv"
```

将输出的 `results.tsv` 与 [常规](evidence/gameplay.tsv)、[强制损伤](evidence/gameplay-gap.tsv) 对照。桥梁状态表见 [常规组合](evidence/cuts.tsv) 和 [强制组合](evidence/cuts-gap.tsv)。`closed` 表示在修复图上关闭的桥节点，`-` 为全开。`peer_walk` 是变换后失效集合下对面对应桥头的最短距离。`split` 表示不可达，`published=1` 标出与最终真实开闭状态相同的组合。

## 从 Release 对象重新生成

先按[独立生成器说明](../../../../NewGenerator/README.md)构建 Win32 Release。生成实验通过 [instrumented_cli](../../../../NewGenerator/Tests/VerifyPathCurves.py) 另编 16 个测试编译单元，链接其余 Release 对象。不会写回生产代码、生产对象或替换 CLI。源码锚点必须唯一，生产版本变化时先检查各插入点。每个样本单独启动一次进程。程序会留下失败时的原始阶段，不自动换种子。

```powershell
msbuild NewGenerator/NewGenerator.vcxproj /m /p:Configuration=Release /p:Platform=Win32
$study = 'docs/路网与岸崖联合求解研究/symmetry/gameplay'
$work = 'Release/PortQA/Build26-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
$cases = 'inland-M-164-184 inland-R-259-184 inland-X-164-184 archipelago-M-164-150 archipelago-R-259-150 archipelago-X-259-150 archipelago-Y-259-150 inland-V-164-184 inland-Y-164-184 archipelago-V-164-150 mixed-M-164-150 mixed-V-164-150'.Split(' ')
$gap = 'inland-Y-164-184 archipelago-M-164-150 archipelago-X-259-150 archipelago-R-259-150 mixed-M-164-150'.Split(' ')
python -B -X utf8 "$study/prototype/Study.py" --out "$work/main" --sea @cases
python -B -X utf8 "$study/prototype/Study.py" --out "$work/gap" --sea --force-gap @gap
python -B -X utf8 "$study/quality/Checks.py" "$work/main" --out "$work/q-main"
python -B -X utf8 "$study/quality/Checks.py" "$work/gap" --out "$work/q-gap"
python -B -X utf8 "$study/quality/Review.py" "$work/main" "$work/q-main" --out "$work/review"
python -B -X utf8 "$study/checks/GameplayAudit.py" "$work/main" --out "$work/a-main"
python -B -X utf8 "$study/checks/GameplayAudit.py" "$work/gap" --out "$work/a-gap"
python -B -X utf8 "$study/checks/Cuts.py" "$work/main" --out "$work/cuts.tsv"
python -B -X utf8 "$study/checks/Cuts.py" "$work/gap" --out "$work/cuts-gap.tsv"
python -B -X utf8 NewGenerator/Tests/VerifyCurveArchitecture.py
```

单测一个输入时，可以把第一条生成命令末尾的 `@cases` 换成 `inland-M-164-184` 或表中的其他标识。脚本固定 2 人、出生区 400、连通度 90、小路 70、公路内陆 30 / 群岛 75、悬崖 25、斜坡 70、丘陵 40、地形起伏 50、矿 60、科技 1、植被 45、装饰地表 50、湿润度 65。内陆以 `--water 0` 禁用常规随机水域，本实验在水域规划阶段直接提供一对带噪声的湖环。`--sea` 把群岛候选和混合桥代码一并编入实验程序，各自仍通过同一入口选择。

### 检查分工

- [Checks.py](quality/Checks.py) 调用既有硬地形、布局、填充、地表、最终占位、可达分量和玩家关系检查。道路验证在 C++ 的 `readback-yrm` 阶段执行，脚本再核对阶段顺序、导出状态及非空记录。完整运行结果见 [常规组](evidence/checks.tsv)、[强制组](evidence/checks-gap.tsv) 与[公共曲线架构](evidence/architecture.txt)。
- [Review.py](quality/Review.py) 先对照 YRM 与 `finished.state`，然后用现有检查器和框架渲染器生成[走势](evidence/views/contours.jpg)及[坡口接缝](evidence/views/ramps.jpg)。框架沿用 `fa2extra_temperatmd.ini` 和 `NewMarbleMadness`。本页整图是实际游戏素材渲染。
- [GameplayAudit.py](checks/GameplayAudit.py) 分开读规划、确认、铺装草稿、实际环。压缩包内 `grades` 的 `peer` 指向对应坡口，`course` 是高到低的实际通行序列，`to_upper` 和 `to_lower` 按玩家编号记录到落脚的步数。`mixed` 一列仅数公路坡与普通坡配对，不能拿来数混合桥。`banks_paved` 与 `cliffs_paved` 是以百分数记录的实铺围区交并比。
- [EconomyAudit.py](checks/EconomyAudit.py) 从 YRM 读矿物帧与矿柱，对照最终 `resource-rights.tsv` 和 `economy-access.tsv`。矿区按同种矿物变换后的完整格集对应。建筑用地基中心匹配，距离量到登记入口。在 `audit.json` 的 `economy` 中可查看每个目标的最短路。
- [Cuts.py](checks/Cuts.py) 与[谷桥](checks/VerifyShortcuts.py)、[双木桥和单桥](sea/VerifySea.py)、[混合桥](sea/mixed/VerifyMixed.py)检查共同覆盖普通桥、损伤、修复和移除横断面。虚拟关闭只用于量距，绝不回写地图。

实验还使用了限定的区域尺寸、双人布局及单图进程上下文。特别是混合桥的 `thread_local` 候选只在此次独立进程的同步阶段之间传递。正式接口应把这些关系挂在每张图的结构计划上，保留原有队伍与连通约束。按本页重放得到的成功数只代表指定输入。
