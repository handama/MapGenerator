# 双岛对称实验复现

[返回研究报告](../25-镜像与中心对称的结构规划.md) · [整图与验收表](evidence/cases.zip) · [完整样本明细](evidence/acceptance.tsv) · [额外采样](evidence/advisory.tsv)

本目录是温和实验，正式 CLI 不解析这些实验选项。源码基线为 `4a291c8`。隔离程序通过 [instrumented_cli](../../../NewGenerator/Tests/VerifyPathCurves.py) 在新的输出目录编译少量测试编译单元，链接项目已有的 Release 对象。它不覆盖生产源码、对象或 CLI。被插入的代码锚点不唯一时直接停止。以下命令在 MapGenerator 根目录用 PowerShell 运行。

## 先看现成结果

```powershell
$p = 'docs/路网与岸崖联合求解研究/symmetry'
python -B -X utf8 "$p/Check.py"
```

只需要 Python 标准库。它核对存档里的 27 张 YRM、测量表、探针和起点对照，检查哈希及表间关系。完整的地形与走法回读还需要温和 TMP 和 INI。地图包附一张改变了独立小路起点的 V 图，M、R 对照与原 YRM 字节相同，未重复打包。

| 编号 | 说明 |
|---|---|
| M / V / R | 左右镜像、上下镜像、中心旋转 |
| `duel` | 150×150，两人群岛，164 与 259 |
| `rectangle` | 161×140，两人群岛，164 与 259 |
| `control` | 161×140，两人群岛，164，原公路规划 |
| `teams` | 150×150，四人组队岛，164，连通度 75 与 90，分别比较两种公路规划 |
| `corridors` | 两条岛内跨高地主路共同选址，全程没有 `--highway-demand` |
| `free` | 原自动公路布局，仍使用实验主岛和主高地 |
| `paired` | 早期人工指定端点，单独对照，不在 27 张矩阵里 |

## 从源码重放

使用 [Win32 Release 构建环境](../../../NewGenerator/README.md)。资源位置为 `相关INI/temperatmd.ini` 与 `../Release/MapGenerator-master/Tile资源/温和`。实验目录由脚本创建，若已存在就换一个新名字。下面用同一份编译结果生成 27 张，每个组合调用一次。失败的输入、阶段及日志留在各自目录里。

```powershell
msbuild NewGenerator/NewGenerator.vcxproj /m /p:Configuration=Release /p:Platform=Win32
if ($LASTEXITCODE) { throw '构建失败' }
$p = 'docs/路网与岸崖联合求解研究/symmetry'
$d = 'Release/PortQA/paired-study'
python -B -X utf8 "$p/geometry/Geometry.py" --out "$d-geometry"
if ($LASTEXITCODE) { throw '几何探针失败' }
python -B -X utf8 "$p/experiment/Experiment.py" --out $d --matrix
if ($LASTEXITCODE) { throw '查看各样本的 run.log' }
python -B -X utf8 "$p/experiment/Measure.py" "$d/duel" "$d/rectangle" "$d/control" --out "$d/doubles.tsv"
if ($LASTEXITCODE) { throw '双人测量失败' }
python -B -X utf8 "$p/experiment/Teams.py" "$d/teams" --out "$d/fours.tsv"
if ($LASTEXITCODE) { throw '四人测量失败' }
python -B -X utf8 "$p/experiment/Audit.py" $d --out "$d-audit"
if ($LASTEXITCODE) { throw '检查分组目录内的 checks.log 和 terrain.json' }
Compare-Object (Get-Content "$p/evidence/acceptance.tsv") (Get-Content "$d-audit/acceptance.tsv")
Compare-Object (Get-Content "$p/evidence/doubles.tsv") (Get-Content "$d/doubles.tsv")
Compare-Object (Get-Content "$p/evidence/fours.tsv") (Get-Content "$d/fours.tsv")
```

独立审查包括 CheckTerrain 全图、阶段先后、结构占位、闭合填充、普通坡、最后装饰与 LAT、玩家关系和通行分量，记录已通过生成器回读并完成发布的 YRM。两人表中的 `cut_walk` 是在回读图上临时移除某一跨岛通路的结果。低桥去掉中间整排，架空桥只删对应跨越边，保留下面地面。四人表按第 1 队到第 2 队的两个可能排列中较小的最大核心误差配对，然后分别列出建成状态和所有可修桥恢复后的步数。

## 两个定向对照

```powershell
# 负例应在 water-plan 停止，返回码 1。输入与正例相同的部分是水域和两条原始岸环。
python -B -X utf8 "$p/experiment/Experiment.py" --out "$d-negative" --ops R --seeds 259 --individual-coasts --individual-fields --style paired
if ($LASTEXITCODE -ne 1) { throw '未按预期冻结岸线错误' }
Get-Content "$d-negative/R-259-90-paired/unshaped.tsv"
Get-FileHash "$d-negative/R-259-90-paired/water-banks.txt", "$d/duel/R-259-90-corridors/water-banks.txt"

# 只改变独立小路的起点与分岔可行性，重放三个方向
python -B -X utf8 "$p/experiment/Experiment.py" --out "$d-depart" --departures
if ($LASTEXITCODE) { throw '起点对照生成失败' }
python -B -X utf8 "$p/experiment/Measure.py" "$d-depart" --out "$d-depart/metrics.tsv"
python -B -X utf8 "$p/experiment/Audit.py" "$d-depart" --out "$d-depart-audit"
```

首次岸线失败的坐标为 (171,233)。`water-banks.txt` 的 SHA-256 是 `2c93fab78c4a458302bb1e9a080f8c899e84bae4399b99f9cfd4c72115faf661`。独立小路对照会把输出目录名写入 `batch` 列，比较时以 `case` 和 `sha256` 为准。只有原来的 V 图发生改变。

## 表格口径

- [双人](evidence/doubles.tsv)、[四人](evidence/fours.tsv)、[起点对照](evidence/departures.tsv) 都以实际 YRM 计步。普通相邻格计一步，跨越边按长度计费。−1 表示不可达，单个短横线表示没有适用的对象，斜杠分隔玩家或目标。`land_all` 包含实铺后所有陆面。`shore` 和 `cliff` 只比较一对独立闭环，跨海公路将环切开时不计算该值。
- 原生目录的 [总表](evidence/summary.tsv) 从左到右逐项加条件，[形状明细](evidence/matches.tsv) 提供候选编号。[面关系](evidence/arrangement.tsv)、[可玩投影](evidence/projection.tsv) 和 [走法](evidence/walking.tsv) 是独立小测试。部分原生轨迹为半格单位，匹配时减去两倍平移量。
- [出生点](evidence/landing.tsv)、[矿区](evidence/fields.tsv) 与 [队形](evidence/formations.tsv) 保存了开发中的历史对照。它们包含较早的候选打分版本，未并入当前矩阵通过数。初期指定端点用 `--style paired`，资源独立选址用 `--individual-fields`。不要将早期指定端点的结果直接当作自动路网的指标。
- [岸线冻结](evidence/coast-259.zip) 与 [小路冻结](evidence/departures-164.zip) 只包含有关的阶段、坐标和诊断。前者的 `individual` 没有发布 YRM，后者的 `fork` 是只检查岔口而仍未接出小路的中间对照。
- 额外采样的全图分别在[组队 M 90](evidence/coast.jpg)、[组队 R 75](evidence/raised.jpg) 和[矩形 R 对照](evidence/tree.jpg)。报告链接的局部图以采样位置为中心。
- [三张示例拼图](evidence/corridor-review.jpg) 和 [小路前后及四人拼图](evidence/departure-review.jpg) 来自 ReviewTerrainQuality。实测六次整图审查的硬错误均为零，最长相同形状连续次数为 2。拼图用于复核局部走势，完整成图在研究报告内。
