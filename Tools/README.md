# 地形回归的快速迭代

在项目根目录运行。日常只选与改动直接相关的用例；旧入口不传参数仍会执行全部注册用例，耗时较长，不作为每轮开发的默认步骤。历史种子批次、参数矩阵和全量探索按需运行。

```powershell
# 只跑当前问题；逗号可选择多个用例，共用一次进程和构建
./MapGenerator/Tools/RunTerrainQuality.ps1 -Case WaterCliffReference,WaterCliffSeaCoastReplay

# 水上悬崖的短回归集，使用冻结布局和小路密度 0
./MapGenerator/Tools/RunTerrainQuality.ps1 -Quick

# 明确需要完整历史回归时，再用四个进程运行
./MapGenerator/Tools/RunTerrainQuality.ps1 -Parallel

# 新样本探索；失败批次在修复前保持不变
./MapGenerator/Tools/RunTerrainQuality.ps1 -Explore

# 仅准备驱动，供独立分片等工具复用
./MapGenerator/Tools/RunTerrainQuality.ps1 -BuildOnly
```

QA 使用独立的 Release /O2 对象，保存在 `MapGenerator/Release/TerrainQuality/obj/`。修改生成器 `.cpp` 时仅编译变动文件并重新链接；测试源文件和生成器头文件不变时，复用 `TerrainQuality.obj`。源文件内容签名负责失效判断，构建锁避免多个分片同时写入对象。正式 Release 构建继续使用项目原有的整程序优化设置。

`-Parallel` 的四份日志保存在 `MapGenerator/Release/TerrainQuality/shard-0.log` 至 `shard-3.log`。任何一个分片失败，命令都会返回非零退出码。未知用例名也会报错，不会默默跳过。`-Build` 强制重编测试驱动。

日常修复先重放对应冻结布局，再执行相关短回归。发布本次结果时记录实际运行范围；宿主构建和单元测试按根项目要求执行。修改摆放或外观时检查少量代表性完整地图及渲染，不为每个修补重造所有历史整图。

优化性能时先保存慢阶段的完整输入，后续直接重放该阶段；同一次无效候选或失败寻路不应反复运行。局部优化通过后，再做同参数的完整生成对照，不能把单阶段提速当作整图倍率，也不能通过丢失水崖、斜坡、岛或小路来制造提速。用户已允许新布局变化，确定性和真实图块约束仍须保留。

完整验收优先使用隔离工作区，避免各分片覆盖同名输出。每份工作区独立复制冻结输入，并在结束时核对全部注册用例恰好执行一次、输入哈希未变、没有新增失败夹具。

```powershell
# 用历史完整日志估算用例成本，按最长用例优先分配，避免三个最慢用例挤在同一分片
./MapGenerator/Tools/RunTerrainQualityIsolated.ps1 -Label FinalCheck -Greedy
# 机器有足够核心时可用八个隔离进程；默认四个
./MapGenerator/Tools/RunTerrainQualityIsolated.ps1 -Label FinalCheck8 -Greedy -Workers 8
# 只预览分配；不构建、不复制、不运行
./MapGenerator/Tools/RunTerrainQualityIsolated.ps1 -Label DispatchPreview -Greedy -PlanOnly
# 岸线保全和本地水位通行的冻结正反例
./MapGenerator/Tools/RunTerrainQuality.ps1 -Case CoastPreservationRoles,CoastReachabilityRoles
```

`-TimingLogDirectory` 可指定包含历史 `CASE END` 行的日志目录；新用例使用历史中位耗时估算。分配计划写入该标签的 `Isolated/dispatch-plan.json`。这些是并行 QA 耗时估计，不能当作单进程地图生成性能。生成器的私有 `.inl` 实现也计入构建签名，修改后不会复用旧驱动。

## 完整生成预览

```powershell
./MapGenerator/Tools/PreviewHarness/preview.ps1 -Seed 1001 -Water 0 -SaveMap
./MapGenerator/Tools/PreviewHarness/preview.ps1 -Seed 1002 -Water 50 -SaveMap
```

预览与编辑器、独立程序共用 `RandomMapGenerator::GenerateMap`。`-Stages` 保存阶段状态。默认输出在 `MapGenerator/Release/PreviewHarness/out`，可以用 `-Out` 指定目录。审计拒绝时保留带 `-rejected` 后缀的诊断状态和审计。指定 `-SaveMap` 时也会保存诊断 `.yrm`，命令仍返回非零退出码。

预览支持内陆和山地。它读取 `MapGenerator/相关INI` 中的剧场和规则、`Release/MapGenerator-master/Tile资源` 中的 TMP 与 `Release/Resources/HighPriority` 中的坡道覆盖。整图渲染还使用 `Release/fa2extra.mix` 和 Python Pillow。由 `BuildConnectionCheck.ps1` 构建检查器后，`CheckTerrain.py` 可独立审计状态和导出的地图。 [执行手册](../docs/生成器重构执行手册.md#b生成读回和实图审计)

渲染模式用 `-Mode` 选择，默认 `framework`：完整叠加 `fa2extra.mix` 内的 `fa2extra_temperatmd.ini`，解析 `NewMarbleMadness` 与 `CustomPalette`，普通平地用 `HeightBase`、普通坡面用 `MMRampBase`。`-Mode normal` 是正常模式：只读基础剧场 INI 和 `Tile资源` 里的原始 TMP，每格按自身图块编号与调色板绘制，普通坡面用 `RampBase` 组，不做 `MarbleMadness` 替换。正常模式默认输出 `<名字>-normal.png`，分类报告写到 `preview_render_classification-normal.json`。

## 批量审查窗口

在 Windows 双击 [RunMapReview.bat](PreviewHarness/RunMapReview.bat)，或运行 `python MapGenerator/Tools/PreviewHarness/map_review.py`。窗口使用温和剧场，支持设定整图尺寸、地形类型、密度、坡度、连通性与科技建筑。固定种子生成一张，随机种子可以指定张数。密度、坡度和连通性可逐项设置随机，也可全部勾选。每张图独立抽取 0 到 100 的值，实际参数记录在批次 `manifest.json` 和各图的 `result.json` 中。选中一张图后可把种子复制到剪切板。并行进程按可用逻辑处理器设置。

每批自动检查并构建一次预览驱动。成图后自动渲染，选中列表行即可查看，双击打开渲染图。默认输出在 `MapGenerator/Release/MapReview`，每批保留参数和种子，每张保留 `.yrm`、PNG、状态及日志。窗口的「使用框架模式」复选框默认勾选，取消勾选即按正常模式渲染，实际模式记录在批次 `manifest.json` 和各图的 `result.json` 中。同向崖超过六格或同形崖超过两片时标记为「待复核」，保留地图，并在渲染图上标出最严重的位置。完整的坐标和限值见 `map.json`。审计拒绝时，打开地图目录即可取出 `map-rejected.yrm` 和审计报告。诊断渲染用红圈标出报告中的硬错误坐标。运行需要 Visual Studio x86 构建工具以及带 Tkinter 和 Pillow 的 Python。

## 丰富度与块结构指标

`hard=0` 只说明没违规——一张全平空地也是 `hard=0`。`AnalyzeTerrainMetrics.py` 从 `.state` 和剧场 INI 重算「到底建成了什么」：地形块种类、各角色（悬崖/涉水崖/岸/坡/瀑布/水）格数与类型数、用真实 `IsoFootprint` 还原的悬崖/涉水崖/岸块数与槽位分布、高度分层、单调度、水域形状，以及半铺块和错 sub 这类硬审计看不到的伤。

```powershell
# 导出一张成品的指标，再查看另一张图触发了哪些单图差异规则
python MapGenerator/Tools/AnalyzeTerrainMetrics.py map.state --json base.metrics.json
python MapGenerator/Tools/AnalyzeTerrainMetrics.py new.state --baseline base.metrics.json

# 反例门禁：成品图清成全平空地后必须 exit 1
python MapGenerator/Tools/AnalyzeTerrainMetrics.py blank.state --baseline base.metrics.json
```

面积量按每千格密度报告，`types` 是实际使用的类别数。基线 JSON 带 `schema`，升级工具后须重新生成基线。流程重排时对每张图导出指标，按相同尺寸和参数组汇总，结合成功率、地貌出现率及整图评阅判定质量。单图 `--baseline` 退出码适用于定向对照与反例测试。[验收契约中的地貌丰富度与性能](../docs/验收契约.md#地貌丰富度与性能)

## 海岸与小路的性能对照

先运行 `RunTerrainQuality.ps1 -BuildOnly`，再单独测量。性能脚本固定一个 CPU 核心，逐个进程运行；默认每个输入在同一进程中生成三次，记录各阶段、中位数、最差值、程序和整图快照 SHA256。完整连接检查及状态保存放在生成计时之外。它不启用额外的 QA 局部/整图交叉检查；交付验证仍用上面的全量回归。

```powershell
python MapGenerator/Tools/BenchmarkCoastalPerformance.py --label after --scenario 52791:0 --scenario 220227671:100
python MapGenerator/Tools/BenchmarkCoastalPerformance.py --label roads-after --road-replay
# 用保存的旧驱动测相同输入；旧驱动也必须包含 coastal-performance 测试入口
python MapGenerator/Tools/BenchmarkCoastalPerformance.py --exe <baseline.exe> --label before --scenario 220227671:100
```

`seed:road density` 表示界面种子和小路密度。全图基线固定水/悬崖 100、连通 64、斜坡 83、植被 37、矿物 0、科技关、Inland；地图为 80×120，种子 216004203 使用原反馈的 80×80。植被等并非新性能反馈提供的参数，而是明确固定的对照条件。`--road-replay` 则对相同冻结地形分别测小路 0 和 70。

输出在 `MapGenerator/Release/CoastalPerformance/<label>/performance.json`。`--affinity` 可指定 Windows CPU 掩码，默认 1；前后须使用相同掩码及构建选项，且不得同时运行其他生成或回归进程。计时只覆盖独立生成器，编辑器写入及重绘另由 `[MapGen] timing-ms` 和 `[MapGen/UI] timing-ms` 日志记录。
