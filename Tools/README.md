# 地形回归的快速迭代

### 手工地图的合法岸线与崖线

`ExtractCorpusContours.py` 递归读取各输入目录里的 `.map`，单独传入的生成地图记为对照组。先用 `BuildConnectionCheck.ps1` 构建离线检查器，再运行以下命令。素材目录应当含 `ini/`、`temperate/*.tem` 和 `snow/*.sno`，各自对应实际使用的剧场。

```powershell
python MapGenerator/Tools/ExtractCorpusContours.py "E:/YURI/地图WFC训练/地图/SNOW" "E:/YURI/地图WFC训练/地图/TEMPERATE - 副本" --assets MapGenerator/Release/TerrainRevisionQA/terrain-wave-product/checker/runtime-assets --output MapGenerator/Release/HandMapCorpus/paths
```

`index.json` 列出每张图的源路径、剧场、解码结果和缓存文件。相同文件名的 `.state.gz` 保存解码后的地形层。`sources.json` 及各图 JSON 记录地图、读取程序、原生检查器、剧场 INI、TMP 和斜坡覆盖素材的 SHA-256。更换来源会自动重新计算，也可传 `--refresh` 强制重算。

导出的 `chains` 逐段保存原生端口半格坐标、行进顺序、图块锚点和高程。每块的 `enter/exit` 依次为向外方向、侧面、绝对标高和端口类型。入端取向反转后才是行进方向。宽坡的原生两翼及踏面沿相对崖底 +2 格心追踪。涉水崖可能同时出现在水线和崖线两种视图，各自衡量临水长度和崖体长度。接头无法验证或图块的物理结构有错时截断，计入 `coverage`。六格上限等生成样式约束不参与人工作品的抽样。雪地附加冰崖和坡口只接受与原生参照槽位逐子帧尺寸、占用、材质、坡型及高差都一致的变体。`coverage.input_cells_by_tile` 保留所有原始图块的子格计数，可清查缺少接口资料的特殊素材。

直接对成图运行 `CheckTerrain.py 地图.yrm --report 报告.json` 即可检查闭合悬崖凹坑。硬错误 `cliff_ring_high_plane` 的坐标落在缺少高侧承托的崖顶角，`expected` 为承托面应有的高度，`actual` 为两侧及对角三格共同的实际高度。生成器的地形审计和导出后的地图回读共用该规则。[冻结反例与对照](../Tests/Fixtures/CliffRingHeight/README.md)

成图水岸强制要求同一方向的连续长度不超过 6 格。原生检查器随 `CheckTerrain.py` 的常规审计报告 `shore_direction_length`，错误含起点附近的坐标及实际欧氏格长 `length`。开放或闭合的普通原生岸线还可以用 `MeasureShoreRuns.py 路径.json --output 报告.json` 复量全部区段。

成图水岸和悬崖的 10～30 格宏观走势可用 `CheckTerrain.py --contour-fit` 检查，支持直线、圆弧、两段直边拼接以及近直角评分。悬崖轮廓贯穿完整坡口，宽坡口的中段按相对崖底 +2 的格心连线。报告可用 `ramp_ids` 筛出涉及坡口的命中。[用法和评分公式](../docs/地形生成流程维护说明.md#量-1030-格的长直岸简单圆弧与折角)

第 5 版报告把可处理地点放在 `contour_fit.actionable`，按 `severity = score × span²` 排序。单条线或圆弧要在至少 40 格上整体达到 80 分，继续向后拟合到分数失守或合法链结束。两条长直臂上的集中折角要求两臂各至少 90 分，且与整段圆弧竞争后仍有 90 分。两个同向的原生直臂各至少 9.5 格，中间连接不超过 4 格、横移不超过 2 格，也构成组合证据。另一类是由 2～6 个方向组成的小段连续重复至少三次，总长至少 24 格。闭环最多使用一圈。重叠地点按严重度留下主项，长段覆盖的错位或重复证据可在 `supporting_evidence` 中查看。

`matches` 和 `total_severity` 保留原 10～30 格观测及轴向优先的旧排序，适于重现历史风格统计。PNG 和同版本批次对比使用可处理地点。批次回归用 `CompareContourBatches.py --pair 基线生成.json 基线审查.json 候选生成.json 候选审查.json`。每张地图传一组，性能复测可另外传多组 `--timing-pair`。旧版与新版报告需要先用同一检查器重测。[阶段保护及成对验收](../docs/地形生成流程维护说明.md#从生成阶段追踪轮廓变化)

已经导出原生语料链的批次可用 `CompareNativeContourRisks.py --maps 批次/native/paths --output 离线检查.json`。两批分别执行后，用 `--pair 旧版离线检查.json 新版离线检查.json --output 配对结果.json` 比较同种子的成图。分母为合法连续链里能容纳 10 格窗口的实测轨迹长度。结果给出每千格地点和严重度、三种尺度的原观测、普通岸块的双拐和三连拐统计，以及单侧成图的编号。用 `--gallery 图集目录 --output 标注区段检查.json` 可逐一重测图集原始 A–B 区间。

查看 `contour_fit.broad_windows` 可判断中小转折是否仍被限制在一条长直带里。按水岸和悬崖分别计算 50、80、120 格窗口，每约 10 格取一个窗口；开放轮廓含最后一个完整窗口。`median_peak_cells` 是窗口内各点偏离主轴的最远距离再取中位数。`median_half_band_cells` 是容纳至少 51% 等距采样点的最窄平行条带的全宽，再取中位数。两项单位都是格，`narrowest_by_peak` 给出该尺度最直窗口所属链和起点里程。此项用于核对整图外观，独立于冻结的 10～30 格评分和验收分母。

两种配对比较器默认要求地点数、总严重度相对同批基线都下降**超过 50%**，并要求每条原生水岸、崖线同向连续长度均不超过 6 格。降幅可用 `--reduction-goal` 指定。等于目标值仍未达标。无基线地点时不计算百分比。旧审查报告缺少两个地形域的直段数据时，需要用当前检查器重测。`contour_fit.directed_runs` 保存各自的长度直方图、各超长段的端点，以及坡口等参与拼接的素材类型。

`ContourActivity.py --hand-paths 手工原生链目录 --manifest 手工作者清单.json --cohort R5 生成图原生链目录 --output 输出目录` 分析同一条长岸线或长悬崖内部的疏密变化。可重复传 `--cohort`。在 8、10、12 格三个尺度分别记录切线角活动、链内反差、短转后继续沿新方向、连续高活动，以及局部偏离后并回原先直线或圆弧的频率。`activity.md` 给出同剧场对照、实际分母与测量口径，`activity.json` 保留逐图摘要。长链以连续合法接口为条件，组间低高阈值固定于手工作品的作者加权分位数。活动分布用于理解手工和生成地形的差异。

要定位后续施工对最终命中的贡献，比较**同一次生成**的两个 `.state`。例如 `python MapGenerator/Tools/CheckTerrain.py final.state --compare-contour-state before-highways-3536302291.state --report stages.json`。工具按快照的基准高度消除整图升降，区分湿岸、崖底层级，并按半格格点上的实际线段长度比对。每条最终命中的 `prior_geometry_fraction` 是前一阶段已有的线长比例，`prior_geometry` 汇总完全保留、部分保留和全部新增的条数。重铺成另一种图块但几何完全重合时算保留。该比例描述几何来源；若邻接段被改写，评分窗口的位置仍可能发生移动。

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

在 QA 生成器中设置 `$env:RMG_CAPTURE_CONTOUR_STAGE='shore-islands'`，可记录近岸岛屿摆放完成时的原生状态。其他可用边界包括 `place-highways`、`place-bridges`、`late-decoration` 等，名称见各阶段调用的 `CheckPlannedContours`。`all` 会记录每一个具名的正式提交边界。文件名含阶段、区域尝试编号及地图随机种子，例如 `contour-shore-islands-r0-2115007107.state`。与同一轮的最终状态使用上面的逐段命令比较，能区分早期已经形成的几何和后续新建的段落。采集完整地图会写入额外文件。正式计时前用 `Remove-Item Env:RMG_CAPTURE_CONTOUR_STAGE -ErrorAction SilentlyContinue` 关闭它。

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

## 手工地图的水岸和悬崖参考分布

下列流程读取地图、原始剧场素材和作者目录，输出位于 `Release/HandMapCorpus`。以仓库根目录运行。把需要对照的成品地图追加在提取命令的两个目录后，每个成品作为一个独立输入。相同种子的多档参数回放在逐图表里保留各自身份。

```powershell
$study = 'MapGenerator/Release/HandMapCorpus'
$assets = 'MapGenerator/Release/TerrainRevisionQA/terrain-wave-product/checker/runtime-assets'
$snowMaps = 'E:/YURI/地图WFC训练/地图/SNOW'
$temperateMaps = 'E:/YURI/地图WFC训练/地图/TEMPERATE - 副本'
$catalog = 'E:/YURI/ColdAI3rd/ColdAI3rdWithCncnet_playing/INI/MPMaps.ini'
python MapGenerator/Tools/CorpusAuthors.py --catalog $catalog --out $study $snowMaps $temperateMaps
./MapGenerator/Tools/BuildConnectionCheck.ps1
python MapGenerator/Tools/ExtractCorpusContours.py --output "$study/paths" --assets $assets $snowMaps $temperateMaps
python MapGenerator/Tools/CorpusShoreRhythm.py $study
python MapGenerator/Tools/CorpusLandforms.py --base $study --assets $assets
python MapGenerator/Tools/CorpusShoreReport.py $study
```

作者权重在地形去重之后应用。带有 gooeY_106、handama 或 Yugram 署名的地形权重为 3，合作及多个副本只计一次。岸块表同时列原始次数、覆盖的独立地图数、加权次数及其占总岸长的比例。逐图中位数反映典型地图，合并比例反映随机抽中一个岸段时的分布。

`SHORE41`、`SHORE42` 分别报告在手工图和当前生成图中的出现次数和频率，沿用原有的生成频率。常规错位指标只计 `05/06/13/14/21/22/29/30`。相邻短块的间距与选择概率在遇到长块处重新起算。整条轮廓的宏观形状保留实际长块。

### 长岸块的实测轮廓

同一个 SHORE42 的两个干侧端口相距 `sqrt(45)` 格。温和剧场的画面包含一个突出的岬角，雪地画面在相同端口之间画了一条冰岸。直尺跨过两个端口会把整块错判为连续 6.708 格。SHORE41 同样有两种剧场图像。四张原生图各自保留投放次数，各自使用独立的内部岸线。

`TraceShoreLandmarks.py` 拼回原 TMP 的有效子格并应用对应剧场的地形调色板。温和岸以沙色和浅水的红绿通道差测量，雪岸以红通道区分雪地和蓝水。4 像素的高斯滤波消除碎冰、波纹和透明边缘的干扰。算法沿二维像素等值线追踪，选取同时接近原图两个接口的连通岸线，能够识别回折的岬角。真实水纹与拼图系统的干侧端口略有间距，仅在两端各 45 像素内平滑配准。最后在地图坐标按 0.35 格容差简化，量化到半格。输出的黄色线是逐像素轨迹，青色线是给生成器与审计器使用的折线，粉点是两端口。更换资源包后应重新采样并核对两张原图与叠线。

```powershell
python MapGenerator/Tools/TraceShoreLandmarks.py --temperate $temperateTiles --snow $snowTiles --palettes $isoPalettes --output $review --header MapGenerator/MapGenerator/MapGenShoreLandmarkSamples.inl
```

运行期使用同一组半格顶点检查同向长度、宏观轮廓并导出地形。检查会跨相邻图片合并同向段。长块的所有内部线段在语料导出中共用一个 `pieces` 条目，首尾仍为真实接口，不能把内部折点用作替换接口。新输出包含 `shore_landmark_geometry: 2`。对照旧图时，用新编译的 `TerrainConnectionCheck.exe` 对新旧原始 `.map` 或 `.yrm` 同时运行本节前面的 `ExtractCorpusContours.py` 命令。已有缓存会比较 checker 摘要并重提轮廓。分别输出到新目录即可保留历史结果。成功率、重试次数和首次落图时间仍取自原运行记录。

独立随机批次以 `generator-comparison/plan.json` 为抽样清单，保留同目录的 `batch.json` 和失败日志。生成组使用 CLI 实际导出并回读的地图，所有手工地图仍按同一份清单去重、加权。当前目录的 `generator-comparison/README.md` 记录 GUI 随机项、CLI 指纹和复跑过程。批次完成后，下列脚本依次整理六格敏感性、微观、宏观和总报告。尺寸复核在该批次目录执行 `size_check.py`，按预先选定的种子把长宽替换成手工地图尺寸。总报告的两列配对值只使用两种尺寸均成功的同一组种子。

```powershell
python MapGenerator/Tools/CompareCorpusShoreLimit.py $study
python MapGenerator/Tools/CompareCorpusMicro.py
python MapGenerator/Tools/CompareCorpusLandforms.py --size-check "$study/generator-comparison/size-check"
python MapGenerator/Tools/CompareRandomCorpus.py $study
python MapGenerator/Tools/CorpusShoreReport.py $study
```

沿链固定水在右侧，以端口方向判断直行、横向错位和左右直角。角间距是两角之间直行块的净长；相邻两个反向直角、中间净长至多 3 格，作为一处组合错位。连续直段的长度按真实端口累计，只在完整观察到的接头记录下一块的选择。手工图中的 6 格以上直岸仍可作为拼接观察样本，生成器沿用原有六格发布上限。详细分母、局部样本和每种原生岸块可在报告 `index.html` 查阅。
