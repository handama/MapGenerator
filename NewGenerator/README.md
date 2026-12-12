# MapGenerator 独立生成器 CLI

`NewGenerator.vcxproj` 是独立的 VS C++20 项目，输出 YRM。当前支持温和内陆的平地、闭合及开放陆崖、内部凹坑、多层高地、普通悬崖斜坡、河湖、普通水岸、浅水桥、同一水系内的分层水面、一至二阶瀑布、涉水悬崖和湖中岛。规划器先生成有向引导线，再按区域关系派生标高和水位。一个基座可承载多个上层高地，平行崖面可形成窄台阶。`--terrain-wave` 控制同一引导线上的实际走线。波动为 0 时优先用必要的一格折肩满足同向六格限制。共用选片读取 `滑块值 × 当地倍率`，样式侧移预算由 1 格线性增长至有效强度 100 的 8 格，再取整。陆崖倍率为 1。水岸倍率在原尺度上乘 1.30，湖岸与沿边盆地为 1.30 × 2/3。河岸按沿程断面全宽从 1 格的 0.13 到 10 格及以上的 0.65 线性插值。首铺按 10、15 和 20 格窗口评估近直线及近圆弧的程度。原生接片修复按局部净空、固定端口和原生足迹改线，可超过样式预算。

当前架构、实际阶段表、参数行为、美观规则和新旧河湖对照见 [独立地图生成器流程手册](../docs/独立地图生成器流程手册.md)。

在 MapGenerator 目录的 Visual Studio Developer PowerShell 中构建和运行。

```powershell
msbuild NewGenerator/NewGenerator.vcxproj /m /p:Configuration=Release /p:Platform=Win32

.\Release\NewGenerator\Win32\Release\NewGeneratorCli.exe `
  --ini '.\相关INI\temperatmd.ini' `
  --tiles '..\Release\MapGenerator-master\Tile资源\温和' `
  --width 200 --height 200 --seed 2829013388 --cliffs 100 --terrain-wave 50 `
  --connectivity 100 --slopes 80 `
  --out '.\Release\DryCliffsQA\dry.yrm' --stages '.\Release\DryCliffsQA'

python Tools/CheckTerrain.py Release/DryCliffsQA/dry.yrm --report Release/DryCliffsQA/audit.json
```

## 通用曲线避让回归

在 MapGenerator 目录运行以下命令。测试独立构建，输入只有区域、曲线、占位格和锁格。每个场景输出 `*-before.txt`、`*-after.txt` 和 `*-cells.tsv`，分别保存前后有向弧段、占位、传递深度与受阻格。用 `avoidance.png` 对照两侧形状。

```powershell
python -B NewGenerator/Tests/VerifyCurveAvoidance.py --out Release/TransportRewrite/step0/avoid-clean
python -B NewGenerator/Tests/DrawCurveAvoidance.py Release/TransportRewrite/step0/avoid-clean
```

## 从现有界面生成

分别编译独立 CLI 和 `Gui/MapGeneratorGUI.csproj` 的 Release 配置。启动 `Release/MapGeneratorGUI.exe`，在「生成器」中切换到「独立干崖」。界面使用完整参数调用 CLI，当前生效的是种子、尺寸、水量、悬崖密度、地形波动、连通性和斜坡。`--highways`、`--roads` 仅保留界面协议，数值不影响生成。预览由现有渲染器读取已导出的 YRM。

`--connectivity 0` 也可规划地面公路桥。小路选线前先选地面木桥及单跨高架木桥，实铺后仍可补充地面木桥。小路密度为零时，只要连通性允许，高架木桥仍能独立出现。对照 `wood-sites.tsv`、`high-wood-sites.tsv`、`planned-wood-trails.tsv`、`ground-bridge-stamps.state`、`bridge-access.tsv` 和 `bridge-huts.tsv` 核查选址、覆盖物、实际绕行及维修端。参见[交通系统计划](../docs/路径曲线、公路、小路与桥梁系统计划.md)与[快照说明](../docs/独立地图生成器流程手册.md)。

木桥两端在全图选线时分别登记。`planned-wood-trails.tsv` 的 `direct` 表示小路原生端口直连桥头，`nearby` 表示原生终止块只连来路，`independent` 表示该端没有小路。核对 `trail-goals.tsv` 中单岸目标时，另一端没有坐标。`VerifyTransport.py` 包括旧版 16 个直连端口和种子 167676062 的受阻桥头测试。`VerifyRoads.py` 核对终止块本体、方向、离岸距离及桥面端口，不把空地算作道路。

检查多层避让时，`road-room.tsv` 的 depth 为 0 表示占位直接引起的调整，正数表示由其他曲线传递的调整。横线表示仍贴着引导弧的格子。用 `VerifyTransport.py` 运行几何反例后，执行 `python -B NewGenerator/Tests/DrawCurveAvoidance.py <同一个输出目录>` 查看 `avoidance.png`。逐图对照 `*-before.txt`、`*-after.txt` 和 `*-cells.tsv`。 在整图快照目录执行 `python -B NewGenerator/Tests/DrawCurveAvoidance.py <种子目录> --focus X Y` 查看这个位置的原始弧、确认弧和实铺子格。坐标从 `road-room.tsv` 选取，窗口内要同时包含调整格和道路。

查看同一机位的温和实图和规划标注，给 `Tools/PreviewHarness/preview_render.py` 传入阶段目录的 `wood-trails.state`、`decks.state`、`roads.state` 中最后实际生成的文件，加 `--mode normal --png normal.png --road-plan-png plan.png --no-analysis`。框架图使用 `--mode framework` 并换输出名。标注读取同目录的阶段表。预览状态未包含维修小屋建筑，按 `bridge-huts.tsv` 和 YRM 核查。`VerifyRoads.py` 包含种子 7 和 12 的悬崖密度 100 整图，按实体路段和显式端口汇总 `summary.json`。

仅复核已有多层避让样本时，执行 `python -B NewGenerator/Tests/VerifyRoads.py --check-clearance-samples --out Release/TransportPhase5/banks4 --ini 相关INI/temperatmd.ini`。目标目录包含多个带水域、两项道路密度为 100 的 `seed-*` 阶段目录和各自的 `audit.json`，至少有一张图发生次生调整。脚本检查来自不同曲线的传递、确认标高、铺装次数和最终路面，把结果写入 `clearance-results.json`。此检查用于验收所选样本，不约束普通地图必须产生次生调整。

`--connectivity 0` 是 CLI 默认值。1 至 50 按比例从最大的干地标高区扩展通路。超过 50 时，规划器优先为主要陆崖的两侧安排坡口，51 档以上逐步加密。两侧各有至少 50 格 `LocalSize` 内连续同高干地时，登记一组连通目标。坡口自身的接边、踏面、落脚点与水桥自身的通行仍须合格。区域之间是否连通只在 YRM 回读后报告，不限制岸崖铺装或发布。斜坡参数控制坡口宽度，最窄型计 0，优先安排 10 格以内的坡口，每图最多补一个 11 或 12 格的连接坡口。

`--stages` 下的 `main-cliff-access.tsv` 保存规划目标，`ramp-seat-diagnostics.txt` 记录放不下的坡位。`walk-regions.tsv` 为每个终图步行分区给出编号、平格数、示例坐标与标高。`walking-connectivity.tsv` 逐对记录端点和所属分区。`connected` 表示同区，`disconnected` 表示异区，`endpoint-blocked` 表示原采样点不再可走，分区编号为 0。CLI 汇总中的 `major-components` 只统计至少 50 个平格的分区，`disconnected` 和 `blocked-endpoints` 都按目标对计数。

实体图幅 `W×H` 对应编辑器默认 `LocalSize=3,5,W-6,H-11`。实铺岸崖从超过 30 格的拟合直线跨度或圆弧弧长起检查。拟合容差从 30 至 125 格均匀增长，直线从 0.40 增至 1.80 格，圆弧从 0.32 增至 0.75 格，之后保持各自上限。整段拟合失败后仍会移动和缩短检查窗口，两侧连续的单调区段分别按自身长度判定。波动 0 至 100 都适用。`paving-retries.tsv` 记录需要重选的原生岸崖区间。独立 YRM 检查器的 `shore_macro_monotony` 和 `cliff_macro_monotony` 使用同一判定。

自动坡口的有效宽度取坡宽和所接管的格边数减六的较大值。连通性 50 及以下只选长度至多 10 格的坡口，51 至 100 逐步释放长坡配额。100 档长坡配额为原来的五分之二，总配额为原候选容量的三分之二，并保留已选中的连接坡口。每张图的有效宽度超过 15 格的坡口最多两个。显式指定的坡口也计入这两个名额。

`--cliffs 100` 按约占干地 31% 的目标规划结构高地。大型主体布局的目标约为干地的 50%。高地底部的实际占地只计一次。先按噪声和已有高地选定台地，再沿相交的河岸、湖岸或海岸确认涉水段。上层台地只使用裁切后仍有支撑的部分。贴边台地可以延伸到图外，裁切后的开放崖线沿原有接片流程铺到图边。选形时给两个图边出口留出各自的接片空间。

`--water 0` 是 CLI 默认值。水量沿用旧版分段的面积目标，实际面积取决于地图边界和岸线净空。低中水量由主河、合适的支流和闭合湖泊分配预算。高水量在封闭大湖、单边开口水域、含四角布置的沿边水域之间按条件选址。普通主河从图边出发，按流向在二维空间推进，按每处局部切向决定左右两条有向岸线及沿程河宽。中低水量允许主河提前收口在封闭湖盆内，两岸与湖盆合为同一条外岸。湖岸和普通悬崖使用同一个形状函数。河湖共用同一基准水位，沿可玩边界裁切之后校验河道连续性。普通水岸在首铺中应用六格同向限制和连续两块横移一格岸块的上限，砂滩随岸块一并提交。S41 和 S42 由原生模板自己的最小与最大沙地足迹决定覆盖，分别为 7–15 格和 11–26 格。选片先验算最小足迹，裸露的同高干地在填充后铺沙。同高原生岸块的干侧可覆盖沙地。普通坡面和不同标高的陆地不能直接接岸，水崖通过三端口过渡件与岸线接续。第二层只在有净空的格子延展。

普通崖坡沿引导线选址和绑定原弧。两翼可以同侧对齐或错位，宽度随可用崖线和实际占位选择。坡面支持起伏、90° 转角、180° 回转、270° 绕坡和 360° 绕坡。转角按途经真实踏面的累计转向读取。坡翼和双级坡面使用温和剧场的原生图块，坡口定稿时同时保留临近层级的崖脚或崖顶用地。用 `--ramp-moves <文件>` 可重放坡口偏移。每行写 `原入口X 原入口Y 位移X 位移Y`。规则矩形回归用 `117 74 0 10` 将坡口向高地内移 10 格，生成器保留原弧归属，在两个实际端口接回崖段。

坡口选好后，`--terrain-wave` 在确认占位前调整两翼之间的踏面。额外侧移预算从 0 档的 0 格线性增长至 100 档的 6 格，50 档为 3 格。允许已测出的原生踏面中线替换两翼之间的原弧区间，曲线两侧地表随之调整。实际侧移受原生坡型、用地和通行约束。两翼图块、崖线端口和原坡顶坡脚沿用选址结果。指定直坡的回放会保留两端方向，波动 0 可重放平直踏面。`ramp-courses.txt` 的 `tread-wave` 记录实际采用的中段偏移。

坡面纵向仍跨四级标高。波动 0 沿用连续四级坡面。每个中间标高沿坡宽每隔 3 格独立取样，样点之间线性插值。同一层不同位置的平段可以有不同进深，100 档可多出 0 至 3 格，中间档按波动缩放后取整。平段向固定坡翼和落脚点收窄，候选仍核对共边顶点、实际足迹和 `LocalSize` 内的上下坡路线。

`--straight-ramps <文件>` 可重放显式规划的原生直坡。每行依次写轮廓编号、原切口首末边序号、朝外方向、实际入口 X 和 Y、坡面宽度。按 `raw-guides.txt` 从 0 开始编号，回接实际坡口后定型两侧崖线并更新序号。朝外方向按上、右、下、左记为 0、1、2、3。斜线回归用 `0 162 189 0 156 124 9` 固定实际直坡，原切口两端位于不同的 Y 坐标，坡翼都固定在 Y=124。指定宽度 10 至 12 时从原切口两端构造平行坡，保留两翼的法向错位。接线为两个端口各算一段投影窗口。`--ramp-moves` 在引导线定型后施加偏移。

记录末尾可写 `parallel`，用原切口的两个端口确定原生平行坡的错位量。窄坡回放用 `0 85 96 0 95 104 4 parallel` 明确指定原坡，再用 `--ramp-moves` 对已指定的坡口施加偏移。

独立 CLI 可以在当前工程树内自动找到温和素材。若随 GUI 放到其他目录，可将 `NewGeneratorCli.exe` 放在 GUI 同一目录，将 `temperatmd.ini` 放在 `NewGeneratorAssets` 下，将解包的温和 `cliff*.tem`、`ramp*.tem`、`slope*.tem`、`shore*.tem`、`water09.tem` 和 `green01.tem` 放在 `NewGeneratorAssets/tiles` 下。独立使用时也可明确传入 `--ini` 和 `--tiles`。

## 生成顺序和阶段快照

从 `Main.cpp` 的 `TerrainGeneration::Generate` 可顺序读到每个阶段。`water-plan` 生成水域引导线，`plan-waterfalls` 划分上游河段与台地，`plan-guides` 完成台地选形、融合和岸崖重组，`region-levels` 提供标高和水域查询。`road-plan` 预留。`plan-ramps` 选择并定型坡位，`plan-water-bridges` 安排原生浅水桥，随后预留地面桥与高架桥规划阶段。`confirm-structure` 确认各固定件的原弧、端口与占位。`stage-key-terrain` 登记固定原生子格。`solve-contours` 按曲线、端口和足迹选择原生接片，交接实铺边界。`fill-structure-surface` 根据闭合边界和两侧属性写出普通地表，随后叠加原生结构并检查固定件。`commit-structure` 一次交接结果，候选 YRM 通过回读后，`report-connectivity` 统计终图分区，随后发布。 [流程手册](../docs/独立地图生成器流程手册.md#实际执行顺序)

`--stages` 输出真实执行的 `pipeline.tsv`。`unimplemented` 表示预留阶段，`skipped` 表示本轮没有相应结构。`raw-guides.txt` 和 `guides.txt` 分别保存定型前后的陆崖引导线。岸线在 `water-plan` 初步定型并据此计算预留，`original-shores.txt` 保存切段前的岸线，`shore-guides.txt`、`shore-owners.tsv` 和 `water-regions.tsv` 保存定型岸线、水域归属及河道沿程。`finalize-guides` 验收全部引导线的 30 格走势约束，随后才选坡和确认结构。`planned-water.tsv` 与 `height.state` 是规划区域查询的调试快照，`paved-water.tsv` 是实际岸线闭合后填出的水面。`confirmed-contours.txt` 和 `confirmed-ramps.txt` 保存确认数据，`ramp-stamps.state` 预览已登记的固定件。`contours.txt`、`ramps.txt` 和 `cliffs.state` 记录实际接线、坡口区间及首铺子格，`paving-owners.tsv` 记录各结构子格所属的原弧，`ramp-courses.txt` 记录坡面的累计转向、两翼错位和步行路线。`--heightfield` 可导入冻结高程用例作为初始引导，首行为宽和高，每个后续记录为 `x y level`。

`plan-ramps-unfilled.state` 与 `plan-water-bridges-unfilled.state` 记录选址后的空白地块工作区。`ramp-stamps.state` 和 `water-bridge-stamps.state` 保存已锁定的固定件。`native-paving.state` 保存固定件与原生岸崖，`native-paving-contours.txt` 保存实铺边界。`region-fill.state` 和 `region-fill-water.tsv` 保存叠加原生结构前的首次填充。

`planned-ramps.txt` 保存偏移和踏面塑形前选中的坡位与原弧区间。规划阶段把偏移后的实际端口接回所属弧段，并在接受新踏面时同步更新分区曲线和派生标高。`confirmed-ramps.txt` 的区间索引指向 `confirmed-contours.txt` 中已回接的固定段，两端与登记原生坡翼的端口一致。

`relief-regions.tsv` 保存曲线定型前各台地的实际图内面积、父区域及合并来源数。`water-regions.tsv` 的 `contains-lake` 表示水域包含湖盆，带中线的水域可同时含湖盆和支流。`water-regions.tsv` 的 `lake-mouths` 记录主河在湖内的终点。`river-branches.tsv` 继续记录支流汇入点和沿程。偏移回归在确认曲线上核对接线范围，在 `paving-draft-contours.txt` 和 `paving-draft-ramps.txt` 对账受保护的固定段，再用 YRM 回读验证实际端口和通行。`native-curve-timings.tsv` 分条记录各曲线的实际耗时和结果。

`WaterBridge` 在 `plan-water-bridges` 中规划。候选取河道原本的窄处，露水宽度扣除两侧岸片的湿侧后最多一格。连通性决定候选采样比例。过桥走五格，同一对落脚点在 `LocalSize` 内须节省超过 15 格，或原本无法互达。桥体用两个绑定的岸线区间和四个真实端口接入，原生选片与波动统一在 `solve-contours` 执行。陆侧两个窄端按普通砂滩的宽度规则铺一层或两层 `GreenTile`。`water-bridge-sites.tsv` 记录通过几何接线和通行检查的桥位，`confirmed-water-bridges.tsv` 与 `water-bridges.tsv` 分别记录确认和实铺的两岸区间。

`TerrainRules/CliffRules.cpp` 包含陆崖及 42 种原生水岸端口。有效子格、相对标高和材质从剧场素材读取。普通岸崖、`SHORE41`、`SHORE42` 和局部回撤使用同一个原生端口搜索和 `TraceNativeArc()`。选片依据引导线、原生接边和真实足迹。首铺闭合后才从曲线两侧写出水面和标高。 [原生端口出处](../MapGenerator/MapGenConnections.h)

`ramp-layout.state` 和 `ramp-layout-contours.txt` 在坡口选址前记录派生标高及实际候选轮廓，供失败时回看。主要陆崖缺坡时，日志依次列出候选的水域净空、占位、间距、主平地和坡宽筛选结果。

必要坡口先调查各区域对的实际候选，再为缺少通路的区域对安排可编辑净空。候选足迹提交给 `ContourEditor`，相邻曲线按局部范围腾位，所属原弧接到两个实际端口。确认前从两侧同高干地扣除候选坡面占格，再检查落脚点是否仍能走到区域内部。`ramp-clearance.tsv` 记录已采用的坡口实体净空。放不下坡口时保留诊断，其他区域继续选址。`paving-wave.tsv` 记录每条岸崖实际采用的波动档和跨转折段数，`paving-style.tsv` 记录实铺线的 10、15、20 格窗口以及近直线、近圆弧数量。`paving-retries.tsv` 用曲线编号、坐标、动作和原生原因记录局部接片和候选被拒绝的原因。`timings.tsv` 和 `paving-timings.tsv` 分别记录生成各阶段及首铺各部分的耗时。

湖面和普通台地用 `NoiseRegion::SelectLandform` 选形并提取轮廓。`TerrainCurve::PrepareCourse()` 通过 `ContourEditor` 提出候选走线与区域查询的变化，并给相邻曲线留出原生接片空间。陆崖、湖岸和河岸的 `Pave()` 调用同一个私有成员 `SelectTiles()` 搜索原生接片。`BoundaryProfile` 和图块目录提供图块族、子格适配和样式约束。选片按半格步长比较实际端口的弯折结构，历史跨相邻区间并考虑闭环接缝。受阻窗口可以在原端口之间改线，或和相邻临时窗口合并重选。地表侧别沿实际能够承载边界的原生边传播，未通过验算的局部改线及占格随窗口撤回。接片只核对固定件所需的局部通行，不读取区域连通目标。首铺失败保存 `failed-paving.state`、`failed-paving-contours.txt` 和 `failed-paving-water.tsv` 工作稿。

实铺因宏观走势超限被拒绝时，`blocked-macro-reach.tsv` 保存量测起止点、长度和实际原生端口链，`blocked-macro-reach.state` 保存当次原生图块快照。

原生相邻端口索引仅向 `TerrainCurve` 开放。已搜索的端口链通过 `NativeBoundaryChain` 交给公共窗口投影。日志中的 `project-native-arc`、`project-native-window` 记录普通弧段和大岸片采用的实际边界。`python -B NewGenerator/Tests/VerifyCurveArchitecture.py` 运行调用顺序检查和 MSVC 正反例。`VerifyBoundaryFill.py` 对现有阶段目录做独立判侧，并将填充快照、原生帧和 YRM 逐格对账。

可同时传入多个包含 `map.yrm` 的阶段目录。完整跨侧验证同时选择一张干崖图和一张水岸图，并带 `--require-change height --require-change water --require-change native-face`。 [填充检查入口](Tests/VerifyBoundaryFill.py) · [架构审查证据](../docs/独立生成器架构审查.md)

`Tests/VerifyDryCliffs.py` 通过 CLI 运行回归。多层矩形用同一引导线验证波动 0、25、50、75、100，量测连续十格的平均法向偏离，并核对外环在高波动下近直线和近圆弧窗口的比例是否下降。另一个矩形仅布置一个坡口，分别检查原位和偏移 2、4、6、8、10 格的首铺接线。斜向开放引导线验证 12 格宽的错位坡口及其双轴位移 `(-1,+3)`、固定在同一轴线上的 9 格宽原生直坡，以及窄错位坡移 `(+2,-2)` 后在原窗口内回接。传入 `--checker Tools/CheckTerrain.py` 可核实整张 YRM、实际坡口接口和通行。检查器在测试端与生成程序分开构建和调用。 [检查器构建说明](../Tools/BuildConnectionCheck.ps1)

`--wave-matrix` 运行六张温和 `200×200` 整图。悬崖密度固定 100，分别用水量 11、40、90 比较波动 0 和 100。每对使用相同的原始引导线、区域查询和坡位，确认端口保持一致。踏面变形可以改变两翼之间的确认弧线和标高。`paving-wave.tsv` 记录滑块档位及各曲线原引导段取到的倍率范围。100 档陆崖按近直线和近圆弧窗口合计占比验收。水量 11、90 须低于 50%，水量 40 允许接近 50%，上限为 52%。水岸按同一窗口单独报数，并核对实铺后的湿格确实变化。

`Tests/VerifyWater.py` 用六份固定参数验证单湖、主河及湖泊、水崖共存，以及封闭大湖、单边开口和四角三个高水量布局。回归检查主河内段的河弯、远离汇流点的河宽变化、湿区连通、高水量面积及图边位置、两侧归属、原生子格、连续横移块上限、同一工作稿的写入顺序和独立 YRM 审计，并核对开启和关闭快照时的 GUI 协议成品一致。

`--case river-lake-junction` 重放 `3080203334`。同一个水域需包含主河、湖盆和支流，并在规划与实铺阶段保持连通。

`--case shore-edge` 重放 `4045306554`，核对两条贴边窄岸并入水面以及两种原生大水岸实铺。`beach-widths.tsv` 保存普通 `GreenTile` 砂滩的实铺宽度和格子位置。测试在首铺子格中核对一格与两格宽的砂滩、相同宽度最多连续六格及闭环接缝。

`--case ramp-clearance` 重放 `1490420960`，核对放坡前的崖线、避让范围内的确认标高和实际通路。干崖回归另用 49 格和 50 格两座独立台地核对 `LocalSize` 面积门槛。

`--case unclosable-island` 重放 `871115102`，核对河流连通、实际岸线和独立 YRM 回读。旧版 3×3 小岛由 `RunJunctionFixtures.py` 回放原始岸线，按实铺闭环逐边检查两侧归属，允许岛心是普通沙地。

`--case tiered-river` 重放 `0005-seed-4223251917`。在规划和闭合填充两阶段，分别沿两段长度至少 100 格边的对岸水崖穿过同一连续河面，检查至少 10 条横断面两岸都依次升到标高 4、8、12。水域回归按实际 YRM、原生子格与完整坡面路线重建步行分区，对照分区面积和每组连通结果。

`--case wet-massif` 重放 `0026-seed-1668541573`，检查共享同一来源的两块三层高地、多条河流、四个方向的过渡和长涉水段。`--case wet-edge-access` 重放 `0007-seed-2485947920`，检查临图边的涉水高地、坡口通行和实铺干湿侧。

`--case ramp-approach` 重放 `2067596155`，检查原生坡面落位后仍能走通原冻结两端 `(219,94)` 与 `(193,116)`。

`--case water-bridge-clearance-y` 保留 `197656849` 的原桥位 `(28,152)`，核对落脚格 `(29,156)` 从确认到实铺保持干地，并在 YRM 回读中核对五格过桥和同一落脚对的绕路收益。

可追加 `--case batch-0001 --case batch-0002 --case batch-0003 --case batch-0004 --case batch-0005` 复查原批次的失败岸线、近直河段、100 档结构高地覆盖、图边崖口和自动坡宽。

```powershell
python -B NewGenerator/Tests/VerifyWater.py `
  --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini './相关INI/temperatmd.ini' --tiles '../Release/MapGenerator-master/Tile资源/温和' `
  --checker Tools/CheckTerrain.py --out Release/CurveWaterQA
```

## 瀑布与涉水悬崖回归

以本目录的上级为工作目录。普通 CLI 沿用已有参数，密度为零时不生成瀑布。`--stages` 下的 `junction-ports.tsv` 每个瀑布有六行，每个涉水过渡块有三行。用 `junction-arcs.tsv` 追溯原弧，`junction-frames.tsv` 对照 TMP，`junction-seams.tsv` 核对闭合关系。`junction-stamps.state` 只包含登记后的固定件。

先构建 Win32 Release。下列定向测试链接同一批 Release 对象，仅替换上游几何输入，覆盖四种瀑布方向、分层水面、双岸河谷、多次入湖和冻结河中岛。后两张图使用正式 CLI，要求确认计划相同，并分别核对回读和波动。

```powershell
$assets = @('--ini', './相关INI/temperatmd.ini', '--tiles', '../Release/MapGenerator-master/Tile资源/温和')
python -B NewGenerator/Tests/VerifyCurveArchitecture.py
python -B NewGenerator/Tests/RunJunctionFixtures.py @assets --out Release/JunctionQA/geometry
foreach ($wave in 0,100) {
    $dir = "Release/JunctionQA/wave-$wave"
    New-Item -ItemType Directory -Force $dir | Out-Null
    & ./Release/NewGenerator/Win32/Release/NewGeneratorCli.exe @assets --seed 2 --width 200 --height 200 --water 36 --cliffs 100 --connectivity 0 --terrain-wave $wave --out "$dir/map.yrm" --stages $dir
    if ($LASTEXITCODE) { throw "generation failed at wave $wave" }
    python -B Tools/CheckTerrain.py "$dir/map.yrm" --report "$dir/audit.json"
    if ($LASTEXITCODE) { throw "audit failed at wave $wave" }
}
python -B NewGenerator/Tests/VerifyJunctions.py @assets --falls 1 --transitions 2 --compare-wave Release/JunctionQA/wave-0 Release/JunctionQA/wave-100
```

`paved-water.tsv` 以 `level` 记录连续水域的水位，`frame-level` 记录实际子格标高。`water-regions.tsv` 的 `system` 只标识同一水系。舰船是否可达需要独立判断。

## 紧贴多层崖与湖中岛回归

从本目录的上一级执行。普通生成沿用悬崖密度、水量、波动、坡口及连通性参数。密度为 0 时允许平岛。大湖可以有多个岛，空间不足时保留原水面。

```powershell
$assets = @('--ini', './相关INI/temperatmd.ini', '--tiles', '../Release/MapGenerator-master/Tile资源/温和')
$cli = './Release/NewGenerator/Win32/Release/NewGeneratorCli.exe'
python -B NewGenerator/Tests/VerifyLakeIslands.py @assets --cli $cli --out Release/IslandQA/maps
python -B NewGenerator/Tests/VerifyWater.py @assets --cli $cli --checker Tools/CheckTerrain.py --out Release/IslandQA/water --case tiered-river --case wet-massif
python -B NewGenerator/Tests/RunJunctionFixtures.py @assets --out Release/IslandQA/geometry --case upper-lake --case tiers-lake
```

`VerifyLakeIslands.py` 省略 `--cli` 可复核原输出。用 `--case flat`、`rim`、`inner`、`mixed`、`multi`、`bays` 单独检查平岛、整圈水崖岛、内台地、混合岛、同湖双岛、双湾低地。一起指定 `--case wave0 --case wave100` 比对原环、临水接口、坡口计划和实铺变化。追加 `--case small --case tiny --case varied` 可定向复核小平岛、小水崖岛与同湖大小岛，检查面积预算、三个样本中小岛实铺面积为 80 至 150 格，以及同湖岛屿的面积差异。岛屿以实际干地分量及四周所属水域识别。阶段文件 `island-sites.tsv`、`lake-islands.tsv`、`island-rims.txt` 分别记录送审候选、通过的规划和原环。原有水系内环继续保留。

`tiered-river` 对实铺三层陆崖同时检查间距 2、2 和 4、4 的横断面，另要求同向相邻两层间距 2 格的连续段超过 14 格。`wet-massif` 核对合流湖盆内的独立水崖环及两条河的开放水崖。`upper-lake` 使用冻结的标高 4 湖面和支撑台地，`tiers-lake` 使用双阶瀑布旁的独立湖泊。两者都通过真实入口运行后续阶段。
