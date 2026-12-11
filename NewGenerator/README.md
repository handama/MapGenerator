# MapGenerator 独立生成器 CLI

`NewGenerator.vcxproj` 是独立的 VS C++20 项目，输出 YRM。当前支持温和内陆的平地、闭合及开放陆崖、内部凹坑、多层高地、普通悬崖斜坡，以及同一基准面的河流、湖泊和普通水岸。规划器先生成有向引导线，再按区域关系派生标高和水位。一个基座可承载多个上层高地，平行崖面可形成窄台阶。`--terrain-wave` 控制同一引导线上的实际走线。波动为 0 时优先用必要的一格折肩满足同向六格限制。共用选片读取 `滑块值 × 当地倍率`，样式侧移预算由 1 格线性增长至有效强度 100 的 8 格，再取整。陆崖倍率为 1。水岸倍率在原尺度上乘 1.30，湖岸与沿边盆地为 1.30 × 2/3。河岸按沿程断面全宽从 1 格的 0.13 到 10 格及以上的 0.65 线性插值。首铺按 10、15 和 20 格窗口评估近直线及近圆弧的程度。原生接片修复按局部净空、固定端口和地表约束改线，可超过样式预算。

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

## 从现有界面生成

分别编译独立 CLI 和 `Gui/MapGeneratorGUI.csproj` 的 Release 配置。启动 `Release/MapGeneratorGUI.exe`，在「生成器」中切换到「独立干崖」。界面使用完整参数调用 CLI，当前生效的是种子、尺寸、水量、悬崖密度、地形波动、连通性和斜坡。预览由现有渲染器读取已导出的 YRM。

`--connectivity 0` 是 CLI 默认值，适合生成无坡口的陆崖。1 至 50 按比例从最大的干地标高区扩展通路。超过 50 时，主要陆崖的两侧都必须有实际步行路径。主要陆崖两侧各有至少 50 格连续同高干地。区域面积、坡脚与每一格踏面都按实际标高和坡型投影到 YRM 的 `LocalSize` 后参与连通。51 档先满足必要通路，更高档位逐步增加坡口。`--slopes` 调整坡口宽度的分布。最窄坡口计 0，自动优先安排 10 格以内的坡口。必需连通确有需要时每图最多补一个 11 或 12 格的坡口。规划器锁定实际坡口和落脚点。曲线塑形和原生选片按 `main-cliff-access.tsv` 检查必要点对在 `LocalSize` 内是否仍可达；有替代路线时可以占用已有路径上的格子。首铺完成后按实际地表再核对。

实体图幅 `W×H` 对应编辑器默认 `LocalSize=3,5,W-6,H-11`。实铺岸崖从超过 30 格的拟合直线跨度或圆弧弧长起检查。拟合容差从 30 至 125 格均匀增长，直线从 0.40 增至 1.80 格，圆弧从 0.32 增至 0.75 格，之后保持各自上限。整段拟合失败后仍会移动和缩短检查窗口，两侧连续的单调区段分别按自身长度判定。波动 0 至 100 都适用。`paving-retries.tsv` 记录需要重选的原生岸崖区间。独立 YRM 检查器的 `shore_macro_monotony` 和 `cliff_macro_monotony` 使用同一判定。

自动坡口的有效宽度取坡宽和所接管的格边数减六的较大值。连通性 50 及以下只选长度至多 10 格的坡口，51 至 100 逐步释放长坡配额。100 档长坡配额为原来的五分之二，总配额为原候选容量的三分之二，并保证必要通路。每张图的有效宽度超过 15 格的坡口最多两个。显式指定的坡口也计入这两个名额。

`--cliffs 100` 按约占干地 31% 的目标规划结构高地。高地底部的实际占地只计一次，河岸净空和已有高地限制可落位的范围。贴边台地可以延伸到图外，裁切后的开放崖线沿原有接片流程铺到图边。选形时给两个图边出口留出各自的接片空间。

`--water 0` 是 CLI 默认值。水量沿用旧版分段的面积目标，实际面积取决于地图边界和岸线净空。低中水量由主河、合适的支流和闭合湖泊分配预算。高水量在封闭大湖、单边开口水域、含四角布置的沿边水域之间按条件选址。普通主河从图边出发，按流向在二维空间推进，按每处局部切向决定左右两条有向岸线及沿程河宽。中低水量允许主河提前收口在封闭湖盆内，两岸与湖盆合为同一条外岸。湖岸和普通悬崖使用同一个形状函数。河湖共用同一基准水位，沿可玩边界裁切之后校验河道连续性。普通水岸在首铺中应用六格同向限制和连续两块横移一格岸块的上限，砂滩随岸块一并提交。S41 和 S42 由原生模板自己的最小与最大沙地足迹决定覆盖，分别为 7–15 格和 11–26 格。选片先验算最小足迹，裸露的同高干地在填充后铺沙。同高原生岸块的干侧可覆盖沙地，悬崖、坡面及不同标高不能直接接岸。第二层只在有净空的格子延展。

普通崖坡沿引导线选址和绑定原弧。两翼可以同侧对齐或错位，宽度随可用崖线和实际占位选择。坡面支持起伏、90° 转角、180° 回转、270° 绕坡和 360° 绕坡。转角按途经真实踏面的累计转向读取。坡翼和双级坡面使用温和剧场的原生图块，坡口定稿时同时保留临近层级的崖脚或崖顶用地。用 `--ramp-moves <文件>` 可重放坡口偏移。每行写 `原入口X 原入口Y 位移X 位移Y`。规则矩形回归用 `117 74 0 10` 将坡口向高地内移 10 格，生成器保留原弧归属，在两个实际端口接回崖段。

坡口选好后，`--terrain-wave` 在确认占位前调整两翼之间的踏面。额外侧移预算从 0 档的 0 格线性增长至 100 档的 6 格，50 档为 3 格。允许已测出的原生踏面中线替换两翼之间的原弧区间，曲线两侧地表随之调整。实际侧移受原生坡型、用地和通行约束。两翼图块、崖线端口和原坡顶坡脚沿用选址结果。指定直坡的回放会保留两端方向，波动 0 可重放平直踏面。`ramp-courses.txt` 的 `tread-wave` 记录实际采用的中段偏移。

坡面纵向仍跨四级标高。波动 0 沿用连续四级坡面。每个中间标高沿坡宽每隔 3 格独立取样，样点之间线性插值。同一层不同位置的平段可以有不同进深，100 档可多出 0 至 3 格，中间档按波动缩放后取整。平段向固定坡翼和落脚点收窄，候选仍核对共边顶点、实际足迹和 `LocalSize` 内的上下坡路线。

`--straight-ramps <文件>` 可重放显式规划的原生直坡。每行依次写轮廓编号、原切口首末边序号、朝外方向、实际入口 X 和 Y、坡面宽度。按 `raw-guides.txt` 从 0 开始编号，回接实际坡口后定型两侧崖线并更新序号。朝外方向按上、右、下、左记为 0、1、2、3。斜线回归用 `0 162 189 0 156 124 9` 固定实际直坡，原切口两端位于不同的 Y 坐标，坡翼都固定在 Y=124。指定宽度 10 至 12 时从原切口两端构造平行坡，保留两翼的法向错位。接线为两个端口各算一段投影窗口。`--ramp-moves` 在引导线定型后施加偏移。

记录末尾可写 `parallel`，用原切口的两个端口确定原生平行坡的错位量。窄坡回放用 `0 85 96 0 95 104 4 parallel` 明确指定原坡，再用 `--ramp-moves` 对已指定的坡口施加偏移。

独立 CLI 可以在当前工程树内自动找到温和素材。若随 GUI 放到其他目录，可将 `NewGeneratorCli.exe` 放在 GUI 同一目录，将 `temperatmd.ini` 放在 `NewGeneratorAssets` 下，将解包的温和 `cliff*.tem`、`ramp*.tem`、`slope*.tem`、`shore*.tem`、`water09.tem` 和 `green01.tem` 放在 `NewGeneratorAssets/tiles` 下。独立使用时也可明确传入 `--ini` 和 `--tiles`。

## 生成顺序和阶段快照

从 `Main.cpp` 的 `Generate` 可顺序读到每个阶段。`water-plan` 和 `plan-guides` 先规划有向引导线和区域，`region-levels` 提供标高与水域查询供坡口选址。确认原弧、实际端口和占位后，工作稿登记坡面与坡翼的精确子格。曲线在各自保留弧上找到距实际端口最近的点，再按离线距离确定起接位置。`solve-contours` 把定稿曲线和端口交给同一个原生接片入口，并逐段记录实际边界。统一闭合填充读取曲线实例的两侧定义。陆崖高侧填高四级的默认地表，水岸湿侧填剧场第 9 号水块。完成区域填充后，单独叠加坡面并验收实际通行。`commit-structure` 一次提交，候选 YRM 回读通过后发布。 [独立重建计划的生成顺序](../docs/地图生成器独立重建计划书.md#2-新生成顺序) · [后续变更验收](../docs/地图生成器独立重建计划书.md#后续变更验收)

`--stages` 输出真实执行的 `pipeline.tsv`。`unimplemented` 表示预留阶段，`skipped` 表示本轮没有相应结构。`raw-guides.txt` 和 `guides.txt` 分别保存定型前后的陆崖引导线。岸线在 `water-plan` 定型并据此计算预留，`shore-guides.txt`、`shore-owners.tsv` 和 `water-regions.tsv` 保存定型岸线、水域归属及河道沿程。`finalize-guides` 验收全部引导线的 30 格走势约束，随后才选坡和确认结构。`planned-water.tsv` 与 `height.state` 是规划区域查询的调试快照，`paved-water.tsv` 是实际岸线闭合后填出的水面。`confirmed-contours.txt` 和 `confirmed-ramps.txt` 保存确认数据，`ramp-stamps.state` 预览已登记的固定件。`contours.txt`、`ramps.txt` 和 `cliffs.state` 记录实际接线、坡口区间及首铺子格，`paving-owners.tsv` 记录各结构子格所属的原弧，`ramp-courses.txt` 记录坡面的累计转向、两翼错位和步行路线。`--heightfield` 可导入冻结高程用例作为初始引导，首行为宽和高，每个后续记录为 `x y level`。

`plan-ramps-unfilled.state` 和 `plan-water-bridges-unfilled.state` 从两个选址阶段结束时的地块工作区导出，图块、子格、标高及坡型全为零。选址前后通过运行时断言确认地表仍未填充。随后 `ramp-stamps.state` 和 `water-bridge-stamps.state` 只保存登记后的固定件。借助 `confirmed-contours.txt`、`confirmed-ramps.txt`、`confirmed-shore-guides.txt` 和 `confirmed-water-bridges.tsv` 可在地块快照上叠画引导线与选址标记。

`relief-regions.tsv` 保存曲线定型前各台地的实际图内面积、父区域及合并来源数。`water-regions.tsv` 的 `contains-lake` 表示水域包含湖盆，带中线的水域可同时含湖盆和支流。`water-regions.tsv` 的 `lake-mouths` 记录主河在湖内的终点。`river-branches.tsv` 继续记录支流汇入点和沿程。`paving-draft-contours.txt` 和 `paving-draft-ramps.txt` 保存选片前已经接好端口的工作曲线及切口。偏移回归用它们测接线范围，再用 YRM 回读验证实际端口和通行。`native-curve-timings.tsv` 分条记录同一铺装工作稿里的曲线耗时和结果。

`WaterBridge` 在 `plan-water-bridges` 中规划。候选取河道原本的窄处，露水宽度扣除两侧岸片的湿侧后最多一格。连通性决定候选采样比例。过桥走五格，同一对落脚点在 `LocalSize` 内须节省超过 15 格，或原本无法互达。桥体用两个绑定的岸线区间和四个真实端口接入，原生选片与波动统一在 `solve-contours` 执行。陆侧两个窄端按普通砂滩的宽度规则铺一层或两层 `GreenTile`。`water-bridge-sites.tsv` 记录通过几何接线和通行检查的桥位，`confirmed-water-bridges.tsv` 与 `water-bridges.tsv` 分别记录确认和实铺的两岸区间。

`TerrainRules/CliffRules.cpp` 包含陆崖及 42 种原生水岸端口。有效子格、相对标高和材质从剧场素材读取。普通岸崖、`SHORE41`、`SHORE42` 和局部回撤使用同一个原生端口搜索和 `TraceNativeArc()`。选片依据引导线、原生接边和真实足迹。首铺闭合后才从曲线两侧写出水面和标高。 [原生端口出处](../MapGenerator/MapGenConnections.h)

`ramp-layout.state` 和 `ramp-layout-contours.txt` 在坡口选址前记录派生标高及实际候选轮廓，供失败时回看。主要陆崖缺坡时，日志依次列出候选的水域净空、占位、间距、主平地和坡宽筛选结果。

必要坡口先调查各区域对的实际候选，再为缺少通路的区域对安排可编辑净空。候选足迹提交给 `ContourEditor`，相邻曲线按局部范围腾位，所属原弧接到两个实际端口。确认前从两侧同高干地扣除候选坡面占格，再检查落脚点是否仍能走到区域内部。`ramp-clearance.tsv` 记录已采用的避让范围。`paving-wave.tsv` 记录每条岸崖实际采用的波动档和跨转折段数，`paving-style.tsv` 记录实铺线的 10、15、20 格窗口以及近直线、近圆弧数量。`paving-retries.tsv` 用曲线编号、坐标、动作和原生原因记录局部接片和候选被拒绝的原因。`timings.tsv` 和 `paving-timings.tsv` 分别记录生成各阶段及首铺各部分的耗时。

湖面和普通台地用 `NoiseRegion::SelectLandform` 选形并提取轮廓。`TerrainCurve::PrepareCourse()` 通过 `ContourEditor` 提出候选走线和对应地表，并给相邻曲线留出原生接片空间。陆崖、湖岸和河岸的 `Pave()` 调用同一个私有成员 `SelectTiles()` 搜索原生接片。`BoundaryProfile` 和图块目录提供图块族、子格适配和样式约束。选片按半格步长比较实际端口的弯折结构，历史跨相邻区间并考虑闭环接缝。受阻窗口可以在原端口之间改线，或和相邻临时窗口合并重选。地表侧别沿实际能够承载边界的原生边传播，未通过验算的局部改线及占格随窗口撤回。必要通行在局部候选验收时检查，整图成形后再次验算。首铺失败保存 `failed-paving.state`、`failed-paving-contours.txt` 和 `failed-paving-water.tsv` 工作稿。

实铺因宏观走势超限被拒绝时，`blocked-macro-reach.tsv` 保存量测起止点、长度和实际原生端口链，`blocked-macro-reach.state` 保存当次原生图块快照。

原生相邻端口索引仅向 `TerrainCurve` 开放。已搜索的端口链通过 `NativeBoundaryChain` 交给公共窗口投影。日志中的 `project-native-arc`、`project-native-window` 记录普通弧段和大岸片采用的实际边界。`python -B NewGenerator/Tests/VerifyCurveArchitecture.py` 检查选片入口与填充顺序，并用第二搜索入口、按地形类型分叉和预涂格网的反例验证约束。岸崖和水系行为回归均先执行这项检查。

`Tests/VerifyDryCliffs.py` 通过 CLI 运行回归。多层矩形用同一引导线验证波动 0、25、50、75、100，量测连续十格的平均法向偏离，并核对外环在高波动下近直线和近圆弧窗口的比例是否下降。另一个矩形仅布置一个坡口，分别检查原位和偏移 2、4、6、8、10 格的首铺接线。斜向开放引导线验证 12 格宽的错位坡口及其双轴位移 `(-1,+3)`、固定在同一轴线上的 9 格宽原生直坡，以及窄错位坡移 `(+2,-2)` 后在原窗口内回接。传入 `--checker Tools/CheckTerrain.py` 可核实整张 YRM、实际坡口接口和通行。检查器在测试端与生成程序分开构建和调用。 [检查器构建说明](../Tools/BuildConnectionCheck.ps1)

`--wave-matrix` 运行六张温和 `200×200` 整图。悬崖密度固定 100，分别用水量 11、40、90 比较波动 0 和 100。每对保留相同的引导线、标高、岸线和确认坡口。`paving-wave.tsv` 记录滑块档位及各曲线原引导段取到的倍率范围。每张 100 档陆崖的近直线和近圆弧窗口合计须低于 50%。水岸按同一窗口单独报数，并核对实铺后的湿格确实变化。

`Tests/VerifyWater.py` 用六份固定参数验证单湖、主河及湖泊、水崖共存，以及封闭大湖、单边开口和四角三个高水量布局。回归检查主河内段的河弯、远离汇流点的河宽变化、湿区连通、高水量面积及图边位置、两侧归属、原生子格、连续横移块上限、同一工作稿的写入顺序和独立 YRM 审计，并核对开启和关闭快照时的 GUI 协议成品一致。

`--case river-lake-junction` 重放 `3080203334`。同一个水域需包含主河、湖盆和支流，并在规划与实铺阶段保持连通。

`--case shore-edge` 重放 `4045306554`，核对两条贴边窄岸并入水面以及两种原生大水岸实铺。`beach-widths.tsv` 保存普通 `GreenTile` 砂滩的实铺宽度和格子位置。测试在首铺子格中核对一格与两格宽的砂滩、相同宽度最多连续六格及闭环接缝。

`--case ramp-clearance` 重放 `1490420960`，核对放坡前的崖线、避让范围内的确认标高和实际通路。干崖回归另用 49 格和 50 格两座独立台地核对 `LocalSize` 面积门槛。

`--case unclosable-island` 重放 `871115102`，核对无法原生闭合的 3×3 河中小岛全部归回原水域、河流保持连通，并完成独立 YRM 回读。

`--case ramp-approach` 重放 `2067596155`，检查原生坡面落位后仍能走通原冻结两端 `(219,94)` 与 `(193,116)`。

`--case water-bridge-clearance-y` 保留 `197656849` 的原桥位 `(28,152)`，检查落脚格 `(29,156)` 从确认到实铺保持干地。该回放当前仍停在原生接片，失败位置见流程手册。

可追加 `--case batch-0001 --case batch-0002 --case batch-0003 --case batch-0004 --case batch-0005` 复查原批次的失败岸线、近直河段、100 档结构高地覆盖、图边崖口和自动坡宽。

```powershell
python -B NewGenerator/Tests/VerifyWater.py `
  --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini './相关INI/temperatmd.ini' --tiles '../Release/MapGenerator-master/Tile资源/温和' `
  --checker Tools/CheckTerrain.py --out Release/CurveWaterQA
```
