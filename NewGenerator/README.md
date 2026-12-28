# MapGenerator 独立生成器 CLI

`NewGenerator.vcxproj` 是独立的 VS C++20 项目，输出 YRM。当前支持温和内陆、群岛、大岛屿和组队岛屿。基础地貌包括平地、闭合及开放陆崖、内部凹坑、多层高地、普通悬崖斜坡、河湖、普通水岸、浅水桥、同一水系内的分层水面、一至二阶瀑布、涉水悬崖和湖中岛。规划器先生成有向引导线，再按区域关系派生标高和水位。一个基座可承载多个上层高地，平行崖面可形成窄台阶。`--terrain-wave` 控制同一引导线上的实际走线。波动为 0 时优先以一格折肩调整同向走势，超过六格只记美观提示，仍可选用。共用选片读取 `滑块值 × 当地倍率`，样式侧移预算由 1 格线性增长至有效强度 100 的 8 格，再取整。陆崖倍率为 1。水岸倍率在原尺度上乘 1.30，湖岸与沿边盆地为 1.30 × 2/3。河岸按沿程断面全宽从 1 格的 0.13 到 10 格及以上的 0.65 线性插值。首铺按 10、15 和 20 格窗口评估近直线及近圆弧的程度。原生接片修复按局部净空、固定端口和原生足迹改线，可超过样式预算。

当前架构、实际阶段表、参数行为、美观规则和新旧河湖对照见 [独立地图生成器流程手册](../docs/独立地图生成器流程手册.md)。

## 从图片或 SVG 生成地图

在项目根目录双击 [Tools/StartTerrainStudio.cmd](../Tools/StartTerrainStudio.cmd)。需要 Python 3.9 及以上版本和现代浏览器。脚本优先使用已有的 Win32 Release 程序，缺少时会尝试通过 Visual Studio 的 MSBuild 编译。修改 C++ 后请重新构建。工作台只监听本机，关闭启动窗口即可结束服务。

- **上下游水面**　先画一级高地，在高地上起笔画上游，在低处起笔画下游。两片水相接或略有重叠时，箭头指向下游。相差一级会自动规划瀑布，同高的水域连成一片。水口两端稍有错位会自动修整。单独的高位湖沿台地边缘画出少量偏差时，生成器也会就近补岸，保留原稿。给两岸留出空间，宽阔的跌口还能随种子形成分流岛。「新建」里的「台地与上下游水面 · 4 人」提供了可编辑的例子。
- **试用悬崖斜坡和曲线**　点「新建」，选择[河谷弯道与悬崖斜坡 · 4 人](../Tools/TerrainStudio/examples/valley.terrain.svg)。示例有一块台地、上下游水面、延伸到框外的海域、一处悬崖斜坡和相交的两条路。可以直接看规划或生成地图。
- **试用复杂地图**　点「新建」选择「双级瀑布与路网 · 8 人」，直接生成种子 101，然后仅把种子改为 202 再生成。点画布左上的种子可在相同缩放与位置切换成图或规划图。下载文件随所选结果更新。「群岛水崖 · 6 人」包含多处普通水岸与涉水悬崖的过渡。
- **打开旧图**　拖入本生成器的 `*.plan.svg`、`*.guides.svg` 或 `*.terrain.svg`。旧图会转换成可编辑的地形与出生提示。公路和小路密度在「道路和地表」里设置，普通新稿默认均为 0。生成器根据地形重新规划桥、悬崖斜坡和路口，用户无需画固定块。原图未保存的水面绝对标高和河道中心线无法完整恢复。
- **从图片起稿**　「导入图片」支持 PNG、JPEG、WebP 和 BMP。默认勾选「保持比例」，改宽或高会按原图重新计算另一边。取消勾选后可独立设置。单边至少 12 格，宽高之和最多 511 格。分层设色图可逐色指定水域、平原或一至三级高地。灰度图可设置海平面及各级阈值。预览时调整平滑、最小面积和台地间距，叠加原图检查狭窄海峡与小岛。应用轮廓后仍可修改，底图仅留在当前页面。阴影、文字和地名可能被识别成地形。
- **修改地形**　钢笔（P）和手绘（B）都可连续画，按 V 切回选择。可以在地图框外起笔、收口或拖动节点。框外部分半透明，保存时仍可编辑。水域按第一点所在区域取水位，每笔重新取高，选中水域可改水位。后画的区域覆盖先画的区域，在水中画平原可留下岛屿。用钢笔时按住 Shift 可沿格边延伸。按 N 编辑节点，双击边线或 Shift 单击可插点，按 Delete 删点。旧稿的编号圆点是出生提示。用「玩法」放置的出生点会固定到地图格。
- **沿崖画坡**　选「悬崖斜坡」，在相差一级的陆崖上按下鼠标，沿崖拖到另一端松手。预览会跟着拐弯，沿原路退回可缩短。拖回起点可铺满整圈，长度没有固定格数上限。经过公路或小路时，已规划的上坡路面会保留。端点落在上坡车道上时会自动接至路坡外沿。按 V 或 N 拖端点可改长度，整圈时拖接缝圆点即可重新打开。水岸、其他高差和落脚空间仍会限制可用范围。
- **单击放悬崖斜坡**　单击或按住不动只放一个悬崖斜坡。「单击宽度」留空会自动选宽，填 0 让两侧坡翼直接相接。正整数指定两翼之间的宽度，沿弯曲崖线显示的是估算值。紧邻的自动标记可以合并。选中悬崖斜坡后可改宽，拖动中间可沿崖移动未闭合的坡面。
- **画道路**　公路自动沿地图格线延伸，屏幕上是两个斜向。用钢笔单击拐点转直角，每段至少留 6 格。按 B 拖动手绘时会合并轻微抖动和共线点。按 N 拖动拐点，两侧直路会一起调整。用钢笔画小路时，接近水平、竖直或 45° 的线段会自动对齐，按住 Shift 可锁定八方向。手绘小路保留自由曲线。回车或双击结束钢笔绘制，手绘时松开即可。
- **画到图外**　公路和小路都能从图外起笔、在图外转弯或拖出图框。浅色的图外部分保存在 SVG 中，生成时只铺图内路段。道路出图再回来会留下两个出口。整条路都在图外或图内部分过短时，工作台会提示调整。
- **手绘跨水道路**　公路和小路跨水时不要求架桥缩短路程。桥位仍须满足桥头空间、原生接片和通行条件。自动选桥仍检查绕行收益。
- **接路口**　公路可以吸附到公路直段。小路两端可以吸附到公路和小路，按 N 拖动小路端点也可接入。青色圆环标出落点，在这里结束可接成丁字口，继续画穿主路可接成十字口。移动公路时，仍能接在同一直段的支路端点随之伸缩。移动或调整小路时，已接入的小路端点会跟随曲线。拐角、桥头和悬崖斜坡旁需给接入段留空间。手画的道路和悬崖斜坡在自动密度为 0 时仍保留。
- **保存和生成**　「保存 SVG」保留可继续编辑的设计稿。「规划预览」只确认规划。「生成地图」会导出并回读 YRM。每次规划和生成分别在 `Release/TerrainStudio/` 下保存设计稿、`options.json`、日志和规划图，可勾选「保存阶段快照」。检测到本机渲染器和素材时同时生成实图。勾选「强调矿石」只影响下次渲染。错误带地图坐标时可点「定位问题」查看。

默认从当前目录或关联主工作树寻找温和素材、`Release/MapGeneratorCli.exe` 和含 `fa2extra.mix` 的 FA2 目录。也可把 `--tiles`、`--ini`、`--renderer`、`--fa2`、`--game` 和 `--cli` 传给启动脚本。没有渲染器时仍可查看规划图和下载 YRM。不要直接用浏览器打开 `index.html`。

### 指定对象与自动补齐

「新建」选择 [1 对 7 守城 · 8 人](../Tools/TerrainStudio/examples/gameplay.terrain.svg)。在「玩法」中分别控制出生点、矿区、科技建筑的自动补齐。勾选后由 CLI 先计入指定对象，再按参数补足余量。取消勾选只保留指定对象。放置后保持当前工具。可连续点击或圈选，按 V 选择、移动或修改对象，按 Delete 删除。

- **出生点**　每次单击固定一个编号，下一笔自动使用最小空闲编号。选中出生点并改成已有编号会交换两人。关闭补齐时要放齐所有玩家。示例固定 1 号，其余七人自动选址。编号只决定出生位置，组队由游戏设置。
- **矿区**　默认定点，单击放置普通矿或宝石，换种子时矿脉朝向和形状可变化。定点可输入价值或格数，留空自动决定。圈选时按范围铺矿，不指定价值。普通矿和宝石矿均可填矿柱数量，默认 0。每根矿柱周围需有完整八格同种矿石，数量优先于目标价值。生成结果显示实际价值、格数和矿柱数。公共矿从野矿预算扣除，指定给某位玩家的矿计入其起始矿。预算按实际矿值计算。
- **科技建筑**　可定点放一座，或圈定范围并设置数量。建筑归中立方。地基必须完整落在范围内。

手绘桥梁保留完整桥面，不参与随机破损。手绘地形不因岸线过直或崖线过圆被拒绝。指定出生点、矿区与科技建筑可以没有陆路。生成后可点提醒定位，地图仍可下载。建筑入口、平整地基、6×6 出生核心和桥头通行仍须满足。自动补齐对象继续按随机规则选址。

保存 SVG 会带上玩法对象、补齐开关、种子和地图参数。对同一稿更换种子，固定格不动，圈内布局和未指定的位置可以变化。规划预览不执行完整玩法落位，请用「生成地图」确认。命令行回归使用新输出目录和温和素材，需能导入 Tools 下的 CheckTerrain。

```powershell
$env:PYTHONPATH = (Resolve-Path Tools).Path
python -B -X utf8 NewGenerator/Tests/VerifyGameplayLayout.py Release/GameplayLayout --tiles $tiles
```

### 命令行复现

在 MapGenerator 根目录执行。先将 `$tiles` 指向现有温和 TMP 素材目录。第二条示例用工作台内置八人样本，换成历史规划图的路径也可直接生成。

```powershell
$cli = '.\Release\NewGenerator\Win32\Release\NewGeneratorCli.exe'
$tiles = '..\Release\MapGenerator-master\Tile资源\温和'
$assets = @('--ini', '.\相关INI\temperatmd.ini', '--tiles', $tiles)
$design = '.\Tools\TerrainStudio\examples\river.terrain.svg'

# 只转换历史规划图，不需要 TMP、INI 或 YRM 输出路径
& $cli --design '.\Release\Maps\common-extra-full7\18\map.plan.svg' `
  --regions-only --export-design '.\Release\SvgDemo\river.terrain.svg'

# 同一设计稿、同一套参数，只改种子
foreach ($seed in 101,202) {
    $dir = ".\Release\SvgDemo\$seed"
    & $cli @assets --design $design --seed $seed --start-area 650 `
      --terrain-wave 23 --connectivity 80 --ore 50 --highways 100 --roads 58 `
      --slopes 92 --wetness 89 --veg 100 --surface-density 62 --tech 1 `
      --out "$dir\map.yrm" --stages "$dir\stages"
}
```

`--design` 读取文件中的尺寸、水域和地势。`--players` 可覆盖人数，人数不符时重新分配旧稿出生提示。固定编号必须在新人数范围内。不可同时指定 `--width`、`--height`、`--random-size`、`--water`、`--heightfield`、`--symmetry`、`--basin-plan` 或其他版图类型。`--export-design` 也可在自动构图时配合 `--guides-only`、`--plan-only` 或完整生成使用。输入、导出、派生预览与 YRM 文件名须互不相同。支持的 SVG 子集和水位规则见[流程手册](../docs/独立地图生成器流程手册.md#地形-svg-与图片工作台)。

### 定向回归

```powershell
node --test Tools/TerrainStudio/geometry.test.mjs
python -B -X utf8 NewGenerator/Tests/VerifyTerrainSvg.py Release/SvgCheck --tiles $tiles
python -B -X utf8 NewGenerator/Tests/VerifyTerrainSketch.py Release/SketchCheck --tiles $tiles
# 仅跑 15 组双层台地预览，逐例列出道路规划和各阶段总耗时
python -B -X utf8 NewGenerator/Tests/VerifyTerrainSketch.py Release/TrailPreviews --tiles $tiles --trail-previews
# 小路接小路，24 种方向组合和 4 种特殊接法均生成 YRM 并检查实际端口
python -B -X utf8 NewGenerator/Tests/VerifyTerrainSketch.py Release/TrailTees --tiles $tiles --trail-tees
# 弯道和近距十字口两份原稿，以及 56 种分笔、合并、错开及贯通路口的 YRM 回读
python -B -X utf8 NewGenerator/Tests/VerifyTerrainSketch.py Release/TrailCrossings --tiles $tiles --trail-crossings
```

几何测试使用 Node.js 22.7 或更高版本。两个 Python 脚本各自需要新输出目录和独立地形检查器，缺少时先运行 `Tools/BuildConnectionCheck.ps1`。在独立工作树中可传 `--checker 主工作树/MapGenerator/Tools/CheckTerrain.py` 使用已有检查器。`VerifyTerrainSvg.py` 默认检查随附的三张样图、非法输入、独立高位湖、自动构图往返、种子差异、路口、阶段与存档。指定 `--maps 主工作树/MapGenerator/Release/Maps` 直接读取五张历史复杂规划图和一张零人引导图，额外核对带路网的双种子输出。

`VerifyTerrainSketch.py` 验证自由轮廓相接后自动分流、种子变体、关闭自动分布后的自动与定宽坡口、公路直角与小路曲线。道路检查覆盖旧稿投影、车道边缘接入、反向绘制、同一主路的两条支路、混合丁字口、小路弯道上的三叉口，以及格心和半格处的贯通十字口。另检查两端出图、离开后回到图内、沿桥出图、跨湖后出图及非可玩边带的路头，对照实铺首尾与确认端口。另用四个出水方向检查直水口两端的局部修整，核对高位湖补岸、相邻水域间的窄陆带和悬空水面拒绝条件。双层台地样本检查斜向小路六处过崖点、相邻坡的共用落脚、两层同时画满整圈时的坡面与原生道路子格。仅保留内坡、外坡、取消手画坡和交换顺序的变体也要生成规划图。河谷综合示例用种子 101 和 202 分别检查下游湖心、岸线调整后保留的水域和道路实际交点。检查项覆盖规划顺序、子格占位、原生接口、逐段接缝和 YRM 回读。

[连续路口冻结稿](Tests/Fixtures/BranchGrades.terrain.svg) 在同一路线上同时包含公路接入、小路分支、多级过崖和地图出口。回归用原稿生成 YRM，核对两处丁字口、过崖踏面、出口和桥头岸线对出生区的避让。预览变体会改变画路顺序、反转路径、分别移除公路或小路，并检查两个丁字口之间的路段变长和缩短后，各段的编号是否仍然连续。

[西湾丘陵冻结稿](Tests/Fixtures/TrailGrade.terrain.svg) 保留了跨湖出图的公路、接入公路的弯曲小路和坡口。手绘回归对照原图、两端定宽、跨两处过崖车道的长坡和整圈坡，检查实际小路踏面、坡面覆盖的每条崖边、内侧直连接口、外侧接片空间和 YRM 中的全部坡面子格。另在规划阶段让三座台地同时绕满一圈，逐条核对三条闭合崖线都只覆盖一次，确保手绘坡面不受自动布坡配额限制。

[连续爬坡冻结稿](Tests/Fixtures/StackedTrail.terrain.svg) 用种子 101、地形波动 100、普通坡面 74 复现长坡横跨两处公路和一处小路的布局。手绘回归核对长坡每条边、两个连续小路坡面的实际子格、中间共用的平地和道路端口。

## 规划与回归工具

自动规划时，对称和非对称都可以用 `--plan-only --out 案例目录/map.yrm --stages 案例目录/stages` 保存确认后的 `map.plan.svg` 与阶段记录。用 `python NewGenerator/Tests/VerifyPlannedSeats.py --area 800 案例目录` 校验阶段顺序、预定出生点和连通面积，面积按实际 `--start-area` 填写。用 `python NewGenerator/Tests/MeasurePlanDensity.py 案例目录` 输出陆崖密度、短闭环、分层高地、12 格高差率、24 格纯陆地跨双崖率、重复折返覆盖率、远离悬崖的面积比例及边缘最长平行与垂直直段，支持多个目录，需要 NumPy 和 SciPy。两项检查都在铺装前进行。

`python NewGenerator/Tests/MeasurePlanRoutes.py 案例目录` 按规划图上的同层连通区域和桥坡端点计算路线。每对出生点取一条最短路，`via` 统计经过起终点以外大平台的对数，`busiest` 统计同一大平台中转的最大对数。每对在同一平台只计一次。此处大平台至少 300 格，不计最终铺装阻挡。

`python -X utf8 NewGenerator/Tests/MeasurePlanWater.py 案例目录 [其他案例目录 ...]` 分别统计入湖记录和规划水体通边情况。`mouths_by_size` 按四邻接水体面积从大到小列出各自的边界开口数。沿地图周界相邻的湿格合为一个开口，首尾相接。

`python -B -X utf8 NewGenerator/Tests/VerifyParallelRivers.py Release/Maps/parallel-test` 使用新目录，验证温和内陆八人图的 2、4、6、8 条独立河、相邻边弯道、四臂汇合、镜像及旋转河环、八向转四向和二向共用河床。核对中心线弯曲、连通水体、边界开口、全水崖实例及未填充快照。实际水系阶数见 `composition.tsv` 的 `water-order`，普通岸和水崖分别对应 `confirmed-shore-owners.tsv` 的 `height-step` 0 和 4。

`python -B -X utf8 NewGenerator/Tests/VerifyReliefAndRivers.py Release/Maps/relief-test` 从项目目录运行四张温和整图，使用新的输出目录。固定 150×150、水量 52，核对同种子 40 和 100 的高地基底、附加山层、可装饰台面，以及两条单河各自的连通水体数和通边口。每张均调用 `VerifyFinishing` 核对阶段与存档。中心对称弯河还在铺路后的通行图上，从中央公路桥到原定席位逐一量距，核对四对步数差不超过 8 步且出生点没有移动。

`python NewGenerator/Tests/MeasureHighways.py 案例目录 ...` 按确认公路的公共节点统计连通组及无出口组，另列路线数、去重长度、三岔及以上路口数和折弯数。对要求内部公路成网的样本可加 `--check-districts`，多个无出口组会报错，分别出图的主干允许独立。

`python NewGenerator/Tests/MeasurePlanRoutes.py 案例目录` 统计出生点之间的路线。按相同标高四连通划分平台，读取确认 SVG 上的坡口和桥梁两端。每对可达出生点取一条最短路线。分别统计途经大平台、必经中间平台、存在替代路线的点对数。统计不锁定任何路径，不能代替实铺通行验收。

针对 2026-12-24 批次修复与审查整改的定向回归脚本为 `NewGenerator/Tests/VerifyBatch20261224Repairs.py`。默认只做源码契约检查（核对投影拒绝代表点取最远而非最近、共享足迹预填后重建堆序、根前缀不查原生 shape 压力、历史足迹不改变 `cutAtEntry`、海岸候选失败回滚 `water`、配对高地重填不越出原连通分量、河口接收湾唯一归属、渐变兜底窗口限定当前区间且数量收敛、祖先链按需构造且不过度预留）。加 `--run-cases` 可对冻结代表样本（野矿下限 `0003`、长直线渐变 `0001`、配对高地 `0047`、慢图 `0011`）实跑完整生成并执行阶段审计：

```powershell
python -B -X utf8 NewGenerator/Tests/VerifyBatch20261224Repairs.py
python -B -X utf8 NewGenerator/Tests/VerifyBatch20261224Repairs.py --run-cases --out Release/Batch20261224Fix/regression-cases
```

对照普通和对称图的坡口接路时，先看阶段目录的 `trail-ramps.tsv` 与 `trail-reach.tsv`，再用 `Tests/VerifyTrailCrossings.py` 读取 YRM 核对。可指定 `--min-served`、`--min-offset`、`--min-links` 分别检查跨坡数、使用独立小路端口的坡数和直连坡口的路段数。矿物总额、富矿上限及金矿接缝分别见 `mineral-map.tsv`、`mineral-mix.tsv`、`mineral-contacts.tsv`，计价取存档中实际帧值。

在 MapGenerator 目录的 Visual Studio Developer PowerShell 中构建和运行。独立 CLI 也支持 Release x64。将下例的构建平台和输出路径中的 `Win32` 同时换成 `x64` 即可。阶段回归的 Win32 入口保持可用。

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

## 自动构图与对称地图

正式入口 `Release/NewGeneratorCli.exe` 默认使用公共构图，普通图与对称图共用山体、水系、分区、道路和桥位规划。勾选对称或传入 `--symmetry` 后，另按变换约束对应席位和端口。`--guides-only` 输出 `.guides.svg`，可查看路网规划前的山水引导线。`--plan-only` 或完整生成在结构确认后输出 `.plan.svg`，纯规划图编号表示预定席位，完整生成通过回读后按 YRM 的 `[Waypoints]` 顺序标记实际出生点（0 对应编号 1）。可用 `python NewGenerator/Tests/VerifyPlanPreview.py map.yrm` 检查同名 SVG 的编号、坐标和图例。`--regions-only --stages 目录` 单独检查水系、席位和笔画。对称图可用 `node NewGenerator/Tests/VerifyStudioComposition.js <stages目录>` 逐点对照研究台。参见[参数映射与验证边界](../docs/独立地图生成器流程手册.md#按滑块选择结构)。

`--highways` 从 50 起优先贯穿。若两条进路之间有现成的公路，可以在两个丁字口接入同一段主线。看 `highway-legs.tsv` 的 `shared-with`、`confirmed-routes.tsv` 的共用段和 `route-areas.tsv` 的两侧面积。用 `composition-bands.tsv` 核对各层面积从目标到成组的变化。`ramp-seat-diagnostics.txt` 记录低连通度下的候选坡位、实际可用数和能配成组的数量。`mineral-shelves.tsv`、`island-lots.tsv` 和 `island-technology-sites.tsv` 分别记录高地矿场、岛内净空和已铺地形上的科技选址。

[打开本轮温和规划与成图](../Release/Maps/common-planning/index.html) 可按对称开关、地形和有无成图筛选，或查看同一种子的参数对照。[岸崖走势复核](../Release/Maps/common-planning/review.html) 把终图提醒投到游戏渲染，附带坐标、原图和检查结果。

### 复核同一张规划和成图

下面使用温和 200×200、八人、悬崖 100 和公路 100。在两个新目录分别生成纯规划和成图。`--plan` 会比较两个进程留下的原始席位、水面、固定件、路段和桥位，同时核对独立规划上的建造空间和最终 YRM 航点。

```powershell
$cli = '.\Release\NewGeneratorCli.exe'
$d = New-Item -ItemType Directory -Path ".\Release\Maps\shared-$(Get-Date -Format yyyyMMdd-HHmmss)"
$base = '--theater temperate --width 200 --height 200 --players 8 --start-area 650 --water 52 --cliffs 100 --veg 100 --ore 50 --slopes 92 --roads 58 --highways 100 --surface-density 62 --wetness 89 --terrain-wave 23 --tech 1'.Split(' ')
$opts = $base + '--land inland --connectivity 45 --user-seed 271'.Split(' ')
foreach ($mode in 'plan','full') {
    $case = New-Item -ItemType Directory -Path "$d\$mode"
    $options = $opts
    if ($mode -eq 'plan') { $options += '--plan-only' }
    & $cli @options --out "$case\map.yrm" --stages "$case\stages"
    if ($LASTEXITCODE) { throw "查看 $case 的阶段快照" }
}
python -B -X utf8 NewGenerator/Tests/VerifySharedPlanning.py "$d\full" --plan "$d\plan" --area 650 --landmark river-loop --openings 5 --bridges 2
```

也可单独检查已有目录。对于纯规划传入 `--area 650`，对于成图传入 `--exact-starts`。用 `regional-seats.tsv` 查看规划席位，`starting-intent.tsv` 查看实铺后每个原位的可用容量，`starting-areas.tsv` 查看实际坐标和面积。下面各例沿用 `$base`，用 `--user-seed` 指定种子。表中写的是各自的附加检查条件。

| 种子 | 地形 | 连通度 | 检查 |
| --- | --- | --- | --- |
| 128 | inland | 45 | `--layout independent-rivers --openings 4` |
| 15 | inland | 45 | `--landmark three-arms --openings 2` |
| 38 | inland | 45 | `--landmark four-arms --openings 4` |
| 68 | inland | 45 | `--layout spiral-waters` |
| 7 | inland，水量改为 0 | 80 | `--landmark parallel` |
| 9 | inland，水量改为 0，公路改为 40 | 80 | `--upland` |
| 58 | archipelago，人数改为 6 | 80 | `--bridges 11` |
| 77 | team-continent | 80 | `--bank-bridges 4` |

在调整参数的规划上加 `--same-survey <原规划目录>`，可以核对原始岸线、水域、构图笔画、大型结构和席位，并单独统计固定件回接后的水陆差异。例如把种子 271 的悬崖、公路、矿量分别改为 15、0、10，可用 `--area 650 --highways 0 --openings 5 --same-survey "$d\plan"` 复核。种子 15 和 38 可单独把连通度从 45 改为 80。桥头和坡口可以局部调整岸线。检查脚本的 `--highways 0` 要求没有公路段和公路桥，小路可以保留。

`--bridges` 统计跨水公路桥，`--bank-bridges` 进一步要求从岛间桥位接入两侧公路。运行 `MeasureHighways.py --check-short-arms --check-districts <目录>` 可同时检查短尾和独立小路网。公路计入桥头后接的路段和实际桥面。具有至少两个真实边界出口的路网可单独贯穿。

桥服务专项保留 31 格跨谷的无约束小路，检查两条路线反向共用一对坡口。相同地形强制同高跨越时，公路可架桥，木桥超过允许的 29 行。合法木桥以包含两端桥头的 29 行为对照，另查撤掉任意一条路线后仍保留另一条路线的共用桥头。

### 对称图专项检查

可按原始请求回放五张温和八人图、四湖图和六人环湖图。输出目录下每个样本只运行一次。省略 `--cli` 只复核已有目录，`--case 0005 0025` 可缩小范围。另用 `--case high2 rect2` 回放两张双人内陆图，分别复核水崖和高地扩张、两座高地上的公共富矿与湖心实验室。选择这两张时另用新输出目录。检查会调用研究台笔画对照、实铺对称检查和公路回读，并从 YRM 重算中央矿的最短路。六方样本还会检查每个外圈高地是否有对应矿位、各方开采距离能否相互匹配。`starting-access.tsv` 记录目标步数差、预计矿区需求和共同可用格数，实铺结果见 `resource-sites.tsv` 和 `mineral-shelves.tsv`。

[温和样本与桥位](../Release/PortQA/merge53/validation90.html)同时记录实际矿价和完整回读。`mineral-map.tsv` 核对全图野矿总价，含分配矿、公共富矿和无人岛矿，按全体玩家实际家矿总价的 0.6 至 2 倍验收。`public-gems.tsv` 记录实心、分簇、留空、跨层或多地块公共矿。`composition-faces.tsv` 可用来区分轮廓面积不足与没有形成完整对应组。以下命令使用同参数的两档连通性样本，以及三方湖区样本。水桥原生契约测试在 CLI 对应的对象文件目录链接，需先构建独立 Release。

```powershell
$r = 'Release/PortQA/merge53'
$assets = @('--ini','相关INI/temperatmd.ini','--tiles','../Release/MapGenerator-master/Tile资源/温和')
python -B -X utf8 NewGenerator/Tests/VerifySymmetricRamps.py @assets --pair "$r/checked90/river50" "$r/checked90/river100"
python -B -X utf8 NewGenerator/Tests/VerifyWaterBridgeGroups.py @assets --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --out "$r/bridge-check" "$r/checked90/river100" "$r/checked90/0045"
```

```powershell
python -B -X utf8 NewGenerator/Tests/VerifyFreeComposition.py `
  --cli Release/NewGeneratorCli.exe --ini '相关INI/temperatmd.ini' `
  --tiles '../Release/MapGenerator-master/Tile资源/温和' `
  --out Release/FreeCompositionQA --report Release/FreeCompositionQA/results.json
```


同一群岛用 50、51、80 三档连通性分别核对各岛独立、队友互通和全部互通，再用组队双岛核对中继岛的两座同轴公路桥。省略 `--cli` 时只回读现有文件。用 `--case archipelago80` 可仅测一档。核对范围包括纯海域的岸线变化、桥位两岸所属岛屿、实铺有向面积、通行分量和公路接入情况。 连通性 80 的八人群岛还要检查转弯预留、四座外围桥同中央四桥贯通、四个丁字口都落在实际桥轴交点，并从发布地图按队内位置比较中心矿的步行距离。样本和诊断见[温和实铺图册](../Release/PortQA/merge53/index.html)。

```powershell
python -B -X utf8 NewGenerator/Tests/VerifyIslandComposition.py `
  --cli Release/NewGeneratorCli.exe --ini '相关INI/temperatmd.ini' `
  --tiles '../Release/MapGenerator-master/Tile资源/温和' `
  --out Release/IslandCompositionQA --report Release/IslandCompositionQA/results.json
```

可编辑的温和内陆示例见下文[双向汇水规划](#双向汇水规划)。可以先看带有瀑布流向、桥和坡口的规划图，再决定是否出图。

GUI 中选择「独立生成器」，勾选「对称」。经典生成器不接收此参数。独立 CLI 使用无参数开关 `--symmetry`，默认关闭。每张图在确定尺寸、种子和玩家关系后独立选择一种变换。相同参数与种子给出相同变换，批量时可保留勾选并随机种子。已有的 `--heightfield` 输入不参与自动规划，不能与此开关同时使用。

- 两方按种子随机选中心对称或轴对称。长方形支持两条屏幕中线，正方形还可以沿地图格网的 x 或 y 轴镜像。
- 普通偶数人图按可用方式加权。镜像合计权重 1.5，每个旋转阶数权重 1。二人可选半转，四人可选半转和四向，六人可选半转、三向和六向，八人可选半转、四向和八向。镜像份额在合法镜轴间均分。三、五、七人按人数旋转。组队岛仍按岛换位，奇数玩家各占一个扇区。无玩家时只做地形对称，单人使用镜像地形并只生成一个出生点。
- Win32 Release 构建后，运行 `python -B NewGenerator/Tests/VerifyCompositionSymmetry.py`，可单独检查对称分布、出生分组和岛屿归属，不铺图。规划阶段可对照 `symmetry.tsv`、`regional-seats.tsv` 和 `composition.tsv` 的 `relief-copies`、`water-copies`。普通山水笔画的第二次变换见 `relief-repeat`、`water-repeat`，中心水盆成对共享见 `paired-centre` 和 `sides`。[对称组合图例](../docs/路网与岸崖联合求解研究/symmetry/studio/symmetry51.html)
- 成组约束作用于岸崖、坡口通行、桥梁、出生核心、矿区和科技目标。平地公路和小路可以各走各的，也能计入出生区。相向的公路桥可以沿各自原岸调整桥位，正对后共用直路。矿区按份额和位置配组，各自生成轮廓。走到矿区和科技建筑的路程仍可能有差别。
- 普通输出和 GUI 的 `RESULT ok` 行在开启时提供 `symmetry` 与 `order`。`--stages` 记录 `symmetry.tsv` 和有对应桥时的 `symmetry-bridges.tsv`。三方以上内陆选位可查 `starting-access.tsv` 的候选数和实测路差。多人地图的 `symmetry-trips.tsv` 记录回读时玩家两两路程及换位结果，`-1` 表示不通。
- 对应岸崖要保留区域归属和开口次序。贯穿中心的桥可以和自身对应，交换两个桥端。各对位置差和行程差单独报告。详见[流程手册](../docs/独立地图生成器流程手册.md#对称地形与通行)、[手工图对照及生成实测](../docs/路网与岸崖联合求解研究/27-对称关系与水陆布局.md)。
- 普通和对称内陆图都会结合人数、组队、出生区面积、水量和陆崖配额分配同一片地形的使用者。轮换份数可以和内圈地形数量不同，镜像两岸也可以共用一段从高向低的河道。只在构图可用时写 `regional-places.tsv`、`regional-seats.tsv` 和 `regional-spines.tsv`。开启 `--stages` 后可直接用 [RenderRegionalPlan.py](Tests/RenderRegionalPlan.py) 查看有向引导线和确认的入口。详见[18 张温和整图与 30 张早期规划](../docs/路网与岸崖联合求解研究/shared-terrain/index.html)和[规划及验证说明](../docs/路网与岸崖联合求解研究/31-从区域关系到共享山脊与河谷.md)。

### 双向汇水规划

从 MapGenerator 目录运行。把 [InwardBasin.plan](Tests/InwardBasin.plan) 复制到自己的目录后替换下面的 `$recipe` 即可编辑，每行一个键和整数，`#` 后是注释。参数见[流程手册](../docs/独立地图生成器流程手册.md#双向汇水)。示例每次使用独立目录，避免旧快照被误读。

```powershell
$recipe = 'NewGenerator/Tests/InwardBasin.plan'
$d = New-Item -ItemType Directory -Path ("Release/Basin-" + (Get-Date -Format yyyyMMdd-HHmmss-fff))
$opts = @(
  '--ini', '.\相关INI\temperatmd.ini', '--tiles', '..\Release\MapGenerator-master\Tile资源\温和',
  '--symmetry', '--seed', 17, '--land', 'inland', '--players', 6, '--width', 200, '--height', 200,
  '--water', 26, '--cliffs', 85, '--connectivity', 100, '--slopes', 70, '--roads', 50, '--highways', 85,
  '--hills', 25, '--ore', 65, '--tech', 1, '--veg', 35, '--surface-density', 50, '--wetness', 60,
  '--out', "$d/map.yrm", '--stages', "$d/stages"
)
& .\Release\NewGenerator\Win32\Release\NewGeneratorCli.exe @opts --basin-plan $recipe --plan-only
if ($LASTEXITCODE) { throw "规划失败 $d" }
python NewGenerator/Tests/RenderRegionalPlan.py "$d" "$d/plan.png" --pixels 1080
```

- 删去 `--plan-only` 可完整生成。删去 `--basin-plan $recipe` 可恢复由自由构图选择水系。复现双向汇水时保留参数和种子，将 `$recipe` 指向对应的 `stages/basin.plan`。
- 整图生成后，运行 `python NewGenerator/Tests/VerifyValleyPlan.py --ini '.\相关INI\temperatmd.ini' --tiles '..\Release\MapGenerator-master\Tile资源\温和' inward "$d"` 检查这组双公路桥样本。验证会模拟封桥并报告改变的玩家对，编号从 0 开始。无公路的方案不用这项双桥断言。

- 验证双级瀑布时可用[四人样本参数](../Release/PortQA/go108/dd/maps/4-160-25-2/args.txt)生成整图，另给 `--out` 和 `--stages` 指定输出。将上条命令的 `inward` 改成 `cascade`，检查两侧水域从 +8 经 +4 流到同一个 0 级水池。此项不要求公路桥。

- [六人双级样本](../Release/PortQA/go108/dj/maps/h90-6-200-23-4/args.txt)把公路调到 90。对该样本运行 `VerifyValleyPlan.py` 的 `cascade-road` 模式可核对两座 +4 公路桥，并在实际步行图中模拟同时封桥。对同一案例目录运行 `VerifyRegionalPlan.py --expect-mixed-banks`，要求每队都有处在 +4 河岸与 0 级平地的队员，出生区面积满足设置。两个检查使用与上文相同的 `--ini` 和 `--tiles`。

### 其他对称地图

以下命令复现温和内陆六人三队。另可改为 `--land archipelago --width 194 --height 184 --water 60 --cliffs 60 --connectivity 75`，检验仅同队岛屿互联。每个案例使用独立目录。

```powershell
$cli = '.\Release\NewGenerator\Win32\Release\NewGeneratorCli.exe'
$assets = @('--ini','.\相关INI\temperatmd.ini','--tiles','..\Release\MapGenerator-master\Tile资源\温和')
$d = '.\Release\PlayQA\three-pairs'
New-Item -ItemType Directory -Path $d -Force | Out-Null
& $cli @assets --symmetry --seed 42 --land inland --players 6 --start-area 400 `
  --width 184 --height 184 --water 48 --cliffs 70 --connectivity 100 --slopes 70 `
  --roads 70 --highways 75 --hills 30 --ore 60 --tech 1 --veg 45 --surface-density 50 `
  --wetness 65 --out "$d\map.yrm" --stages "$d\stages"
python -B NewGenerator/Tests/VerifyStrategicSymmetry.py
python -B NewGenerator/Tests/VerifySymmetry.py $d --report "$d\symmetry.json"
python -B NewGenerator/Tests/VerifyPassageRoles.py @assets $d --report "$d\passages.json"
python -B NewGenerator/Tests/VerifyFinishing.py @assets $d
python -B NewGenerator/Tests/VerifyStartRelations.py @assets $d
python -B NewGenerator/Tests/VerifyAccessContinuity.py @assets $d
python -B Tools/CheckTerrain.py "$d\map.yrm" --ini-dir .\相关INI --tile-dir $assets[3] --contour-fit --report "$d\audit.json"
```

### 复现一张有区域规划的图

以下命令从项目目录复现四人种子 419，支流在二层山脊上汇入湖盆。可把 `table4` 改成 `summit6`（岭间低谷）、`triple3`（三层七湖）、`edge10`（镜像河谷）、`cape3`（三队谷口）或 `freepeak`（普通图）。参数表只记录构图选项。复现相同地图还需相同的程序和素材，检查表中同时记录了可执行文件与 YRM 的 SHA-256。

```powershell
$cli = '.\Release\NewGenerator\Win32\Release\NewGeneratorCli.exe'
$assets = @('--ini','.\相关INI\temperatmd.ini','--tiles','..\Release\MapGenerator-master\Tile资源\温和')
$name = 'table4'
$table = '.\docs\路网与岸崖联合求解研究\shared-terrain\latest.tsv'
$row = Import-Csv -LiteralPath $table -Delimiter "`t" -Encoding UTF8 | Where-Object { $_.case -eq $name }
$options = $row.parameters.Split(' ')
$d = New-Item -ItemType Directory -Path ".\Release\PlayQA\regions-$name-$(Get-Date -Format yyyyMMdd-HHmmss)"
& $cli @assets @options --out "$d\map.yrm" --stages "$d\stages"
if ($LASTEXITCODE) { throw "地图生成失败，请检查 $d" }
Get-FileHash -LiteralPath $cli,"$d\map.yrm"
python -B NewGenerator/Tests/RenderRegionalPlan.py $d "$d\plan.png"
python -B NewGenerator/Tests/VerifyRegionalPlan.py @assets $d --report "$d\regions.json"
if ($options -contains '--symmetry') {
    python -B NewGenerator/Tests/VerifySymmetry.py $d --report "$d\symmetry.json"
    python -B NewGenerator/Tests/VerifyPassageRoles.py @assets $d --report "$d\passages.json"
}
python -B NewGenerator/Tests/VerifyStartRelations.py @assets $d
python -B NewGenerator/Tests/VerifyAccessContinuity.py @assets --main-floors --exact-goals $d
python -B NewGenerator/Tests/MeasurePassages.py @assets --check-transfers --report "$d\effects.json" $d
python -B NewGenerator/Tests/VerifyBoundaryFill.py @assets "$d\stages"
python -B NewGenerator/Tests/VerifyOrdinarySurface.py @assets "$d\stages"
python -B NewGenerator/Tests/VerifyFinishing.py @assets $d
python -B Tools/CheckTerrain.py "$d\map.yrm" --ini-dir .\相关INI --tile-dir $assets[3] --contour-fit --report "$d\audit.json"
```

图上号码是规划意向点加一，颜色来自有向引导线。`--no-portals` 可隐藏确认的入口。`VerifyRegionalPlan.py` 核对换位、父区域、各层升降、开口、出生净空和 YRM 航点。传入 `--ini` 和 `--tiles` 时，含水图还会比对规划、接岸、确认和实铺各阶段的有向岸线及水域，检查支流、汇合点和最终原生水岸。`VerifyStartRelations.py` 的 `CUTS` 报告逐层去掉低地后哪些玩家还能互达。`--main-floors --exact-goals` 同时核对主平台与原始端点。

`MeasurePassages.py` 单独关闭每处坡口或地面桥，比较真实地图中的行程变化。`effects.json` 的 `base` 是初始最短距离，`cuts` 仅列受影响的行程。`--check-transfers` 逐一检查转过两道坡口时同层可达且未超过替代出口步数。若要检查指定坐标，复现 `summit6` 后另运行以下一行。

```powershell
python -B NewGenerator/Tests/MeasurePassages.py @assets --route 174 149 129 193 --route 129 193 128 213 --report "$d\valley.json" $d
```

### 只核对规划出生区

使用 `--plan-only --out <目录>/map.yrm --stages <目录>/stages`（对称图再加 `--symmetry`）后，运行 `python -B NewGenerator/Tests/VerifyPlannedSeats.py --area 800 <目录>`，面积参数填写本次实际出生区面积。检查规划图编号和坐标、核心圆与 6×6 地基、同高连通面积、已确认水域和固定件主体。无需生成 YRM。图中色带以四级为单位，检查范围不含后续实铺占位。

长边超过短边 1.25 倍时，普通偶数人图只在镜像和半转间按 3 比 2 抽取。内陆图根据短边可用宽度安排单列、分组或两排。对照 `seat-roles.tsv` 的 `formation`、`sector`、`role`、`level` 与 `regional-seats.tsv`，可区分同一组在不同分区的席位和实际队号。`VerifyCompositionSymmetry.py` 另检查横竖长条、六人窄图和两种八人长方形。`VerifyPlannedSeats.py` 对有固定布局的规划同时检查规划标高与图面。

### 岛屿公路回归

下面的温和用例分别验证跨岛环路、桥头接入既有公路、四路共用一个路口。使用上面的 `$cli` 和 `$assets`。每例都需要保留完整的 `map.yrm` 与 `stages`。

```powershell
$d = '.\Release\PlayQA\island-highways'
New-Item -ItemType Directory -Force -Path "$d\ring","$d\tee","$d\cross" | Out-Null
& $cli @assets --symmetry --land team-continent --players 7 --seed 1207135 --width 80 --height 120 `
  --start-area 400 --water 50 --cliffs 95 --roads 100 --highways 90 --hills 65 --connectivity 100 `
  --slopes 83 --ore 70 --tech 1 --veg 45 --surface-density 50 --wetness 65 --random-size `
  --out "$d\ring\map.yrm" --stages "$d\ring\stages"
& $cli @assets --symmetry --land archipelago --players 2 --seed 164 --width 150 --height 150 `
  --start-area 400 --water 65 --cliffs 65 --roads 70 --highways 75 --hills 30 --connectivity 100 `
  --slopes 70 --ore 60 --tech 1 --veg 45 --surface-density 50 --wetness 65 `
  --out "$d\tee\map.yrm" --stages "$d\tee\stages"
& $cli @assets --symmetry --land team-continent --players 8 --seed 202612203 --width 140 --height 140 `
  --start-area 400 --water 0 --cliffs 100 --roads 95 --highways 100 --hills 50 --connectivity 94 `
  --slopes 62 --ore 60 --tech 1 --veg 45 --surface-density 50 --wetness 65 --random-size `
  --out "$d\cross\map.yrm" --stages "$d\cross\stages"
python -B -X utf8 NewGenerator/Tests/VerifyIslandHighways.py @assets --ring "$d\ring"
python -B -X utf8 NewGenerator/Tests/VerifyIslandHighways.py @assets --bridge-junction 3 --junction 185 150 3 "$d\tee"
python -B -X utf8 NewGenerator/Tests/VerifyIslandHighways.py @assets --bridge-junction 4 --junction 123 123 4 "$d\cross"
```

`--ring` 要求所有主岛经实际可通行的公路桥形成一个环，沿公路各节点都只有两个公路方向。小路岔口可保留。`--junction` 接受路口中心的地图坐标和公路臂数。`--bridge-junction` 还要从实铺交叉口沿公路回读到可通行的桥。三通至少一臂连桥，四通须四臂分别连到不同的桥。旧布局沿用归档坐标 `--junction 217 173 3` 和 `--junction 122 122 4`。无这些选项时仍检查确认到回读之间的节点、接缝与路端近接。此项针对岛屿公路定向用例，整图地形、桥梁作用与玩家连通另按上节验收。

### 岛间过桥和出生区回归

使用本节开头的 `$cli`、`$assets` 和新的输出目录。以下三个温和案例均使用 GUI 的用户种子。公共参数相同，各行依次给出目录名、用户种子、水量、植被、矿量、斜坡、公路、地表密度、湿润度和波动。

```powershell
$out = 'Release/PlayQA/island-corridors'
$common = @('--theater','temperate','--land','archipelago','--width',200,'--height',200,
            '--players',8,'--start-area',1000,'--cliffs',100,'--connectivity',100,
            '--roads',100,'--tech',1,'--symmetry')
$cases = @(
    @('ore',   '1019791372',20,59,65,42,83,63, 6,17),
    @('isles', '2402418952',34,62,96,64,42,47,46,93),
    @('crown', '3575618688',64,73,27,95,33,20, 6, 3)
)
foreach ($case in $cases) {
    $name,$userSeed,$water,$veg,$ore,$slopes,$roads,$cover,$wet,$wave = $case
    $d = Join-Path $out $name
    New-Item -ItemType Directory -Path $d -ErrorAction Stop | Out-Null
    & $cli @assets @common --user-seed $userSeed --water $water --veg $veg --ore $ore `
        --slopes $slopes --highways $roads --surface-density $cover --wetness $wet `
        --terrain-wave $wave --out "$d/map.yrm" --stages "$d/stages"
    if ($LASTEXITCODE -ne 0) { throw "Generation failed for $name" }
    python -B -X utf8 Tools/CheckTerrain.py "$d/map.yrm" --ini-dir 相关INI `
        --tile-dir '../Release/MapGenerator-master/Tile资源/温和' --contour-fit --report "$d/audit.json"
    if ($LASTEXITCODE -ne 0) { throw "Terrain check failed for $name" }
}
$check = 'NewGenerator/Tests/VerifyIslandCorridors.py'
python -B -X utf8 $check "$out/ore"   --straight --distinct --public ring
python -B -X utf8 $check "$out/isles" --relay-count 3 --distinct --public required
python -B -X utf8 $check "$out/crown" --relay-count 4 --distinct --public ring
python -B -X utf8 NewGenerator/Tests/VerifyFinishing.py @assets "$out/ore" "$out/isles" "$out/crown"
python -B -X utf8 NewGenerator/Tests/VerifySymmetry.py "$out/ore" "$out/isles" "$out/crown" --report "$out/symmetry.json"
```

- `0045` 原来在 `x=183/187` 并排的两条路改为 `x=185, y=178…222` 的贯穿直路。五组矿区每组八个不同轮廓，中心另有 99 格富矿。检查器将旋转或镜像后重合的矿形也视为相同。
- `0024` 原来两侧各 63 格的桥改换方向，各为 19 格。原 105 格的中桥在 `x=200` 经三座中继岛拆为 18、14、14、18 格。全图木桥最长 26 格。
- `0018` 的中心科技建筑外有 44 格富矿，四条对应桥线各经过一座中继岛。无公共资源的对照可使用 `--public none`，例如将 `0045` 的矿量改为 0，或将 `0024` 的连通度改为 0。
- `VerifyIslandCorridors.py` 检查整图的出生区交付面积、木桥长度、中继关系和贴行。坐标仅记录这一版的实例。`--straight` 需要有两座同轴桥之间实铺的连续公路。`--distinct` 适合矿区有变形空间的样本。可用空间极小时优先保证同组矿值和矿柱数。计算方法见[流程手册](../docs/独立地图生成器流程手册.md#出生净空矿区与科技门口)。

## 岛屿和玩法

在仓库根目录的 Developer PowerShell 下使用上面的 Win32 Release 构建。示例复现七人组队岛，图幅是 164×150。旧界面用 `--user-seed` 传同一个整数。生成后把 `map.yrm` 和 `stages` 放在同一目录，保留阶段文件便于从实图独立检查。

```powershell
$cli = '.\Release\NewGenerator\Win32\Release\NewGeneratorCli.exe'
$assets = @('--ini','.\相关INI\temperatmd.ini','--tiles','..\Release\MapGenerator-master\Tile资源\温和')
$d = '.\Release\PlayQA\seven'
New-Item -ItemType Directory -Path $d -Force | Out-Null
& $cli @assets --seed 1780111303 --land team-continent --width 164 --height 150 `
  --players 7 --start-area 400 --water 65 --cliffs 70 --slopes 60 --hills 80 `
  --roads 100 --highways 100 --connectivity 75 --veg 45 --surface-density 50 `
  --wetness 65 --ore 60 --tech 1 --out "$d\map.yrm" --stages "$d\stages"
python -B Tools/CheckTerrain.py "$d\map.yrm" --report "$d\audit.json" `
  --ini-dir '.\相关INI' --tile-dir '..\Release\MapGenerator-master\Tile资源\温和' --contour-fit
python -B NewGenerator/Tests/VerifyFinishing.py @assets $d
python -B NewGenerator/Tests/VerifyAccessContinuity.py @assets $d
python -B NewGenerator/Tests/VerifyStartRelations.py @assets $d
```

| 目的 | 参数和检查入口 |
| --- | --- |
| 地貌 | `--land inland` 为默认内陆。`archipelago` 为群岛，`continent` 为大岛屿，`team-continent` 为组队岛屿。岛图的 `--water` 控制额外河道，河源可在岛内。岛位和出生偏好取决于种子。 |
| 玩家关系 | 内陆、群岛、大岛屿均按旧版人数分布抽取分散、两队、双人组或随机模式，组队岛屿按岛组队。在多座主岛间，`--connectivity 0..50` 保留独立岛，`51..79` 只接通同队，`80..100` 要求主岛互通。永久景观断跨不设维修屋。每块主陆地从 50 起要求主要地面互通，同一主大陆上的出生区也须互通。跨主岛仍按上述分档处理。 |
| 出生 | `--players 0..8`，省略时不放出生点。`--start-area` 默认 800，指定玩家时下限为 36。先留同高 6×6 核心和以整数航点为中心的半面积圆，再按共同可用面积等量扩张。`starting-shelves.tsv` 给出各片平地的面积、候选中心和人数。`starting-areas.tsv` 记录团队、目标位置、实地中心、面积、转让、通行分区和净空圆的 `disk-r2`。`starting-capacity.tsv` 记录基地外矿位和科技地基的可用余量。 |
| 资源与建筑 | `--ore 0..100` 或 `low`、`medium`、`high`、`max`，`--tech` 取 0 或 1。缺省关闭。0 人可有中立资源和建筑。`resource-rights.tsv`、`technology-budget.tsv`、`economy-access.tsv` 分别核对分配、实际获益和可达距离。对称地图可在公共可达的轴线或中心附近增设富矿，见 `public-gems.tsv`。 |
| 地表与光照 | `--surface-density`、`--veg`、`--wetness` 分别默认 0、0、50，范围 0～100。`--time` 可选 `morning`、`afternoon`、`dusk`、`night`。省略时用独立的种子分支抽取。 |
| 回读 | `VerifyFinishing.py` 核对阶段、占位、装饰、矿价、科技分配与实图可达距离。`VerifyStartRelations.py` 对照桥梁破损和可维修桥修复后的两张步行图。`VerifyAccessContinuity.py` 对照收尾前与 YRM 的实际步行分区，检查原有地面中仍保留的部分是否被切断。三者均可接受多个目录。`walking-connectivity.tsv` 仍按原定坐标报告可选目标。 |

地表覆盖先确定素材类别。`lighting` 后的 `finish-surface` 只执行一次 LAT 和 SmoothWater，再进入 `export-yrm`。对应证据为 `lat.tsv`、`smooth-water.tsv`、`finished.state`。

单图重放可用 [ReplayPlayCases.py](Tests/ReplayPlayCases.py) 选择[温和案例表](../docs/路网与岸崖联合求解研究/evidence/temperate-cases.tsv)中的名称。每个名称只生成一次，连同硬检、实际阶段、收尾和修桥前后的通行核对一起运行。传入未使用的输出目录。增加 `--strict-hash` 可对照该轮 Win32 Release 的 YRM 字节。

```powershell
python -B -X utf8 NewGenerator/Tests/ReplayPlayCases.py @assets --cli $cli --out Release/PlayQA/replay --case 174257-0003 t3 scenic
```

按需运行九个固定岛图用例，或用固定地形对照四个时段和两档湿润度。生成时使用新的输出目录。复核已有岛图时去掉该命令的 `--cli $cli`。按需追加 `--case t3 --case separate --case big --case arch`。桥损依赖实际桥位，`t3` 在改动前的版本也没有可维修断口，现核对木桥磨损、破损出图桥和瀑布分隔岛。`separate` 与 `big` 均须有真实断桥和两处维修端，前者还检查共享科技地基引入的路差。`team` 的两座中继岛单验桥头，居民仍是四岛各两人。`scenic` 要求至少三座互不相同且没有维修设施的永久断桥。

```powershell
python -B NewGenerator/Tests/VerifyIslandLayouts.py @assets --cli $cli --out Release/PlayQA/islands
python -B NewGenerator/Tests/VerifyEnvironment.py @assets --cli $cli --out Release/PlayQA/light
```

流程和边界见[独立地图生成器流程手册](../docs/独立地图生成器流程手册.md)、[岛屿与装饰回读](../docs/路网与岸崖联合求解研究/23-岛屿玩法和装饰回读.md)及[玩家关系和陆块连通](../docs/路网与岸崖联合求解研究/24-玩家关系与陆块连通.md)。

## 通用曲线避让回归

在 MapGenerator 目录运行以下命令。测试独立构建，输入只有区域、曲线、占位格和锁格。每个场景输出 `*-before.txt`、`*-after.txt` 和 `*-cells.tsv`，分别保存前后有向弧段、占位、传递深度与受阻格。用 `avoidance.png` 对照两侧形状。

```powershell
python -B NewGenerator/Tests/VerifyCurveAvoidance.py --out Release/TransportRewrite/step0/avoid-clean
python -B NewGenerator/Tests/DrawCurveAvoidance.py Release/TransportRewrite/step0/avoid-clean
```

### 原生窗口冻结与回接

从 MapGenerator 目录运行。脚本内置五个温和 200×200 输入及其窗口选择器，每次建立独立目录，默认用本项目的 Win32 Release CLI、温和 INI 和温和图块。可用 `--exe` 指向要复核的程序，指定游戏安装目录时加 `--game-root`。只测部分窗口时可多次写 `--seed`。

```powershell
python -B -X utf8 NewGenerator/Tests/VerifyFrozenWindowReplay.py --out Release/FrozenWindows
python -B -X utf8 NewGenerator/Tests/VerifyBackAccessMaterials.py
python -B -X utf8 NewGenerator/Tests/VerifyBatch20261224Repairs.py
```

先用 `NG_FREEZE_WINDOW` 录制指定窗口，要求录制进程成功发布整图。再用 `NG_REPLAY_WINDOW` 重建到该窗口，分别比较输入状态和单次求解结果。第一个窗口另改坏 `allOffsets` 做反向对照，预期结果不匹配且返回码为 3。脚本同时核查每窗额度和停止更新估价的前置条件。前四例要求指定窗口直接接通。154328321 若指定窗口失败，必须从之前已连接过的接头开始，沿连续的新链重新到达原出口，且录制进程仍要发布整图。上游曲线或窗口序号变化时，先核查输入摘要，再判断能否复用旧现场。

材质回归 `VerifyBackAccessMaterials.py` 需要上述 Release 构建和匹配的 `obj` 目录。它在临时目录中复用温和原生悬崖、砂地及过渡片，构造简化的保底子格和覆盖物规则，核对安全的普通地表优先、缺失或不安全的保底片禁用、模式字节和覆盖物分支。原图块和 INI 保持原样。

启用阶段快照和 `NG_SELECT_DIAG=1` 后，按 `native-selection-diagnostics.tsv` 的 `window_serial` 对照 `paving-cut-learning.tsv`。前者的 `reverse_settled` 和 `invalidated_returns` 分别统计反向估价结算和失效次数，`estimates_frozen` 表示此窗口停止继续更新估价。用 `paving-local-exchanges.tsv` 追踪回撤与回接。终图通行另核对 `walking-connectivity.tsv`、`cliff-back-access.tsv` 和 `cliff-backs.tsv`，后两表分别记录选用的通行地表及实际禁行格。

以下命令读已有输出目录，每个种子目录含 `map.yrm` 和 `stages/`。第一条检查矿区额度、实际覆盖物和对称分配，可追加多个种子目录。第二条专门核对连通性 48 的同岸分区样本、八个 6×6 核心和玩家间实际可达关系。

```powershell
$batch = 'Release/Batch20261224Fix/perf/totalK'
python -B -X utf8 NewGenerator/Tests/VerifyMineralAllocation.py "$batch/15885755" "$batch/243889055"
python -B -X utf8 NewGenerator/Tests/VerifyDividedStarts.py --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 "$batch/1047500871"
```

## 温和平地单路定向验证

在独立 Release 构建后，从项目根目录调用生产 CLI。输入文件只有两个出图需求，每行依次为图内最后一格的 X、Y、朝向图内的方向和地表标高。公路用 `--highway-demand`，北、东、南、西依次为 0、1、2、3，支持同轴、垂直、平行错位的两端。小路用 `--trail-demand`，北、东北、东、东南、南、西南、西、西北依次为 0 到 7，支持同轴和相交于整数格的直斜引导。端点后可附 `range n`，未写时记录 2，共享段继承各来源中的较小值。当前道路选片没有按这个数值截断绕行。`exclude x y` 明确禁止覆盖指定的图内格。这个文件不提供普通片、弯点或接法。以下命令的输出目录应当尚不存在，避免覆盖冻结现场。

```powershell
$dir = "Release/PathReplay"
python -B NewGenerator/Tests/VerifyPathCurves.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out $dir
$d = "$dir/east"
python -B Tools/PreviewHarness/preview_render.py "$d/roads.state" --mode normal --png "$d/normal.png" --no-analysis
python -B Tools/PreviewHarness/preview_render.py "$d/road-plan-unfilled.state" --mode normal --path-plan $d --png "$d/plan.png" --no-analysis
python -B Tools/PreviewHarness/preview_render.py "$d/roads.state" --mode framework --png "$d/framework.png" --no-analysis
```

单例可直接给 CLI 传入 `--width 64 --height 64 --cliffs 0 --water 0 --seed 4817 --highway-demand Release/PathReplay/east/demand.txt` 及素材、输出和阶段目录。将公路需求改为 `--highways 0 --trail-demand Release/PathReplay/trail-mixed/demand.txt` 可复查只有小路的直斜连接。单条需求不启用密度选线。核对 `planned-path-guide.tsv`、`confirmed-path-ports.tsv`、`native-selection.tsv`、`native-path.tsv`、`path-centerline.tsv`、`path-owners.tsv` 和 `readback-path.tsv`。测试在独立目录重编译带入口阻断的求解器并链接同一版 CLI 的其余目标文件，确认地貌提交后无法绕开公共选片。详见[执行记录](../docs/交通系统重写执行进度.md)。

同一份需求文件可在两行坐标后指定 `stop 0 source` 或 `stop 1 target`。0、1 为首末端下标，最后一项为必填的终止理由。获准的一端改用原生终止件的口格，方向仍朝向普通段。两端都可以终止。另可用 `loop`，此时两行表示环线两侧目标及行进方向，两个方向相反且与目标连线垂直。两种模式互斥。以下命令验证两种路的出图、许可终止、闭环、封口和损坏实图回读。

```powershell
python -B NewGenerator/Tests/VerifyPathEnds.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/PathEnds
```

复查 `paved-1` 和 `trail-both-1` 中的终止理由、确认端口、`path-stamps.state`、`path-stops.tsv` 和普通片归属。闭环用 `paved-reverse-loop` 与 `trail-loop`。普通成图、规划和框架的命令仍同上。受损测试在独立测试目录临时编译导出前修改子格的入口，正式程序不读取故障文件。

## 温和平地独立路线

同一命令可重复传入 `--highway-demand 文件`、`--trail-demand 文件`，每个文件一条需求。按出现顺序给实体和路线编号，首条为 0。近邻以实际原生接缝为准。图外可裁，图内每格必查。更新旧检查器后再运行，有意覆盖图内道路子格的反例必须同时被两个检查器拒绝。

```powershell
# 在单独的 PowerShell 进程内构建，避免检查器脚本切换调用方目录
pwsh -File Tools/BuildConnectionCheck.ps1
python -B NewGenerator/Tests/VerifyIndependentPaths.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/PathPairs
```

`parallel` 核对独立公路，`touching-trails` 和 `touching-mixed` 核对直接相贴的终止件，`adjacent-trails` 核对尖角裁片与中间隔一格的路头。`overlap` 和 `sealed` 查已指定端口的接片空间，`separated` 查整条路切断后继段时不提交。`pending`、交换顺序及反向需求均应找到保留纵路的北绕解。`lost-second`、`damaged-corner` 分别损坏整段和单格。阶段表、实占和回读均可按 `section` 区分。

## 实铺拓扑与混合小路坡段

在项目目录用已有的温和 `--stages` 输出复核。下面的 `$sample` 对应种子 1187836094、批次 20261218-174257 的 0003。替换成自己的阶段目录时也要保留同一张图的 `map.yrm`。只在该冻结需求上使用指定的焦点坐标。

```powershell
$sample = 'Release/CoupledQA/integrated8/check-174257/0003/stages'
$ini = '相关INI/temperatmd.ini'
$tiles = '../Release/MapGenerator-master/Tile资源/温和'
python -B -X utf8 NewGenerator/Tests/VerifyPavedTopology.py $sample
python -B -X utf8 NewGenerator/Tests/VerifyBoundaryFill.py --ini $ini --tiles $tiles $sample
python -B -X utf8 NewGenerator/Tests/VerifyTrailGrades.py --ini $ini --tiles $tiles --out Release/TrailGradeCheck
python -B -X utf8 NewGenerator/Tests/VerifyTrailCrossings.py --ini $ini --tiles $tiles --focus 170 99 $sample
python -B -X utf8 NewGenerator/Tests/VerifyApproachWindows.py
python -B -X utf8 NewGenerator/Tests/VerifyCurveArchitecture.py
```

- `VerifyPavedTopology.py` 可传多个目录。从确认和实铺两版半边表独立重建端口旋转、沿边顺序、两侧区域关系和标签，再逐站对照实际曲线。输出的面数变化、格角接触和获准退役的小环是观察量。[判定方法及冻结反例](../docs/路网与岸崖联合求解研究/15-确认图与实际闭合.md)。
- `VerifyTrailGrades.py` 使用独立 Release 对象。包含无崖翼普通坡面、混排转弯、相向落脚、示例、冻结 0003 和 0009 净空。`VerifyTrailCrossings.py` 核对生成的实际坡体与 YRM，整批运行时去掉 `--focus 170 99`，可以传多个目录。用 `CompareTrailNetworks.py --baseline 原批目录 --out 对照.tsv` 加相同的 `--ini`、`--tiles` 和阶段目录比较已发布的原图。原来没有 YRM 的种子单列生成结果。[顶点约束和输入范围](../docs/小路混合坡段求解.md)。
- 另跑 `Tools/CheckTerrain.py`、既有的阶段与地表、必要通行和道路回读检查。只验拓扑不能检出斜坡子片缺失或道路贴岸。区域步行目标的 `endpoint-blocked`、`disconnected` 独立计数。

### 指定目标的闭合道路

带 `loop` 的单路要求围住两站中点，并保持原引导方向。[闭环对照](../docs/路网与岸崖联合求解研究/21-闭合道路与绕数.md)保存实铺中心线与隔断反例。以下脚本包含正反向、小路与公路、断口、缺片和写图前损坏注入。传入 Release 构建目录中的 CLI，保留其同级 `obj`，从能使用相应 MSVC 工具链的终端运行。每次指定未使用的输出目录。

```powershell
python -B -X utf8 NewGenerator/Tests/VerifyPathEnds.py --ini '相关INI/temperatmd.ini' `
  --tiles '../Release/MapGenerator-master/Tile资源/温和' `
  --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --out Release/PathEndRegression
```

## 普通坡面与通行

GUI 的「斜坡」对应 `--slopes`。生成地形时显式传入此值，会同时设置普通起伏与悬崖坡型偏好。`--hills 0..100` 单独指定普通起伏，优先级与参数顺序无关。例如 `--slopes 80 --hills 0` 保留崖间坡口，关闭普通起伏。直接使用 CLI 时，两项均省略或导入 `--heightfield` 且未指定 `--hills`，普通起伏保持关闭。

`--terrain-wave` 调整岸崖平面走势、可变坡口内部形状和普通坡面的局部曲折。普通坡面先确定高低走势和道路角高，再在邻近的两层自由地面之间交换角高。满档交换数上限下调 30%，区域倍率在 0.70～1.30 间平滑变化。相同坡面输入下，各级顶点总数不变，单点最多改变一级。参见[示例对照和算法](../docs/普通坡面与道路.md#普通坡面上的波动)。对称图按同一规则处理，实际岸崖和固定端口仍受净空、原弧顺序与通行约束。地形覆盖有效菱形地图，允许延伸到 `LocalSize` 外。步行和桥路可达只使用按实际角高投影后仍在 `LocalSize` 内的单元。起伏参数不等于地图上坡格的面积百分比。

出生区同时保留同高可建面积、6×6 核心和半面积圆。按格心计算，`dx² + dy² ≤ floor(面积 / (2π))` 的格子不得有矿、建筑、树石、坡面或岸崖。平地道路、可建造的碎石、沙地、草地和铺地都可计入。普通坡面沿同层共享顶点向基地边缘逐步减弱，树木按八邻格距离逐渐稀疏。过渡宽度随实际出生区面积和位置变化，坡面与树木各用独立噪声。只锁定必要的平面，涂层在 `surface-cover` 阶段统一处理，`finish-surface` 再生成 LAT。

### 波动、坡面和出生区的对照

在新的输出目录运行下列温和样本。前三图只改 `--terrain-wave`，第四图用 `--hills 0` 关闭普通坡面。核对同一份引导线、入口和高地计划，比较实铺的弯段、坡格、可建涂层与实际步行距离。这里的单调性检查只用于回放这组输入。低密度下个别路类可能全程保持平坦。第五张用另一组原始参数（斜坡 98）同时检查小路与公路的真实变高和负例。

```powershell
$cli = './Release/NewGenerator/Win32/Release/NewGeneratorCli.exe'
$ini = '相关INI/temperatmd.ini'
$tiles = '../Release/MapGenerator-master/Tile资源/温和'
$base = 'Release/ReliefControls'
$common = @('--ini', $ini, '--tiles', $tiles, '--user-seed', '4083826654',
  '--width', '200', '--height', '200', '--land', 'inland', '--theater', 'temperate',
  '--water', '15', '--cliffs', '100', '--connectivity', '100', '--veg', '83', '--ore', '97',
  '--slopes', '11', '--roads', '100', '--highways', '50', '--surface-density', '53',
  '--wetness', '77', '--tech', '1', '--players', '8', '--start-area', '800', '--symmetry')
foreach ($case in '0', '50', '100', 'flat') {
  $dir = New-Item -ItemType Directory -Path "$base/$case" -ErrorAction Stop
  $variation = @('--terrain-wave', $case)
  if ($case -eq 'flat') { $variation = @('--terrain-wave', '100', '--hills', '0') }
  & $cli @common @variation --out "$dir/map.yrm" --stages "$dir/stages"
  if ($LASTEXITCODE -ne 0) { throw "Generation failed for $case" }
}
python -B -X utf8 NewGenerator/Tests/VerifyReliefControls.py --ini $ini --tiles $tiles --density 11 `
  "$base/0" "$base/50" "$base/100" "$base/flat"
$rise = New-Item -ItemType Directory -Path "$base/road-grades" -ErrorAction Stop
& $cli --ini $ini --tiles $tiles --user-seed 3548077443 --width 200 --height 200 --land inland `
  --theater temperate --water 1 --cliffs 100 --connectivity 100 --veg 22 --ore 85 --slopes 98 `
  --roads 100 --highways 93 --surface-density 16 --wetness 38 --terrain-wave 100 --tech 1 `
  --players 8 --start-area 800 --symmetry --out "$rise/map.yrm" --stages "$rise/stages"
if ($LASTEXITCODE -ne 0) { throw "Road grade generation failed" }
python -B -X utf8 NewGenerator/Tests/VerifyOrdinarySurface.py --ini $ini --tiles $tiles `
  --negative --require trail --require highway "$rise/stages"
```

### 普通坡面的局部曲折和出生区过渡

用没有岸崖、道路的温和图隔离普通坡面。沿用上节的 `$cli`、`$ini`、`$tiles` 和 `$base`。前三张固定起伏密度，只改波动。另三张在高植被下比较大出生区、最小建造核心和关闭普通坡面。每次使用新的输出目录。

```powershell
$plain = @('--ini', $ini, '--tiles', $tiles, '--seed', '4817', '--width', '120', '--height', '120',
  '--water', '0', '--cliffs', '0', '--roads', '0', '--highways', '0', '--ore', '0',
  '--tech', '0', '--surface-density', '0')
foreach ($case in 'pure0', 'pure50', 'pure100', 'near', 'compact', 'woods') {
  $dest = New-Item -ItemType Directory -Path "$base/$case" -ErrorAction Stop
  if ($case.StartsWith('pure')) {
    $options = @('--hills', '42', '--terrain-wave', $case.Substring(4), '--veg', '0')
  } else {
    $area = @{near='800'; compact='36'; woods='400'}[$case]
    $hills = if ($case -eq 'woods') { '0' } else { '80' }
    $options = @('--hills', $hills, '--terrain-wave', '100', '--veg', '100', '--players', '4', '--start-area', $area)
  }
  & $cli @plain @options --out "$dest/map.yrm" --stages "$dest/stages"
  if ($LASTEXITCODE -ne 0) { throw "Relief fixture failed $case" }
}
python -B -X utf8 NewGenerator/Tests/VerifyReliefDetail.py `
  "$base/pure0" "$base/pure50" "$base/pure100" "$base/near" --compact "$base/compact" --trees-only "$base/woods"
```

如有降幅调整前的同参数满档快照，可追加 `--previous-full <旧 pure100 目录>` 比对全部候选顶点。需要锁定路网比较时，在上面的检查命令末尾追加 `--road-probe $cli $ini $tiles "$base/road-probe"`。它使用当前 Win32 Release 的对象文件编译测试入口，仅把 `DeclareRelief` 接收的波动从 0 改成 100。此前铺路的波动仍为 0。检查原生道路横排、归属、进出标高和 YRM 道路回读相同，地面坡形有变化。正式 CLI 沿用统一滑块。

脚本从 `hills.state` 还原共享角点，检查各级角点数不变、单点限差、邻近的反向变化和档位递增时的嵌套关系。按 YRM 的实际出生区边界独立测欧氏距离，分带统计坡格与树木比例。整图的铺装、接缝、占位与回读仍由 `VerifyOrdinarySurface.py`、`VerifyFinishing.py` 和 `CheckTerrain.py` 核对。

### 坡口接回的原参数复现

下面的温和样本曾在 24 号线遇到一条可接片但会截断进路的链。用原参数核对 `solve-contours` 的局部记录及整张图的实走关系。不要把命中特定坐标、出现过一次回撤或耗尽特定数量的节点当成成功条件。若更新算法直接找到了合法链，分隔点记录也可以为空。

```powershell
$d = New-Item -ItemType Directory -Path 'Release/PassageControl' -ErrorAction Stop
$ini = '相关INI/temperatmd.ini'
$tiles = '../Release/MapGenerator-master/Tile资源/温和'
& ./Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini $ini --tiles $tiles `
  --user-seed 1742571352 --width 200 --height 200 --land inland --theater temperate `
  --water 15 --cliffs 100 --connectivity 100 --veg 36 --ore 79 --slopes 98 `
  --roads 100 --highways 6 --surface-density 89 --wetness 4 --terrain-wave 100 --tech 1 `
  --players 8 --start-area 800 --symmetry --out "$d/map.yrm" --stages "$d/stages"
if ($LASTEXITCODE -ne 0) { throw "Passage control failed" }
Import-Csv -LiteralPath "$d/stages/native-passage-cuts.tsv" -Delimiter "`t"
python -B -X utf8 NewGenerator/Tests/VerifyAccessContinuity.py --ini $ini --tiles $tiles --main-floors "$d"
```

`--main-floors` 用在预期各主要崖间关系全部连通的样本。独立重建规划时的同高区域与装饰前的实铺步行图，对每对目标核对原区域内保留下来的主体能否互达。保留面积最大的两部分并列时报告歧义。再逐区核对主体在最终 YRM 中确有保留下来的地面，且每对目标的两侧仍然互达。无主要崖间关系的布局可不产生调查文件，已有通行记录时缺文件仍报错。默认检查继续独立核对从结构地形到发布 YRM 的连通变化，另报被占用或变动的采样点。

`VerifyStrategicSymmetry.py` 包含相邻垂直桥头和反向岸线对照。`VerifySymmetry.py` 按实铺坡口弧和沿桥轴的首个有向交岸点排序，检查各通路的配对关系。`VerifyPassageRoles.py` 在同一组接口上继续核对断桥后的玩家分区。

### 无悬崖的普通坡面

以下温和样本关闭水和悬崖，只留下普通坡面、小路与公路。输出和阶段放在同一新目录，便于核对最终 YRM。

```powershell
$d = 'Release/HillsPlain'
$ini = '相关INI/temperatmd.ini'
$tiles = '../Release/MapGenerator-master/Tile资源/温和'
New-Item -ItemType Directory -Path $d
& ./Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini $ini --tiles $tiles `
  --width 112 --height 112 --water 0 --cliffs 0 --slopes 0 --hills 85 --seed 4817 `
  --roads 100 --highways 100 --stages $d --out "$d/map.yrm"
python -B -X utf8 NewGenerator/Tests/VerifyOrdinarySurface.py --ini $ini --tiles $tiles `
  --plain --crossing --negative --require trail --require highway $d
python -B -X utf8 NewGenerator/Tests/VerifyRegionAccess.py --ini $ini --tiles $tiles --out "$d/access.tsv" $d
python -B -X utf8 Tools/CheckTerrain.py "$d/map.yrm" --ini-dir 相关INI --tile-dir $tiles --report "$d/audit.json"
```

- `plan-hills` 在结构确认前申报可编辑范围。此时 `plan-hills-unfilled.state` 不得已有写入。`grade-surface` 在铺路、补桥和维修屋落位后一次提交。对照 `before-hills.state` 与 `hills.state`。此前的 `roads.state` 不包含本次起伏。
- `hill-goals.tsv` 记录必要桥路远端的高度范围。`hill-surface.tsv` 列出改变的子格。`hill-images.tsv` 对照拆分前后直道。`hill-owners.tsv` 与 `hill-roads.tsv` 由 YRM 回读恢复，后者的 `entry-level` 与 `exit-level` 可以直接确认一排是否升降。
- 加入悬崖和水岸时，去掉 `--plain`，只在确定有升降的样本上使用对应的 `--require`。普通坡面和已锁定的悬崖坡口可同图出现。固定件、桥台、实际岸滩净空、交点和转弯的占地不允许被新坡面拆散。详见[普通坡面与道路](../docs/普通坡面与道路.md)和[原批次记录](../docs/路网与岸崖联合求解研究/19-原批次与通行诊断.md)。

## 温和平地丁字口

先提供原路需求，再用同种参数传入一个支路文件。第一行为 `branch 0`，0 是被接入的路线号。第二行只给支路远端，格式与单路相同。比如 64×64 上用公路原路 `1 64 1 0` 至 `127 64 3 0`，支路远端为 `64 1 2 0`。程序从端口方向和偏移确定原路上的切口。支路文件可另列 `exclude x y`，也可给支路远端指定 `stop 0 reason`。提案拒绝原因见 `planned-path-edits.tsv`。

```powershell
python -B NewGenerator/Tests/VerifyPathBranches.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/PathBranches
```

对照 `initial-path-guide.tsv`、`planned-path-sources.tsv`、`confirmed-path-mouths.tsv` 和回读的 `path-junctions.tsv`、`path-moves.tsv`、`path-transits.tsv`。渲染同视角规划图时，在读取 `road-plan-unfilled.state` 的命令中追加 `--path-plan 阶段目录`。JCT 表示路口，EXIT 表示出图口。

## 温和平地路口演化

用 `branch 路线号` 和一个支路远端可以对已有直路或转角提出分叉。继续向同个原路提出另一个目标，可将已规划的丁字口升级为十字口。例如在上例追加一份第一行为 `branch 0`、第二行为 `64 127 0 0` 的公路需求，将从另一侧接入。两次编辑都发生在确认前。原路通行方向见 `path-transits.tsv`，全部允许通行见 `path-moves.tsv`。

```powershell
python -B NewGenerator/Tests/VerifyPathCrossings.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/PathCrossings
```

传入一份 `--highway-demand` 和一份 `--trail-demand`，支路方式可验证单侧混接。两份都用两个外端时，程序从原始引导线交点产生路口提案。例如 64×64 公路为 `1 64 1 0` 至 `127 64 3 0`，小路为 `64 1 4 0` 至 `64 127 0 0`。对照 `initial-path-guide.tsv` 与 `planned-path-edits.tsv` 的两组接管区间。

可重复传入 `--case` 运行单项。`upgrade` 验证第四臂，`corner` 验证从转角开叉，`diagonal` 验证斜向小路，`one-sided` 验证单侧混接，`through` 验证两条原路线共同切入，`neighbors` 验证相邻路口占位冲突，`short` 核对两个固定口间仅有一个可编辑引导点的情况。失败候选只追加提案记录。比较回滚前后全部原始状态、占位、候选记录、原生链和 YRM，计时表比较阶段和尝试编号。

## 温和平地多处切口

```powershell
python -B NewGenerator/Tests/VerifyPathGroups.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/PathGroups
```

给出三份完整需求，检查两条原本独立的平行路线经第三条路线接通。对照 `initial-path-components.tsv`、`planned-path-sources.tsv`、`planned-path-edits.tsv`、`path-transits.tsv` 和 `path-components.tsv`。脚本从解包的实际道路、接缝和路口重新构图，并在编码前移除两口之间的普通段验证拒绝发布。

可重复指定 `--case`。用 `merge` 单独检查分量，`paved`、`trail` 检查正反引用和联动拒绝，`recut` 检查共享段再次切开，`withdraw` 在真实入口的测试目标文件中调用整条路线撤销，`borrow` 检查两个混合口之间借用公路，`measures` 比较三次切入前后的全程转弯、长度及市场终止许可。双向引用见 `routes.tsv`，各路线的原始沿程见 `planned-path-references.tsv`。同视角规划图用绿色描边和 S 编号标识共享段。

以 64×64 平地为例，指定公路两端 `64 1 2 0`、`64 127 0 0`，另一个小路文件给出 `111 48 6 0`、`112 80 6 0`。同向的两个目标向内投影到同一条完整公路，平行的两段小路可以经两个实际混合口接通。对照 `initial-route-line.tsv`、`planned-route-line.tsv`、`confirmed-route-line.tsv` 和 `route-line.tsv` 查看全程半格轨迹。对应的 `route-measures.tsv` 含两端节点、中心线格长、方向变化次数和原始终止许可。

## FA2sp 选区补全

在地形生成器的「地图生成」页取消「整图生成」，用矩形或多选给出可编辑范围，保留已有道路、岸线、崖壁、坡口、瀑布或桥梁，点击「应用」。一格也可以提交。只想修复结构时可把新增地貌和装饰密度调到 0。整图生成依然使用普通新图入口。选区补全只验证过温和地形。

在平地上只摆放几块完整的原生崖片或岸片就可以开始。选区应覆盖希望补上的弧段和需要改变的地面。岸线和崖线先按端口方向拼合，再按闭合后的真实边界确定水面和高差。两个背向的岸片可以各自成圈，同向断续岸片也可以接成同一条线。小圈不设面积门槛，四个岸角能围成一个不含独立水格的池塘。

要画一条穿过选区的河，在入口和出口各放一对同高度的岸片，让两片的水侧相向。框选或多选时让边界穿过岸片中间，每片只向区内露出一个端口。中间可以再摆几片岸来引导转弯。点击「应用」后，两岸分别连接，水面铺到选区边界。无需预涂水，未选部分保持原样。

只切到一个河口时，两岸可以沿其余岸片在区内汇合。若两侧朝向实际地图边缘且有接片空间，也能分别通到图边。换到相邻选区，可从上次保留的外侧端口继续画。只切到单侧岸线时可以先接岸片，等两岸能确定水域后再填水。转角要容得下原生图块的完整足迹。

手铺地块的编号、子格和高度保留。补到旧地块的两端时，选片会核对真实接缝，尽量换用不同的原生图块。极窄缺口可能只有同款能放入，此时先保证接通。完整地块的多个子格共用同一编号，检查时按整片计数。

- 悬崖斜坡可以只放坡翼。两翼决定宽度、错位和朝向，已有踏面也会被核对。只留一侧时可推算另一侧。请把坡顶、坡脚和希望抬高的区域选进来。若两翼之间有受保护的格子，补全会保留缺口。
- 瀑布可以从一个端头、一片中段或一对端头开始。两端已放好时按它们的距离补中间。涉水悬崖可配合过渡片和岸片使用，低位过渡也可以单独放。无需先涂水。
- 木桥和公路高架桥可以用两端桥头定向。也可以在空地上完整选中一端桥头或完整公路桥墩，给另一端留出接岸和引道空间。已有桥面、破损墩和断口按原桥修补。两端桥头需要同轴，桥面覆盖层、桥下地面和桥台分别核对。

一片涉水过渡和一片独立水崖拐角也能一起定形。补全沿水崖接到拐角，从另一端接回陆崖和岸线。两个涉水桥头背后有足够空间时，两端可以各自围成高地，外圈接岸。背后较窄时，可以把两岸沿桥跨相连，在桥下围出水面，外侧用陆崖落回原地面。两种布局都要给引道和接片留出实际占地。

在画面上纵向框选一段悬崖时，选区在地图坐标里可能是一条斜带。即使两端同向且相距多行，也可以只圈这一段。引导线会按两端各自的空间折返，给急弯留出横向接片位置。两组互不接触的选区可以各自闭环。贴近回弯的留空格会引导绕行，紧贴高侧且放不下原生接片时保留原状。

只选到一条未闭合的岸线或崖线时，补全先接这一段。除两岸已确认的河口外，若填面会在选区边缘制造断层，连通的那一面暂时保留原值。之后选中整圈及内部再点「应用」，即使已经没有裸露端口也能填面。多选留洞和物体占用可以成为内岛或低地，前提是原生图块有完整的落位空间。多组已有小路路口按实际出口连路，无需再放一遍连接路段。

编辑器在临时目录写入 `selection.tsv`，把它和温和资源交给同目录的 `NewGeneratorCli.exe`。只有选中且可写的格子可以变化。未选格提供邻接关系。已有结构保留，桥面可以覆盖经核准的无覆盖物水面或岸线。隐藏格、物体占用、已有覆盖物和选区中的洞都不能借用。无法放下完整固定件或无法满足接缝时保留原状。不必按玩家数、对称或出生区设置新图。

已刷沙地的选区也能接悬崖。温和地形的沙地对应 `GreenTile`。CLI 根据当前地形配置识别 `RoughTile`、`SandTile`、`GreenTile`、`PaveTile` 和各自的 `ClearTo*Lat` 过渡地表。只有无占用的单格平地可以让位给新结构。没有铺上结构或填水的平地保留原图块和过渡图案，随高地升降。已有道路、桥头、坡面和岸片仍是固定件。

多人地图保护路径点。空地和上述平地上的路径点可以随高地升降，但必须保持干燥且能落脚。单人任务的路径点仅记录位置，不占用地面。两种模式都保留路径点的编号与坐标。路径点与建筑、覆盖物等重叠时，其他对象的保护照常生效。已有岸片紧贴受保护位置时，补全会保留没有接片空间的开口，继续处理同选区可接通的部分。

「地形波动」控制开阔处长段的侧向弯曲。种子相同时，短接缝与狭窄通道优先对接，长段随波动加大而有更大的绕行余地。选择范围包含地图实际菱形边缘时，悬崖、岸线、小路和公路可以接到边缘。普通框选边缘、多选留洞和可玩区边线不能代替地图尽头。瀑布的上游和下游分别按对应标高规划，外圈转弯会给河岸留出空间，无需先画水格。

桥头两翼放有涉水过渡时，补全会按过渡片上的陆崖、水崖和岸线三个接口接回桥头，并给桥后的高地与引道留出空间。只放一翼时可推算另一翼。完整公路桥墩保留墩顶路面，桥面从两侧接上。单侧断墩决定断口方向，水下残墩留在断口内。无需先画水面。断桥仍保留原来的破损，桥下和两端必须有合法的落脚空间。

原有破损公路直段也能引导新路。多选边缘只露出公路中线时，必须给下一排完整路幅留出写入空间。若缺少一侧，保留这个开口，同时补全其他可接通的结构。同一片选区再次应用时，已经完成的桥、岸线和公路周围不会再随机生成一片地形。

### 文件与直接调用

第一行是 `FA2SP_SELECTION V W H N`。`V` 可以是 1 或 2，`W H` 为原图宽高，`N = (2*W-1)*H`。之后每行按空白分隔，完整菱形的每格恰好出现一次，不含列名。

```text
x y tile subtile level overlay overlayData selected occupied
```

- 坐标按 IsoMapPack5 顺序写入。在 FA2sp 一侧对应 `Y X`，只在输入输出边界转换。
- `selected` 取 0 或 1，表示选区。两版均以 `occupied=0` 表示没有附加保护，`occupied=1` 表示整格只读。空地使用 `tile=0, subtile=0`，输入 `tile=65535` 也按空地编号处理。已有高差保留在 `level` 中，超过 14 的格子只读。
- 第 2 版额外允许 `occupied=2`，只适用于选中、无覆盖物且高度合法的空地或上述单格平地。宿主读取地图的多人属性，仅对多人图上只有路径点标记的这类格子赋予此权限。单人任务忽略路径点本身，仍按所有其他占用计算权限。该格可以随高地改变高度，不能铺图、淹水、加物体或覆盖物。标记和原来的地表编号由宿主保留。没有这类格子时仍发第 1 版。
- `overlay=-1` 表示无覆盖物。0 到 254 随地形回传。扩展覆盖物编号不能无损写到原版覆盖层，留在编辑器原位并保护该格。
- 返回的 YRM 供宿主回读。地形和原版覆盖层包含全图上下文，物体部分只含本次新增项。请将改动合并到原图，直接拿它替换原地图会丢失原物体、触发器等内容。CLI 不接收编辑器里的玩家或触发器定义。

以下命令在 MapGenerator 根目录执行。令 `$assets` 指向已解包的温和资源目录，`$case` 指向含 `selection.tsv` 的案例目录。用新输出路径运行，避免把已有文件误认为本次结果。编辑器不传 `--stages`，示例开启它供检查。

```powershell
$cli = Resolve-Path .\Release\NewGenerator\Win32\Release\NewGeneratorCli.exe
$source = Join-Path $case selection.tsv
$header = (Get-Content -LiteralPath $source -TotalCount 1) -split '\s+'
& $cli --ini "$assets/temperatmd.ini" --tiles $assets --width $header[2] --height $header[3] `
  --complete $source --user-seed 41 --players 0 --tech 0 --ore 0 --vegetation 0 `
  --surface-density 0 --cliffs 0 --water 0 --roads 0 --highways 0 --slopes 65 --connectivity 100 `
  --stages "$case/stages" --out "$case/map.yrm"
if ($LASTEXITCODE) { throw '补全失败' }
python -B NewGenerator/Tests/VerifySelection.py $case --assets $assets
```

### 定向回归

用 `SelectionSketchCases.py` 在空白温和地图上从原生图块生成输入。脚本不预涂高差或水面，不传 `--stages`，逐次回读导出的 YRM，核对子格、受保护格、端口互配和图块所属的连通分组。可用 `--case shore-bend` 单测无独立水格的小圈，`--case pair-ponds` 单测双塘，`--case water-steps` 检验连续四次接岸再填水。可选的 `--source` 专用于带八个中心起点的 80×80 稀疏悬崖样图，只读取该文件。

```powershell
python -B NewGenerator/Tests/SelectionSketchCases.py --cli $cli --assets $assets --pieces
python -B NewGenerator/Tests/SelectionPaintCases.py --cli $cli --assets $assets
python -B NewGenerator/Tests/SelectionSeamCases.py --cli $cli --assets $assets
python -B NewGenerator/Tests/SelectionEdgeCases.py --cli $cli --assets $assets --jobs 3
python -B NewGenerator/Tests/SelectionCrossingCases.py --cli $cli --assets $assets --jobs 3
python -B NewGenerator/Tests/SelectionSketchCases.py --cli $cli --assets $assets --source "$qa/地形自动补全.yrm" --case source --case source-steps
python -B NewGenerator/Tests/SelectionSketchCases.py --cli $cli --assets $assets --source "$qa/地形自动补全.yrm" --case source-east --case source-west --case source-separate --case source-hole --case source-pinched --case shore-slanted-hole
```

`SelectionPaintCases.py` 比较两组双崖草图在空地和 68 种普通平地图块上的补全结果，核对局部连接、闭环、高差、原图块、重复应用、路径点与选区内的孔洞。另用带桥墩的涉水高架桥对照空地和沙地上的桥面、水面及桥头。脚本回读各阶段快照和最终 YRM。

`SelectionEdgeCases.py` 在温和地形上回读 120 份 YRM，核对单人和多人路径点、斜切选区、带障碍和不同朝向的瀑布、分离选区、四边与角点、波动和种子。涉水样例覆盖过渡片与独立水崖、成对桥头的宽窄选区、出生点在选区内外时的视野、偏移和分离选区及两组同时补全。河道样例通过真实岸片端口及水格的四邻接验证两岸和水面，覆盖单端开口、穿越两侧的河道、转角、并排双河、相邻选区续接、重复应用和延伸至地图边缘。可用 `--out` 指定空目录，保留每次输入与成图。该脚本按真实 TMP 校验地图内的子格，并检查常规调用没有附加文件。原图中受保护的缺口按输入对照检查。

`SelectionCrossingCases.py` 从温和地形原生帧构造桥头、完整桥墩、断墩、残墩、涉水过渡和路网。默认执行 318 次应用，从成图重建原生接口并逐格检查桥面、断口、支撑、桥下水道、引道、原件保护和重复应用。用 `--source` 指向原始的「地形自动补全-失败4.yrm」可核对输入的十件地块和八个起点。可按以下组合单独运行。

- `--case editor-284-all --case editor-283-slant --case triple-283` 检查原图、窄选区完整桥墩和三桥组合。
- `--case partial-284-16 --case partial-lane-284` 比较只差一格路肩的两个多选范围。第一组保留无法落下三格路幅的开口，第二组要求两段错位公路实际连通。
- `--case protected` 检查选区洞、物体、错轴、空间不足及残片恢复。

`VerifySelection.py` 检查阶段、受保护格、原生足迹、覆盖物和 YRM 回读。加 `--require-connected` 要求所有暴露端口接通，`--no-blocked` 排除已回滚的铺装。只在原图唯一确定时加 `--strict`。普通曲线或有同接口替代图块的固定件可以得到不同的合法解。整图地形检查另用 `Tools/CheckTerrain.py`。

在 Win32 开发者 PowerShell 中先构建 Release。令 `$qa` 为独立验证目录，`$qa/reference1` 与 `$qa/reference2` 分别放置 100×90 和 200×200 参考图的 `map.yrm` 与完整 `stages`。生成用例时保留原始快照，并给各批次使用新的输出目录。

```powershell
$t = 'NewGenerator/Tests'
python -B "$t/SelectionCases.py" --qa $qa --assets $assets
python -B "$t/VerifySelectionProtocol.py" --cli $cli --assets $assets "$qa/cases/reference1-road-one-frame"
python -B "$t/SelectionRampCases.py" --out "$qa/ramps" "$qa/reference1" "$qa/reference2"
python -B "$t/SelectionRampCases.py" --together --out "$qa/groups" "$qa/reference1" "$qa/reference2"
```

`SelectionRampCases.py` 还支持 `--margin 2`、`--keep-wing 0|1|both --assets $assets` 及 `--sample-frames $assets`。单独运行其中一种。对输出的各子目录执行上面的直接调用。另有 `SelectionFixtureCases.py`、`SelectionNetworkCases.py`、`SelectionComposite.py` 和 `SelectionBridgeCases.py`，用于预放固定件、空地路网、多处同时切断和桥梁的完整恢复或拒绝场景。

用本次构建的 `CliffRules.obj` 枚举实际目录。下面的 `$tileDir` 与 `$rampDir` 分别为检查器使用的原生温和 TMP 目录和坡口资源目录。整件移除后只有高度、子格、接口和独立检查全通过，才能接受等价图块。

```powershell
$obj = 'Release/NewGenerator/Win32/Release/obj/CliffRules.obj'
cl /nologo /std:c++20 /EHsc /MD /O2 /Gy /utf-8 /c "$t/SelectionCatalogue.cpp" "/Fo$qa/SelectionCatalogue.obj"
link /nologo /OPT:REF "/OUT:$qa/SelectionCatalogue.exe" "$qa/SelectionCatalogue.obj" $obj
& "$qa/SelectionCatalogue.exe" "$assets/temperatmd.ini" $assets "$qa/reference1/stages/finished.state" "$qa/catalogue"
python -B "$t/VerifySelectionCatalogue.py" --cli $cli --assets $assets --cases "$qa/catalogue" --out "$qa/connected" --jobs 3
python -B "$t/VerifyFixtureRepairs.py" --cli $cli --assets $assets --source "$qa/connected" --mode single --out "$qa/single"
python -B "$t/VerifyFixtureRepairs.py" --cli $cli --assets $assets --source "$qa/connected" --mode body --out "$qa/body" --tile-dir $tileDir --ramp-dir $rampDir
python -B "$t/SelectionFixedSketches.py" --cli $cli --assets $assets --cases "$qa/catalogue" --jobs 3 --out "$qa/fixed-sketches"
```

`SelectionFixedSketches.py` 从平地重组固定件，默认按编辑器示例参数运行。去掉 `--out` 可检查普通调用只产生 YRM。可用 `--group ramp`、`--group falls`、`--group coast`、`--group start`、`--group neighbors` 或 `--group reject` 选测，`--zero` 把新增密度和连通性等滑块置零。负例要求原图保持不动。正例核对输出的原生帧、已铺地块、坡面、标高和桥面。其中 `screen` 保留 C1、C20、R1、R2 四件，`screen-crop` 改用斜向选区。`SelectionSeamCases.py` 逐片比对两端同款和异款的 136 组缺口。宽度在四格以内时独立枚举原生足迹，核对同款接点的最少数量。更宽的用例要求新旧接点没有同款。

## 从现有界面生成

分别编译独立 CLI 和 `Gui/MapGeneratorGUI.csproj` 的 Release 配置。启动 `Release/MapGeneratorGUI.exe`，在「生成器」中切换到「独立生成器」。界面使用完整参数调用 CLI，种子、尺寸、水量、悬崖密度、地形波动、连通性和斜坡保持生效。`--highways`、`--roads` 控制公路和小路密度。`--players` 和 `--start-area` 参与岛屿配额、随机图幅、实际出生区和经济分配。平地自动路网、定向地貌避让和单路跨普通崖已验证。含悬崖的原界面兼容对照 2829013388 已按原参数通过，详见[执行记录](../docs/交通系统重写执行进度.md)。预览由现有渲染器读取已导出的 YRM。

步骤 19 的[本机测试版](../Release/TransportStep19/MapGeneratorGUI.exe)与原 GUI 目录分开。打开后默认选中「独立干崖」，沿用原配置的随机项、批量、游戏、地编与输出路径。仅验证温和内陆。需要复现已通过的 200×200 整图时关闭随机尺寸、随机种子和密度随机，设种子 2829013388、8 玩家、悬崖 100、公路 80、小路 70、斜坡 60、水量 0、连通性 0、地形波动 50。[实际调用记录](../Release/TransportRewrite/step19/gui-smoke/gui.log)含完整参数。另有 3 组原输入规划未通过，详见[执行记录](../docs/交通系统重写执行进度.md)。

`--connectivity 0` 是 CLI 默认值。1 至 49 按比例选择通路。50 起要求主要陆地区域可达，超过 50 要求队友连通，80 起允许跨独立队伍的岛间连接。两侧各有至少 50 格 `LocalSize` 内连续同高干地时，登记主要陆崖目标。规划先满足必要通行，再按连通性安排额外入口和过水通道。对称坡口按完整组分配，宽度偏好随 `--connectivity` 和 `--slopes` 提高，实际采用各侧都放得下的坡型。宽度编码 0 代表最窄型。完整生成在 YRM 回读后核对要求的通路，不可达会阻止发布。

`--stages` 下的 `main-cliff-access.tsv` 保存规划目标，`ramp-seat-diagnostics.txt` 记录放不下的坡位。`walk-regions.tsv` 为每个终图步行分区给出编号、平格数、示例坐标与标高。`walking-connectivity.tsv` 逐对记录端点和所属分区。`connected` 表示同区，`disconnected` 表示异区，`endpoint-blocked` 表示原采样点不再可走，分区编号为 0。CLI 汇总中的 `major-components` 只统计至少 50 个平格的分区，`disconnected` 和 `blocked-endpoints` 都按目标对计数。

实体图幅 `W×H` 对应编辑器默认 `LocalSize=3,5,W-6,H-11`。实铺岸崖从超过 30 格的拟合直线跨度或圆弧弧长起检查。拟合容差从 30 至 125 格均匀增长，直线从 0.40 增至 1.80 格，圆弧从 0.32 增至 0.75 格，之后保持各自上限。整段拟合失败后仍会移动和缩短检查窗口，两侧连续的单调区段分别按自身长度判定。波动 0 至 100 都适用。`paving-retries.tsv` 记录需要重选的原生岸崖区间。独立 YRM 检查器的 `shore_macro_monotony` 和 `cliff_macro_monotony` 使用同一判定。

自动坡口的有效宽度取坡宽和所接管的格边数减六的较大值。连通性 50 及以下只选长度至多 10 格的坡口，51 至 100 逐步释放长坡配额。100 档长坡配额为原来的五分之二，总配额为原候选容量的三分之二，并保留已选中的连接坡口。每张图的有效宽度超过 15 格的坡口最多两个。显式指定的坡口也计入这两个名额。

`--cliffs 100` 按约占干地 31% 的目标规划结构高地。大型主体布局的目标约为干地的 50%。高地底部的实际占地只计一次。先按噪声和已有高地选定台地，再沿相交的河岸、湖岸或海岸确认涉水段。上层台地只使用裁切后仍有支撑的部分。贴边台地可以延伸到图外，裁切后的开放崖线沿原有接片流程铺到图边。选形时给两个图边出口留出各自的接片空间。

`--water 0` 是 CLI 默认值。水量沿用旧版分段的面积目标，实际面积取决于地图边界和岸线净空。低中水量由主河、合适的支流和闭合湖泊分配预算。高水量在封闭大湖、单边开口水域、含四角布置的沿边水域之间按条件选址。普通主河从图边出发，按流向在二维空间推进，按每处局部切向决定左右两条有向岸线及沿程河宽。中低水量允许主河提前收口在封闭湖盆内，两岸与湖盆合为同一条外岸。湖岸和普通悬崖使用同一个形状函数。河湖共用同一基准水位，沿可玩边界裁切之后校验河道连续性。普通水岸在首铺中优先采用同向六格以内的走势，连续横移一格的岸块仍以两块为限，砂滩随岸块一并提交。S41 和 S42 由原生模板自己的最小与最大沙地足迹决定覆盖，分别为 7–15 格和 11–26 格。选片先验算最小足迹，裸露的同高干地在填充后铺沙。同高原生岸块的干侧可覆盖沙地。普通坡面和不同标高的陆地不能直接接岸，水崖通过三端口过渡件与岸线接续。第二层只在有净空的格子延展。

普通崖坡沿引导线选址和绑定原弧。两翼可以同侧对齐或错位，宽度随可用崖线和实际占位选择。坡面支持起伏、90° 转角、180° 回转、270° 绕坡和 360° 绕坡。转角按途经真实踏面的累计转向读取。坡翼和双级坡面使用温和剧场的原生图块，坡口定稿时同时保留临近层级的崖脚或崖顶用地。用 `--ramp-moves <文件>` 可重放坡口偏移。每行写 `原入口X 原入口Y 位移X 位移Y`。规则矩形回归用 `117 74 0 10` 将坡口向高地内移 10 格，生成器保留原弧归属，在两个实际端口接回崖段。

坡口选好后，`--terrain-wave` 在确认占位前调整两翼之间的踏面。额外侧移预算从 0 档的 0 格线性增长至 100 档的 6 格，50 档为 3 格。允许已测出的原生踏面中线替换两翼之间的原弧区间，曲线两侧地表随之调整。实际侧移受原生坡型、用地和通行约束。两翼图块、崖线端口和原坡顶坡脚沿用选址结果。指定直坡的回放会保留两端方向，波动 0 可重放平直踏面。`ramp-courses.txt` 的 `tread-wave` 记录实际采用的中段偏移。

坡面纵向仍跨四级标高。波动 0 沿用连续四级坡面。每个中间标高沿坡宽每隔 3 格独立取样，样点之间线性插值。同一层不同位置的平段可以有不同进深，100 档可多出 0 至 3 格，中间档按波动缩放后取整。平段向固定坡翼和落脚点收窄，候选仍核对共边顶点、实际足迹和 `LocalSize` 内的上下坡路线。

`--straight-ramps <文件>` 可重放显式规划的原生直坡。每行依次写轮廓编号、原切口首末边序号、朝外方向、实际入口 X 和 Y、坡面宽度。按 `raw-guides.txt` 从 0 开始编号，回接实际坡口后定型两侧崖线并更新序号。朝外方向按上、右、下、左记为 0、1、2、3。斜线回归用 `0 162 189 0 156 124 9` 固定实际直坡，原切口两端位于不同的 Y 坐标，坡翼都固定在 Y=124。指定宽度 10 至 12 时从原切口两端构造平行坡，保留两翼的法向错位。接线为两个端口各算一段投影窗口。`--ramp-moves` 在引导线定型后施加偏移。

记录末尾可写 `parallel`，用原切口的两个端口确定原生平行坡的错位量。窄坡回放用 `0 85 96 0 95 104 4 parallel` 明确指定原坡，再用 `--ramp-moves` 对已指定的坡口施加偏移。

独立 CLI 可以在当前工程树内自动找到温和素材。若随 GUI 放到其他目录，可将 `NewGeneratorCli.exe` 放在 GUI 同一目录，将 `temperatmd.ini` 放在 `NewGeneratorAssets` 下，把解包的温和图块目录完整复制到 `NewGeneratorAssets/tiles`，包含道路、桥头及地貌素材。GUI 预览还需同目录的 `MapGeneratorCli.exe` 和 `CncVxlRenderText.dll`，以及有效的地编和游戏目录。独立使用时也可明确传入 `--ini` 和 `--tiles`。

## 生成顺序和阶段快照

从 `Main.cpp` 的 `TerrainGeneration::Generate` 可顺序读到每个阶段。`water-plan` 生成水域引导线，`plan-waterfalls` 划分上游河段与台地，`plan-guides` 完成台地选形、融合和岸崖重组，`region-levels` 提供标高和水域查询。给出 `--highway-demand` 或 `--trail-demand` 时，`road-plan` 生成普通路径引导线。`plan-ramps` 选择并定型坡位，`plan-water-bridges` 安排原生浅水桥，地面公路桥沿用原两岸交点和已切入的路径端口。已有高地间允许规划公路或木质单跨高架，桥头共用悬崖固定件的切口与回接。`confirm-structure` 确认各固定件的原弧、端口与占位。`stage-key-terrain` 登记包括终止件的固定原生子格。`solve-contours` 按曲线、端口和足迹选择原生接片，交接实铺边界。`fill-structure-surface` 根据闭合边界和两侧属性写出普通地表，随后叠加原生结构并检查固定件。`commit-structure` 一次交接结果，有路径时 `pave-roads` 调用同一个选片器。候选 YRM 通过回读后，`report-connectivity` 统计终图分区，随后发布。 [流程手册](../docs/独立地图生成器流程手册.md#实际执行顺序)

`--stages` 输出真实执行的 `pipeline.tsv`。`unimplemented` 表示预留阶段，`skipped` 表示本轮没有相应结构。`raw-guides.txt` 和 `guides.txt` 分别保存定型前后的陆崖引导线。岸线在 `water-plan` 初步定型并据此计算预留，`original-shores.txt` 保存切段前的岸线，`shore-guides.txt`、`shore-owners.tsv` 和 `water-regions.tsv` 保存定型岸线、水域归属及河道沿程。`finalize-guides` 验收全部引导线的 30 格走势约束，随后才选坡和确认结构。`planned-water.tsv` 与 `height.state` 是规划区域查询的调试快照，`paved-water.tsv` 是实际岸线闭合后填出的水面。`confirmed-contours.txt` 和 `confirmed-ramps.txt` 保存确认数据，`ramp-stamps.state` 预览已登记的固定件。`contours.txt`、`ramps.txt` 和 `cliffs.state` 记录实际接线、坡口区间及首铺子格，`paving-owners.tsv` 记录各结构子格所属的原弧，`ramp-courses.txt` 记录坡面的累计转向、两翼错位和步行路线。`--heightfield` 可导入冻结高程用例作为初始引导，首行为宽和高，每个后续记录为 `x y level`。

`plan-ramps-unfilled.state` 与 `plan-water-bridges-unfilled.state` 记录选址后的空白地块工作区。`ramp-stamps.state` 和 `water-bridge-stamps.state` 保存已锁定的固定件。`native-paving.state` 保存固定件与原生岸崖，`native-paving-contours.txt` 保存实铺边界。`region-fill.state` 和 `region-fill-water.tsv` 保存叠加原生结构前的首次填充。

`planned-ramps.txt` 保存偏移和踏面塑形前选中的坡位与原弧区间。规划阶段把偏移后的实际端口接回所属弧段，并在接受新踏面时同步更新分区曲线和派生标高。`confirmed-ramps.txt` 的区间索引指向 `confirmed-contours.txt` 中已回接的固定段，两端与登记原生坡翼的端口一致。

`relief-regions.tsv` 保存曲线定型前各台地的实际图内面积、父区域及合并来源数。`water-regions.tsv` 的 `contains-lake` 表示水域包含湖盆，带中线的水域可同时含湖盆和支流。`water-regions.tsv` 的 `lake-mouths` 记录主河在湖内的终点。`river-branches.tsv` 继续记录支流汇入点和沿程。偏移回归在确认曲线上核对接线范围，在 `paving-draft-contours.txt` 和 `paving-draft-ramps.txt` 对账受保护的固定段，再用 YRM 回读验证实际端口和通行。`native-curve-timings.tsv` 分条记录各曲线的实际耗时和结果。`native-passage-cuts.tsv` 列出接片阶段实际截断步行联系的成组接触格、窗口端口、扩展次数及窗口结果。设置 `NG_P1_DIAG=1` 时另写出 `native-passage-witnesses.tsv` 与 `native-passage-owners.tsv`（各失败候选的独立通行证据及断点对应的候选/已铺/固定归属），设置 `NG_WALK_DETAIL=1` 时采集观察区域采样与坡道落脚可达快照（默认关闭）。`entry-cut` 和 `unresolved` 均为局部窗口结果，可继续通过相邻弧的已有回撤处理。[冲突解释与回撤方向](../docs/独立地图生成器流程手册.md#已经接上但会断路的窗口)

`plan-water-bridges` 规划原生浅水桥。引导线阶段按连通性保留成组的浅窄段，部分湖盆可用水量允许时会规划入湖支流。普通湖面、海面不提供桥位。扣除两岸的湿侧后，露水宽度至多一格。已有公路桥和坡口计入步行距离。过桥走五格，在 `LocalSize` 内须节省超过 15 格，或原本无法互达。对称岸段按实际端口和环上次序配对，整组检查落脚、通行权限和间隔后一起回接。每座桥用两个岸线区间和四个端口，普通岸片仍在 `solve-contours` 选取。用 `water-bridge-sites.tsv` 核对候选组、过桥前步数和拒绝原因，再查 `confirmed-water-bridges.tsv`、`water-bridges.tsv` 和 YRM。

`TerrainRules/CliffRules.cpp` 包含陆崖及 42 种原生水岸端口。有效子格、相对标高和材质从剧场素材读取。普通岸崖、`SHORE41`、`SHORE42` 和局部回撤使用同一个原生端口搜索和 `TraceNativeArc()`。选片依据引导线、原生接边和真实足迹。首铺闭合后才从曲线两侧写出水面和标高。 [原生端口出处](../MapGenerator/MapGenConnections.h)

`ramp-layout.state` 和 `ramp-layout-contours.txt` 在坡口选址前记录派生标高及实际候选轮廓，供失败时回看。主要陆崖缺坡时，日志依次列出候选的水域净空、占位、间距、主平地和坡宽筛选结果。

必要坡口先调查各区域对的实际候选，再为缺少通路的区域对安排可编辑净空。候选足迹提交给 `ContourEditor`，相邻曲线按局部范围腾位，所属原弧接到两个实际端口。确认前从两侧同高干地扣除候选坡面占格，再检查落脚点是否仍能走到区域内部。`ramp-clearance.tsv` 记录已采用的坡口实体净空。放不下坡口时保留诊断，其他区域继续选址。`paving-wave.tsv` 记录每条岸崖实际采用的波动档和跨转折段数，`paving-style.tsv` 记录实铺线的 10、15、20 格窗口以及近直线、近圆弧数量。`paving-retries.tsv` 用曲线编号、坐标、动作和原生原因记录局部接片和候选被拒绝的原因。`timings.tsv` 和 `paving-timings.tsv` 分别记录生成各阶段及首铺各部分的耗时。

湖面和普通台地用 `NoiseRegion::SelectLandform` 选形并提取轮廓。`TerrainCurve::PrepareCourse()` 通过 `ContourEditor` 提出候选走线与区域查询的变化，并给相邻曲线留出原生接片空间。陆崖、湖岸和河岸的 `Pave()` 调用同一个私有成员 `SelectTiles()` 搜索原生接片。`BoundaryProfile` 和图块目录提供图块族、子格适配和样式约束。选片按半格步长比较实际端口的弯折结构，历史跨相邻区间并考虑闭环接缝。受阻窗口可以在原端口之间改线，或和相邻临时窗口合并重选。地表侧别沿实际能够承载边界的原生边传播，未通过验算的局部改线及占格随窗口撤回。接片只核对固定件所需的局部通行，不读取区域连通目标。首铺失败保存 `failed-paving.state`、`failed-paving-contours.txt` 和 `failed-paving-water.tsv` 工作稿。

实铺因宏观走势超限被拒绝时，`blocked-macro-reach.tsv` 保存量测起止点、长度和实际原生端口链，`blocked-macro-reach.state` 保存当次原生图块快照。

原生相邻端口索引仅向 `TerrainCurve` 开放。已搜索的端口链通过 `NativeBoundaryChain` 交给公共窗口投影。日志中的 `project-native-arc`、`project-native-window` 记录普通弧段和大岸片采用的实际边界。`python -B NewGenerator/Tests/VerifyCurveArchitecture.py` 运行调用顺序检查和 MSVC 正反例。`VerifyBoundaryFill.py` 对现有阶段目录做独立判侧，并将填充快照、原生帧和 YRM 逐格对账。

可同时传入多个阶段目录，`map.yrm` 可放在目录内或上一级。有普通坡道路时用 `--tiles` 指向对应剧场的 TMP，检查原占地、拆分后的每一排和真实端口。补充路臂与原路分别核对，再对照合并后的地表。完整跨侧验证同时选择一张干崖图和一张水岸图，并带 `--require-change height --require-change water --require-change native-face`。 [填充检查入口](Tests/VerifyBoundaryFill.py) · [架构审查证据](../docs/独立生成器架构审查.md)

混合图可直接复查坡口与水域共用空间的情况。下例从 MapGenerator 目录运行。其余种子、参数和原始报错见[流程手册的重放记录](../docs/独立地图生成器流程手册.md#生成失败重放--2026-12-19)。

```powershell
$out = "Release/ContactQA/645826899"
$ini = "相关INI/temperatmd.ini"
$tiles = "../Release/MapGenerator-master/Tile资源/温和"
New-Item -ItemType Directory -Force -Path $out | Out-Null
& Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini $ini --tiles $tiles --out "$out/map.yrm" --stages $out --width 200 --height 200 --seed 645826899 --water 46 --cliffs 100 --connectivity 100 --slopes 73 --roads 100 --highways 0 --terrain-wave 100
if ($LASTEXITCODE -ne 0) { throw "生成失败，保留阶段目录" }
python -X utf8 -B NewGenerator/Tests/VerifyBoundaryFill.py --ini $ini --tiles $tiles $out
```

核对 `confirmed-fixtures.tsv` 中的实际坡体与 `confirmed-water.tsv` 是否重叠，分别检查固定层、区域填充和铺路后的地表。包含道路时用 `roads.state` 逐格核对 YRM，并对照 `native-path.tsv` 和 `readback-path.tsv`。未铺路的地形仍按 `cliffs.state` 核对。

`Tests/VerifyDryCliffs.py` 通过 CLI 运行回归。多层矩形用同一引导线验证波动 0、25、50、75、100，量测连续十格的平均法向偏离，并核对外环在高波动下近直线和近圆弧窗口的比例是否下降。另一个矩形仅布置一个坡口，分别检查原位和偏移 2、4、6、8、10 格的首铺接线。斜向开放引导线验证 12 格宽的错位坡口及其双轴位移 `(-1,+3)`、固定在同一轴线上的 9 格宽原生直坡，以及窄错位坡移 `(+2,-2)` 后在原窗口内回接。传入 `--checker Tools/CheckTerrain.py` 可核实整张 YRM、实际坡口接口和通行。检查器在测试端与生成程序分开构建和调用。 [检查器构建说明](../Tools/BuildConnectionCheck.ps1)

`--wave-matrix` 运行六张温和 `200×200` 整图。悬崖密度固定 100，分别用水量 11、40、90 比较波动 0 和 100。每对使用相同的原始引导线、区域查询和坡位，确认端口保持一致。踏面变形可以改变两翼之间的确认弧线和标高。`paving-wave.tsv` 记录滑块档位及各曲线原引导段取到的倍率范围。100 档陆崖按近直线和近圆弧窗口合计占比验收。水量 11、90 须低于 50%，水量 40 允许接近 50%，上限为 52%。水岸按同一窗口单独报数，并核对实铺后的湿格确实变化。

`Tests/VerifyWater.py` 用六份固定参数验证单湖、主河及湖泊、水崖共存，以及封闭大湖、单边开口和四角三个高水量布局。回归检查主河内段的河弯、远离汇流点的河宽变化、湿区连通、高水量面积及图边位置、两侧归属、原生子格、连续横移块上限、同一工作稿的写入顺序和独立 YRM 审计，并核对开启和关闭快照时的 GUI 协议成品一致。

`--case river-lake-junction` 重放 `3080203334`。同一个水域需包含主河、湖盆和支流，并在规划与实铺阶段保持连通。

`--case shore-edge` 重放 `4045306554`，核对两条贴边窄岸并入水面以及两种原生大水岸实铺。`beach-widths.tsv` 保存普通 `GreenTile` 砂滩的实铺宽度和格子位置。测试在首铺子格中核对一格与两格宽的砂滩、相同宽度最多连续六格及闭环接缝。

`--case ramp-clearance` 重放 `1490420960`，核对放坡前的崖线、避让范围内的确认标高和实际通路。干崖回归另用 49 格和 50 格两座独立台地核对 `LocalSize` 面积门槛。

`--case unclosable-island` 重放 `871115102`，核对河流连通、实际岸线和独立 YRM 回读。旧版 3×3 小岛由 `RunJunctionFixtures.py` 回放原始岸线，按实铺闭环逐边检查两侧归属，允许岛心是普通沙地。

`tiered-river`、`wet-massif` 都先用指定的 CLI 和原参数正常出图，保存到用例下的 `current/`。两例的天然水系已随版本演进。随后的形态验证在用例根目录执行，用同一 Win32 Release 的目标文件和 `Tests/Fixtures/` 中 `9966070` 的有向线及原交点重放，仍由当前入口规划坡口、选片、闭合、填充并回读。请保留对应的 `obj/` 目录。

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


### 温和平地分区路网

在上级目录执行。密度为 0 至 100，未给出时为 0。`--players` 显式取 0 至 8。省略时玩法层为 0 人，原道路需求实验仍保留内部参数 4。给定两条平行路线时，在其中一份需求末尾加 `via 0` 可要求它和第 0 条路线共用一段。编号从 0 起，目标可以排在后面。查看 `planned-path-districts.tsv`、`planned-path-via.tsv`，以解包后的 `routes.tsv` 和 `path-transits.tsv` 核实两端的路线与借道方向。

```powershell
python -X utf8 -B NewGenerator/Tests/VerifyFlatNetwork.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/FlatNetworkReplay --case toggles --case full --case parallel --case circuits --case endpoints --case reorder --case combined --case levels
```


`circuits` 核对独立小环、普通公路环和四路口围成的环。`endpoints` 复算完整双出图路线的两侧面积，验证主路的两个独立接入点。`reorder` 穷举三条需求的六种加入顺序。`combined` 将共享、交叉和围环放在同一个五路样本里，另按反序加入。核对每个阶段的 `route-areas.tsv`、`loop-measures.tsv`、`loop-legs.tsv` 和 `loop-line.tsv`。同时保留 `VerifyPathCurves.py` 的入口阻断、`VerifyPathGroups.py` 的跨材质借道与实际终止核对。

`levels` 是第 15.9 节第 11 项的异层**正例**。单独重放可以给上面的命令换一个新的输出目录，只保留 `--case levels`。输入为原 96×96 台地、种子 4817 和四个授权路头。检查路网分量、未填充阶段、真实端口、路头承载和实铺。只有发布、外部检查、无快照复跑和两条实图独立回读都通过才算成功。原异层输入在接入通用避让后已通过。查看 `levels/generate.log` 和 `levels/support-cuts.tsv`，后者仅按授权范围和提交地表列出整列缺少对应层平地的格子，用于定位。

`toggles` 逐一检查密度开关，`full` 使用原 200×200、八人、80/70 需求。两者按相同交通参数分别用文件输出和 GUI 协议导出，核对进度、状态和实际 YRM。另在测试构建中仅反转分区需求送入 `PathGraph::Plan` 的顺序，核对原目标、逐臂通行、交叉关系与围合环。每个实例按自身的图块和占位独立回读。

`--case full --compare-plan <同一需求的另一份阶段目录>` 比较原始分区路线与路口编辑后的计划表及未填充快照。只能证明两个输入在确认之前的规划一致。另一份现场仍须单独检查确认、铺装和发布结果。原版 `VerifyDryCliffs.py` 的界面参数回归照常保留。

### 真实路幅与公共曲线避让

从仓库根目录运行，使用新的输出目录。前两项依次产生独立格子对照、真实道路请求与回读检查。水岸对照只替换初始湖面，固定件对照先独立生成无路原坡，再验证道路请求被拒绝时整组恢复。

```powershell
$d='Release/PathClearanceReplay'
python -X utf8 -B NewGenerator/Tests/VerifyCurveAvoidance.py --out "$d/grid"
python -X utf8 -B NewGenerator/Tests/VerifyPathClearance.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --pure "$d/grid" --out "$d/road"
python -X utf8 -B NewGenerator/Tests/VerifyPathIntersections.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --out "$d/contacts"
```

最后一项只验地貌变化前后的完整需求、规划线与原弧交点。查看 `path-intersections.tsv` 和各自的 `generate.log` 区分规划通过与实际发布。穿越例保留原路线，不能据此认定已经通车。

### 普通崖坡口回归

先运行上节交点对照以保存两端相同、地貌不同的输入。以下回归重用该目录中的远端需求与初始标高，再独立构造单崖、弯崖、反向、旋转和多层，最后用隔离的故障注入入口查坡面破损及翼片缺失。

```powershell
python -X utf8 -B NewGenerator/Tests/VerifyPathRamps.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --remote Release/PathClearanceReplay/contacts --out Release/PathRampReplay
```

坡口专项可追加 `--case border --case border-y --case pair --case pair-y --case tip --case tip-y`。两种路面分别检查外圈坡口、长窄山脊的共用落脚排和小块高地回缩。换轴组反向行进。每例核对实际曲线、固定占位或平地通路、YRM 和关闭快照后的结果。

用相同的温和素材运行固定件顺序检查。入口由初始高地与三条路径的端点构造，不给定路口和坡口的答案。先核查原生四臂、路口本体与落脚排标高，再比较规划、回接、确认和实铺的路口及坡口，检查空阶段和 YRM。该组历史分区样本按中心线至少 10 格检查。现行自动公路间距另由自然路网回归检查。默认保留三种布局并汇总全部失败。CS 上 `--case long` 四例通过，`--case short` 四例独立审查报弯道密度错误，`--case wide` 四例在崖线近直线长度检查失败，故默认整组仍返回失败。

```powershell
python -X utf8 -B NewGenerator/Tests/VerifyPassagePriority.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/PassagePriorityReplay
```

`--case single --material highway` 单测一条公路首次跨崖。`--case remote-triple` 重放原来紧贴三层的往返。公路和小路可用 `--case remote-oblique --case remote-oblique-mirror --case remote-oblique-spaced --case remote-oblique-half` 验证同一对端点上的三层斜崖。给这四个场景名分别追加 `-axis`，配合 `--material highway` 验证两轴互换。斜崖用例要求邻窗交换为零。再对包含 `remote-oblique` 的公路输出目录单独运行 `--guard-only`，拦截首次选片并与正式输出核对前置快照。比较 `planned-path-guide.tsv`、`path-intersections.tsv`、`path-bindings.tsv`、`attached-path-*.tsv` 和确认及回读的同名表。预览器的 `--path-plan` 在存在空地图的接坡规划时读取该方案，HW、TR 分别标公路和小路，数字为低端和高端标高。

### 温和地面公路桥与木桥

从上一级目录运行 `python -X utf8 -B NewGenerator/Tests/VerifyGroundBridges.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/GroundBridgeCheck`。输出目录每次使用新位置。可加 `--material trail` 或 `--material highway` 单独检查。初始输入由湖面轮廓或原河流参数、两端目标和必要的占格约束组成。木桥的实物对照读取 `Tests/Fixtures/TrailRhythmBridgeCliff/bridge-connections.state` 的地面端口。验证双轴正反向、原长桥、两次过河、受阻与限长、独立回读及首次原生调用。普通整图使用 `roads-layers.state`，同视角规划图使用 `road-plan-unfilled.state --path-plan <阶段目录>`。六列地表快照保留用于检查固定件与普通路面。

地面及高架木桥每跨连首尾两端最多 29 排。自动生成时，`--connectivity` 控制地面木桥和高架木桥的数量上限。省略两种道路密度或显式设为零时，仍可生成两种独立木桥。用 `--highways 0 --roads 0 --connectivity 100` 可单独观察。只回放显式端点需求时沿用该需求。

`--access-demand <文件>` 沿用两行 `x y inward level` 的小路八向格式。两端描述希望改善通行的地区。可选的 `stop 0 名称`、`stop 1 名称` 指出哪一岸有实际的小路服务目标。没有服务目标时允许独立木桥。该入口不给定桥位或接法。必接小路仍用 `--trail-demand`。地面木桥优先选择窄河段。地面公路桥含端排最多 32 格。

水上交点定向检查使用独立空目录。仅指定初始湖面、两条路线的端点、材质和支撑许可。宽湖比较公路、混合与双小路的四个桥头、标高、直通和三列净空，窄湖核对移至陆地与地面桥。逐组记录结果，失败返回非零。DE 的普通小路在桥区外仍有方向变化，详见[执行记录](../docs/交通系统重写执行进度.md)。

```powershell
python -B NewGenerator/Tests/VerifyJunctionIslands.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/JunctionIslands
python -B NewGenerator/Tests/VerifyJunctionSharing.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --checker Tools/CheckTerrain.py --out Release/JunctionSharing
```

`VerifyJunctionSharing.py` 只向分区入口给初始水域、两岸地形和三条路线的方向与端点需求。核验穿岛同向借道、反向借道和远距对照。陆地增加 8 格、镜像 8 格、9 格三组，按实际路线引用判断共用和独立。检查六个出图口、实体路段引用及其方向、进出路口的真实端口、桥头位置、桥面占位与 YRM 覆盖物。

`NewGenerator/Tests/VerifyElevatedBridges.py` 使用与地面桥回归相同的五个路径参数，另选一个空输出目录。默认先测旱谷和桥下通行，再测普通湖与原水崖。`--material trail` 或 `--material highway` 只执行相应的旱谷组。正反向需求各自沿实铺逐端核对。单次运行开关快照须得到相同 YRM。对照 `planned-heads.tsv`、`confirmed-heads.tsv`、`head-stamps.state` 和 `bridge-stamps.tsv` 可以区分两岸原弧、桥头子格与中线覆盖物。

`NewGenerator/Tests/VerifyExitBridges.py` 使用相同的五个参数和独立输出目录。固定端点组覆盖四个朝向的高架公路、地面公路桥、地面木桥、岸唇和内陆终点等反例。自动分区组使用初始水域和出图需求，测量实际连续水面 16、17、76、85 格。检查岸上收头、高架进路、全水面桥墩、无维修小屋、开关快照一致及独立 YRM 回读。

`NewGenerator/Tests/VerifyHighwayRelays.py` 使用地面桥回归相同的五个路径参数。按同轴、转角、错位、连续转向和岛上中继验证已有高地。只在需求指定通行层时使用 `level-only`，默认保留通过坡口上下的选择。对照 `planned-ground-travel.tsv` 的整线端点、`planned-ground-benefit.tsv` 的两外侧桥口及新增分区，以及按引用顺序列出的跨节点。中继组两端直线距离大于 60 格时只验通行，仍核对三列底面、角点有向边、完整公路链、逐段选片记录和 YRM 回读。

同一回归还会在移除中央台地后重放两跨、反向、换轴、变距、抬高与断开第二跨，随后检查主动湖岛、跨岸接合、宽谷、嵌套、同层融合、同湖双岛、两座原水崖岛之间新增中继和两端低地起建。两岛间的两轴样本分别保留不能造地、允许造地、指定同层与反转端点四份输入，核对原桥口、两跨和四个水崖桥头。比较 `before-support-intersections.tsv`、`support-sources.tsv` 与 `path-intersections.tsv` 核对原始交点。对照 `path-support.tsv` 的 `request` 和 `region` 区分请求与融合后实际区域。前者对应 `requested-编号.txt` 的选形与 `support-编号.txt` 的实际新增部分。后者对应 `supported-regions.tsv`。涉及水岸重组时，`supported/` 保留重组后、回接前的水域和岸崖来源，根目录的原始输入仍供比较。

不限制通行层时，`wide` 目录内还有同一旱谷和错位地形分别走坡与两跨的对照。造地余额不足时，`unfunded-grades` 使用坡道，`unfunded` 拒绝同一个轮廓。检查 `support-declined.tsv` 和未增加的额度、占位。融合后错绑验证包括同格异层及原边反向。双岛负例在填充后故意截断两湾通道，对照 `region-fill-water.tsv` 与 `blocked-water-fill.tsv`，要求报出宿主编号且不发布。

公路需求中的单行 `allow-support` 允许申请缺失支撑。分区公路会主动提出请求。仅用已有地貌的对照仍不带此行。用 `python -X utf8 -B NewGenerator/Tests/VerifyRoads.py` 和上述五个路径参数，在空输出目录中添加下列选项。两组选项可以合用。

- `--check-water-cliff-support` 从双轴湖岛样本仅移除对岸，正反方向分别保留高地目标或要求回到低地。另测缺失镜像、用地额度、排除格及 396080798 的原水崖、双坡直行和两端出图。比对 `before-support.state`、`support-编号.txt`、`before-clearance.state` 与实铺、独立读图。
- `--check-clearance-samples --pure <CurveAvoidance 的输出目录>` 重用 `VerifyPathClearance.py` 全部 11 组。先独立运行纯占格构造，再比对实际道路提交的占位和让路结果。

`NewGenerator/Tests/VerifyNetworkBridges.py` 使用相同的五个路径参数和新输出目录。温和组以原始湖岸、高地和目标为输入。检查木桥两岸接网、拒绝受阻的可选支路、同向和反向共享、混合借道与两条路线分别撤回。另测同湖公路与木桥的规划顺序、邻桥对绕行的影响，以及规划与实测距离分处收益门槛两侧。高架公路组用 `planned-ground-benefit.tsv` 核对规划期绕行收益及新接入区域，其余桥跨用 `planned-ground-travel.tsv` 核对接纳依据，`ground-travel.tsv` 保存实铺后的同端点通行。对照 `before-release-*`、`attached-*`、`confirmed-*`、实际回读和 `ground-travel.tsv` 核对存续路径及唯一桥面。

用 `VerifyNetworkBridges.py --supplement-only` 单独回归补桥。选择一个新建的输出路径，覆盖直接接入、就近设站、原路占位、坡面拆排和邻桥收益边界。

```powershell
python -B -X utf8 NewGenerator/Tests/VerifyNetworkBridges.py --supplement-only `
  --cli $cli --ini $ini --tiles $tiles --checker Tools/CheckTerrain.py --out "$out/supplement-check"
```

首次无法配对的过水目标在实铺后按已提交的岸线规划可选补充。先查 `access-survey.tsv`，再查 `supplement/access-survey.tsv` 和 `supplement/access-neighbors.tsv`。桥表按坐标正向列出两端服务方式，未接原因记入 `first-unserved`、`last-unserved`。补前的 `roads.state`、`native-path.tsv` 保留不变。增补目录中的路径规划、确认和 `roads.state` 包含全网，固定占位、覆盖物登记和选片跟踪只含增量。绘制增补规划时仍用原 `road-plan-unfilled.state`，传 `--path-plan <阶段目录>/supplement`，新增桥和路为紫色。正常图及框架图从 `supplement/roads-layers.state` 读取。

整网脚本还核对 `Tests/Fixtures/WoodBridges/73-terminals-rejected.state` 的原始四处桥头错误。在其两侧高地的局部范围分别验证去除旧桥抬升、反转行进方向和保留原阶梯三组输入。局部重建与历史整图的审查分别记录。

`Tests/VerifyFrozenBanks.py` 使用与地面桥回归相同的五个路径参数。先复核越界桥和越界目标。再对照 167676062 的原地貌与同一输入接路后的 1,602 个岸线和水面格、51 个桥面帧、实际终止块、步行可达和全部问题。末尾另外执行整图发布检查。旧地貌本身的 12 个走势硬错误会导致该检查返回非零，保留原判据与失败现场。新生成的定向样本始终要求全图硬错为零。

### 自然地形规划

`before-support.txt` 用于检查交通支撑之前的有向引导线。`relief-regions.tsv` 按规划区域列出面积、父区域和合并来源数，查看底层台地可筛选 `parent=0`。`relief-coverage.tsv` 的 `percent` 保留包括高处水面的原始投影统计，`dry-percent` 单列露出陆地的加权面积比。取样和净空规则见[流程手册](../docs/独立地图生成器流程手册.md#自然轮廓尺寸与间隔)。

### 温和桥梁维修小屋

```powershell
python -X utf8 -B -u NewGenerator/Tests/VerifyBridgeService.py `
  --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe `
  --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 `
  --checker Tools/CheckTerrain.py --examples E:/YURI/地编/1.001TX --out Release/BridgeServiceCheck
```

`BridgeServiceContracts.cpp` 还覆盖中心对称、镜像、非对称、单屋和空方案，同种子复现、近邻间距与两跨联合选择。使用新目录。脚本只在输出目录编译测试探针，读取同一 Release 的 obj 和五张示意图。对照 48 格地面桥与 16 格高架桥模板，检查轮式通行、岸格属性、归属、近桥互堵与绕行，核对每个物理端最多一座中立 CABHUT。两弯之间的小路接入分别在平原和双跨中继上验证。导出后破坏建筑、封路或错绑桥端时，必须在回读阶段报错且不发布。对应现场见 `generate.log`。单端可放、两端可放的桥面及道路记录应相同。图内桥跨若两端均无位置，在 place-bridge-huts 阶段拒绝发布。

`VerifyElevatedBridges.py` 默认的双材质组还执行 `river-valley`。原始同一河道两侧均为水崖，X、Y 两向分别检查公路和小路的正反向行进。两岸之间三列低侧格都必须属于该河的实际水面或原生水道。用 `--render-map <目录>/map.yrm` 查含建筑的成图。

### 自动公路、木桥和小路

`--highways` 和 `--roads` 取 0 到 100。公路密度 1 到 49 按可用跨度选图内长线，50 起优先连接两侧图边，再按尺寸、密度和可用空间增加路线。公路允许过湖，内陆主干布线在同向路幅之间留出超过 30 格。岛上桥头接线按[岛间过桥规则](#岛间过桥和出生区回归)处理。地面公路桥含端排最多 32 格。图内长水段由中继高地分成独立高架桥跨，每跨桥头之间最多 29 格，每跨至少一座可达的中立维修小屋。内部高架也可设桥墩，出图和永久景观断跨免配维修屋。出图公路高架桥有合法可见断点时按每座 75% 独立抽取破损，断口以外的原墩位保留原生残墩。见 `exit-bridge-wear.tsv` 和 `bridge-damage.tsv`。同向公路穿过同一湖盆或海面时，优先借用同一段公路桥，在两岸分别接入丁字口。先确定公路和公路桥，再规划普通坡口和水桥，随后确定木桥，最后生长小路。木桥收益计入公路桥、水桥、坡口和先选定的木桥。地面木桥优先选择窄河段，高架木桥利用既有高岸。自动调查同一河段的两座木桥在至少一个坐标轴上须留出超过 30 格。阶段表 `wood-excluded-water.tsv` 记录木桥选址排除的湖盆和海面区间。除接通原先隔绝的两岸外，两者分别要求节省至少 20、30 格。小路沿干地生长，不跨湖，可接入已有的桥坡、岔口或出图。小路和岸崖共用六格换向偏好，`--terrain-wave` 可调节转弯节奏。规划条件和验收记录见[流程手册](../docs/独立地图生成器流程手册.md)。

```powershell
python -X utf8 -B NewGenerator/Tests/VerifyNaturalNetwork.py --cli Release/NewGenerator/Win32/Release/NewGeneratorCli.exe --ini 相关INI/temperatmd.ini --tiles ../Release/MapGenerator-master/Tile资源/温和 --out Release/NaturalNetwork
```

用新的输出目录。可重复追加 `--terrain <已有完整阶段目录> <公路密度> <小路密度>`，复核包含 `map.yrm` 的混合地形样本。检查规划顺序、空地表、双出口、平行间距、主动分叉、实铺转向、独立木桥、固定件和回读。`--samples Release/NaturalNet/wave4` 复核手册中的波动和连通性样本，`--pinch Release/NaturalNet/v7/396080798 Release/NaturalNet/arms1/396080798` 对照夹口的冻结输入和铺装顺序。`VerifyOpenPathEnds.py` 用同样的四个必需参数和新输出目录复核自动出图口换位与固定端拒绝。带桥的整图预览使用 `roads-layers.state`，规划图使用 `plan-trails-unfilled.state` 和 `--path-plan <阶段目录>`。

原 20、30 格固定直线实验和预清障开关均已撤下。`VerifyGrid20.py`、`ReplayFixedGrid.py` 和 `VerifyTrafficMap.py` 等固定网格脚本只用于历史版本或对应的冻结快照。

### 单独核对道路区间和结构规划

在原来的温和地图生成命令上增加以下一个停止选项，保留原输入和独立的 `--stages` 目录。

- `--network-only` 在结构确认前停止。自动路网在两种木桥和小路选线后导出完整 `network-path-*.tsv`。仅回放显式需求时保留未切分的轴线和区间。核对 `RESULT network`、`road-intervals.tsv`、`interval-junctions.tsv`、`network-pieces.tsv`、`network-claims.tsv` 与 `network-unfilled.state`。此时尚未确认任何地貌固定件。
- `--plan-only` 在 `stage-key-terrain` 后停止。核对 `RESULT planned`、已确认原弧、端口与固定子格。两个停止点都不会发布 YRM，不能计作成功出图。


### 高密度悬崖与已有坡口

温和生成开启 `--stages` 后，`relief-coverage.tsv` 记录交通支撑前的陆地格数和三层累计投影。`dry-base`、`dry-second`、`dry-third` 分别扣除本层及更高的水面，`dry-weighted-tenths` 以十分之一格记录加权面积，`dry-percent` 以全部陆地为分母。密度 85 起按这个值计算剩余配额，100 时目标为 50%，可选空间耗尽时允许未达目标。`VerifyRegionalPlan.py` 复算两种面积。`VerifyNaturalNetwork.py --dense <阶段目录>` 还会断言历史投影比例至少为 50%，只适合原先指定的密集陆崖回归，可重复指定目录。

`trail-grades.tsv` 记录实际接上两侧小路的坡口。fitted 为 1 表示用既有坡口的内部解接入小路。remaining-tread 是保留的普通踏面格数。flat-parts、bends、changed-vertices 和 changed-cells 分别记录坡内平片、转弯和实际改动的顶点与单元。小路选线和完整崖线共用长段直线及圆弧拟合，另保留实铺片的局部换向检查。

### 已知可行的局部铺装与端口争用

先构建独立的 Release Win32。从 MapGenerator 目录运行以下命令，使用实际温和资源，输出目录须为空。第一条读取真实图块目录、构造局部输入，进入统一铺装求解后再独立核验。第二条生成无外部依赖的 HTML 对照图册。

```powershell
python -X utf8 -B NewGenerator/Tests/VerifyNativePavingModels.py --tiles "../Release/MapGenerator-master/Tile资源/温和" --out Release/NativePavingExercise
python -X utf8 -B NewGenerator/Tests/ShowNativePavingModels.py Release/NativePavingExercise
```

可用 `--family pinched --family returns` 运行短对照，用 `--input <原目录>/cases.txt` 重放原始输入。使用 `--before <旧结果目录> --label <版本>` 时，图册会先核对两版输入和原生目录逐字节一致。[实验说明和已冻结结果](../docs/局部结构求解回归.md)包括整图验证范围和未覆盖的情况。

### 复查固定窗口的保留顶点

用 `VerifyFrozenWindowReplay.py` 保存并核对真实窗口。将输出的 `windows-*` 目录原样传给 `VerifyLocalPavingWindows.py`。两次运行应使用相同的温和资源和参数。以下命令在 MapGenerator 目录执行，使用已有的独立 Win32 Release。

```powershell
python -X utf8 -B NewGenerator/Tests/VerifyFrozenWindowReplay.py --out Release/RecordedPaving
$record = Get-ChildItem -LiteralPath Release/RecordedPaving -Directory -Filter 'windows-*' | Sort-Object LastWriteTime -Descending | Select-Object -First 1
python -X utf8 -B NewGenerator/Tests/VerifyLocalPavingWindows.py --records $record.FullName --out Release/RetainedChecks
```

每个原始窗口产生三个可绕行变体和两个封口反例。`variants.tsv` 中的 `pass` 表示验收是否符合预期。封口必须在第一条完整链被拒时留下 `port_barrier=retained`，不能用尽预算。只做小图连通性检查时可运行 `VerifyLocalStructures.py --out Release/LocalStructures`，查看 `topology.tsv` 中的 `retained` 行。整图对照脚本 `MeasurePavingMaps.py` 的用法和适用范围见[配对计时](../docs/局部结构求解回归.md#标准生成的配对计时)。

### 可玩边缘与落脚面回归

在 MapGenerator 目录使用最新 Win32 Release 对象运行以下局部模型。覆盖完整水面核心、河间高台、边缘高地、坡口投影和桥头落脚面的所有车道。模型与负对照见[局部结构求解回归](../docs/局部结构求解回归.md#河谷闭合面落脚平面和边缘投影)。

```powershell
python -B NewGenerator/Tests/VerifyAccessPriority.py --out Release/AccessPriority
python -B NewGenerator/Tests/VerifyLandingSurveys.py --out Release/LandingSurveys
```
