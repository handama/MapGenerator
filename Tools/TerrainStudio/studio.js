import {
  baseOptions, buildings, gameplay, maxOreValue, gameColor, snapSite, freePlayers, nextId,
  colors, fillOf, materials, maxLevel, clamp, linkedImageSize, cellCenter, mapCell, snapEdge,
  waterFlows, roadType, roadPoints, spacedHighway, highwayStroke, trailStroke, trailContact, trailPenPoint, roadLinks,
  followRoad, moveHighwayNode, moveHighway, cliffAt, centeredRamp, rampLoop, rampSize, rampStroke, rampDrag, applyRamp, pathData, layer, kindOf,
  surfaceAt, serialize, parseDesign, distance2, segmentDistance2, simplify, paletteOf, vectorize, example
} from './geometry.js';

const $=id=>document.getElementById(id);
const all=selector=>[...document.querySelectorAll(selector)];
const svg=(name,attrs,parent)=>{
  const el=document.createElementNS('http://www.w3.org/2000/svg',name);
  for(const [key,v] of Object.entries(attrs)) el.setAttribute(key,v);
  parent.append(el);
  return el;
};
const icons={
  new:'M5 3H15L20 8V21H5Z M14 3V9H20 M9 14H16 M12.5 11V17',
  open:'M3 18V5H10L12 8H20V11 M3 19L6 11H22L19 19Z',
  image:'M3 4H21V20H3Z M3 17L9 11L14 16L17 13L21 17 M15 8A1 1 0 1 0 17 8A1 1 0 1 0 15 8',
  save:'M4 3H17L21 7V21H4Z M8 3V10H16V3 M8 21V14H17V21',
  layers:'M2 8L12 3L22 8L12 13Z M2 12L12 17L22 12 M2 16L12 21L22 16',
  play:'M6 4L20 12L6 20Z',select:'M5 3L20 13L13 14L10 21Z',
  node:'M6 5L17 8 M18 11L10 18 M4 8L7 17 M2 3H7V8H2Z M16 6H21V11H16Z M6 16H11V21H6Z',
  pen:'M3 21L6 8L15 5L19 9L16 18Z M14 4L17 1L23 7L20 10Z M3 21L10 14 M13.5 12.5A2 2 0 1 1 9.5 12.5A2 2 0 1 1 13.5 12.5Z',
  brush:'M9 14L19 3Q22 2 21 5L12 17 M9 14Q4 13 4 18L2 21Q12 22 12 17Z',
  pan:'M6 12V6A1.6 1.6 0 0 1 9.2 6V11V4A1.6 1.6 0 0 1 12.4 4V11V5A1.6 1.6 0 0 1 15.6 5V11V7A1.6 1.6 0 0 1 18.8 7V15Q19 22 13 22H11Q8 22 6 19L2 13Q2 10 6 12Z',
  undo:'M9 5L3 11L9 17M3 11H14Q21 11 21 19',
  redo:'M15 5L21 11L15 17M21 11H10Q3 11 3 19',
  trash:'M3 6H21M9 6V3H15V6M6 6L7 21H17L18 6 M10 10V17M14 10V17',
  grid:'M3 3H21V21H3Z M9 3V21M15 3V21 M3 9H21M3 15H21',
  roll:'M4 4H20V20H4Z M8 8H8.5 M15.5 8H16 M12 12H12.5 M8 16H8.5 M15.5 16H16',
  help:'M3 12A9 9 0 1 0 21 12A9 9 0 1 0 3 12 M9 9A3 3 0 1 1 14 11L12 13V14 M12 17V17.2',
  up:'M5 11L12 4L19 11 M12 4V20',down:'M5 13L12 20L19 13 M12 4V20'
};
for(const button of all('[data-icon]')) {
  const icon=svg('svg',{viewBox:'0 0 24 24',fill:'none',stroke:'currentColor','stroke-width':'1.8',
    'stroke-linejoin':'round','stroke-linecap':'round','aria-hidden':true},button);
  svg('path',{d:icons[button.dataset.icon]},icon);
  button.prepend(icon);
}

function slider(parent,id,text,value,min=0,max=100) {
  const label=document.createElement('label'),input=document.createElement('input'),out=document.createElement('output');
  label.className='slider';
  Object.assign(input,{type:'range',min,max,value,id});
  label.append(text,input,out);$(parent).append(label);
}
slider('basicSliders','terrain-wave','地形波动',50);
slider('basicSliders','connectivity','连通性',35);
slider('basicSliders','ore','矿物密度',40);
slider('extraSliders','highways','公路密度',0);
slider('extraSliders','roads','小路密度',0);
slider('extraSliders','slopes','斜坡密度',50);
slider('extraSliders','wetness','湿润度',50);
slider('extraSliders','veg','植被密度',50);
slider('extraSliders','surface-density','装饰地表',45);
slider('thresholds','sea','海平面',55,0,255);
slider('thresholds','tier1','一级高地',125,0,255);
slider('thresholds','tier2','二级高地',188,0,255);
slider('thresholds','tier3','三级高地',235,0,256);
slider('filters','smooth','平滑次数',2,0,5);
slider('filters','minimum','最小面积',65,0,300);
slider('filters','gap','台地间距',6,0,12);
slider('filters','blend','原图叠加',20);
function refreshRanges() {
  for(const input of all('input[type=range]')) input.nextElementSibling.value=input.value;
}
for(const input of all('input[type=range]')) input.oninput=refreshRanges;
refreshRanges();
for(let n=0;n<=8;n++) $('players').add(new Option(n+' 人',n));

const levelName=n=>['海平面','一级','二级','三级'][n];
for(let n=0;n<=maxLevel;n++) $('waterLevel').add(new Option(levelName(n),n));

let doc=example(),ref=null,tool='select',kind=0,selected=-1,vertex=null,view='edit',preview=null;
let strokeLevel=0,rampWidth=null;
let zoom=1,pan=[0,0],unit=1,draft=[],hover=null,drag=null,space=false,grid=false,working=false;
let trace=null,pending=null,noticeTimer,problem=null,edgeTap=null;
const history=[],future=[];
const nodeCount=shape=>shape.rings.reduce((n,r)=>n+r.length,0);
const hints={
  select:'点击区域选择，拖动可移动区域。滚轮缩放，空格拖动画布。',
  node:'拖动节点，双击边线或按 Shift 单击插点，Delete 删除选中的节点。',
  pen:'可在地图框外落点。Shift 沿格边画直线，回车或点击首点闭合，退格撤回上一点。',
  brush:'拖动绘制地形，可在地图框外起笔和收口，松开后自动闭合。',
  pan:'拖动画布，按 0 恢复全图。'
};
const featureLabels={ramp:'悬崖斜坡',highway:'公路',trail:'小路'};
const drawing=()=>tool==='brush'||tool==='pen';
function editHint() {
  if(!drawing()) return hints[tool];
  if(kind==='start') return gameDefaults.start.player?'单击放置 '+gameDefaults.start.player+' 号，自动切换到下一个空闲编号。按 V 移动。':'出生点已放齐。按 V 移动或交换编号。';
  if(gameplay(kind)) return gameDefaults[kind].exact?'单击放置，自动吸附地图格。按 V 拖动位置。':
    tool==='brush'?'拖动圈选范围，松开自动闭合。':'逐点圈选范围，回车或点击首点闭合。';
  if(kind==='ramp') return '沿陆崖拖动，松开定下另一端。绕回起点可铺满整圈。按 V 可调整两端。';
  if(kind==='highway') return tool==='brush'?'拖动画公路，松开保留主要直角。两端可吸附到公路，也可画出图框。':
    '沿格线画公路，可画出图框。吸附后双击或回车接入，继续画可穿过路口。';
  if(kind==='trail') return tool==='brush'?'拖动画小路，松开结束。两端可吸附到小路或公路，也可画出图框。':
    '钢笔单击添加锚点，按住 Shift 锁定八方向。靠近小路或公路出现绿圈时，双击或回车接入。';
  if(kind===0&&!draft.length) return '从台地和低处分别画水。相差一级的水面贴合或重叠时会自动规划瀑布。';
  return hints[tool];
}
let flows=[];
function notify(message) {
  $('notice').textContent=message;$('notice').hidden=false;
  clearTimeout(noticeTimer);noticeTimer=setTimeout(()=>$('notice').hidden=true,5200);
}
function status(text,error=false) {
  $('advisories').hidden=true;
  $('advisories').replaceChildren();
  if(!error) {
    $('locate').hidden=$('diagnostics').hidden=true;
    $('problem').replaceChildren();problem=null;
  }
  $('output').textContent=text;$('output').classList.toggle('error',error);
}
const images=new Set();
function releaseImages() {
  const kept=new Set([ref,pending,trace?.ref,...history.map(f=>f.ref),...future.map(f=>f.ref)]);
  for(const img of images) if(!kept.has(img)) {
    URL.revokeObjectURL(img.url);img.bitmap.close();images.delete(img);
  }
}
const templates={
  gameplay:['1 对 7 守城',160,124],west:['西湾丘陵',160,124],waterfall:['台地与上下游水面',160,124],
  valley:['河谷弯道与悬崖斜坡',210,162],river:['双级瀑布与路网',200,200],islands:['群岛水崖',200,200]
};
const roadOptions={...baseOptions,connectivity:80,highways:100,roads:58,slopes:92,
  veg:100,'surface-density':62,wetness:89,'terrain-wave':23,ore:50,tech:1};
function applyOptions(values) {
  for(const [name,value] of Object.entries(values)) {
    if(name==='tech') doc.fill={...doc.fill,tech:!!value};
    else $(name).value=value;
  }
  refreshRanges();
}
function checkpoint(withOptions=false) {
  const frame={doc:structuredClone(doc),ref};
  if(withOptions) frame.params=Object.fromEntries(Object.keys(baseOptions).map(id=>
    [id,id==='tech'?+$(id).checked:$(id).value]));
  return frame;
}
function invalidate() {
  if(preview||problem||!$('diagnostics').hidden) status('设计或参数已变更，请重新生成。');
  preview=null;
  $('download').hidden=$('downloadPlan').hidden=true;
  if(view!=='edit') setView('edit');
  for(const b of all('[data-view]')) b.disabled=b.dataset.view!=='edit';
}
function remember(frame=checkpoint()) {
  history.push(frame);
  if(history.length>35) history.shift();
  future.length=0;invalidate();releaseImages();
}
function replace(next,preset=null) {
  remember(checkpoint(!!preset));
  doc=next;
  if(preset) {
    const tech=next.fill?.tech!==false&&(next.options?.tech??next.fill?.tech??preset.tech);
    applyOptions({...preset,...next.options,tech:+tech});
  }
  ref=null;draft=[];selected=-1;vertex=null;
  setTool('select');fit();
}
function travel(from,to) {
  if(!from.length||trace||working) return;
  const frame=from.pop();
  to.push(checkpoint(!!frame.params));
  doc=frame.doc;
  if(frame.params) applyOptions(frame.params);
  ref=frame.ref;selected=-1;vertex=null;draft=[];
  invalidate();fit();
  status('当前设计稿为「'+doc.name+'」，可继续编辑或重新生成。');
}

const gameDefaults={
  start:{exact:true,player:null},ore:{exact:true,resource:'ore',pillars:0,cells:null,value:null,owner:''},
  tech:{exact:true,building:'CAOILD',count:1,owner:''}
};
const gameNames={start:'出生点',ore:'矿区',tech:'科技建筑'};
for(const [id,label] of Object.entries(buildings)) $('building').add(new Option(label,id));
for(const b of all('#gameTools button')) b.onclick=()=>{
  draft=[];hover=null;vertex=null;kind=b.dataset.kind;
  gameDefaults.start.player=null;
  setTool(tool==='brush'?'brush':'pen');
};
for(const [id,type] of [['startFill','start'],['oreFill','ore'],['tech','tech']]) {
  $(id).onchange=()=>{
    const value=$(id).checked;
    remember();doc.fill={...doc.fill,[type]:value};draw();
  };
}
function gameControls(shape) {
  const free=freePlayers(doc);
  $('startFill').checked=doc.fill?.start!==false;
  $('oreFill').checked=doc.fill?.ore!==false;
  $('tech').checked=doc.fill?.tech??false;
  $('remaining').textContent='已固定 '+(doc.players-free.length)+' / '+doc.players+' 人';
  const type=shape?.type??(drawing()?kind:null);
  $('properties').hidden=!gameplay(type);
  if(!gameplay(type)) return;
  const value=shape??gameDefaults[type];
  $('objectName').hidden=!shape;
  if(shape) $('objectName').textContent=gameNames[type]+' · '+shape.id+
    (shape.exact?' · 格 ('+mapCell(shape.rings[0][0],doc.w).join(', ')+')':' · 圈选');
  const byCells=value.quantity==='cells'||value.cells!=null;
  if(type==='ore') $('value').max=maxOreValue(value.resource);
  const visible={player:type==='start',placement:type!=='start'&&!shape,
    building:type==='tech',count:type==='tech'&&!value.exact,
    resource:type==='ore',quantity:type==='ore'&&value.exact,value:type==='ore'&&value.exact&&!byCells,
    cells:type==='ore'&&byCells&&(value.exact||!!shape),pillars:type==='ore',owner:type!=='start'};
  if(type==='start') {
    const ids=shape?Array.from({length:doc.players},(_,i)=>i+1):free;
    $('player').replaceChildren(...ids.map(n=>new Option(n+' 号'+
      (shape&&n!==value.player&&!free.includes(n)?' · 交换':''),n)));
    if(!ids.length) $('player').add(new Option('无空闲编号',''));
    if(!shape&&!free.includes(value.player)) value.player=free[0]??null;
  }
  if(visible.owner) {
    const ore=type==='ore';
    $('owner').parentElement.firstChild.textContent=ore?'计入':'服务玩家';
    const starts=doc.shapes.filter(s=>s.type==='start');
    $('owner').replaceChildren(new Option(ore?'公共矿':'不限',''),
      ...starts.map(s=>new Option(s.player+(ore?' 号起始矿':' 号'),s.id)));
    if(!shape&&!starts.some(s=>s.id===value.owner)) value.owner='';
  }
  for(const [id,show] of Object.entries(visible)) {
    $(id).parentElement.hidden=!show;
    if(show) $(id).value=id==='quantity'?(byCells?'cells':'value'):id==='placement'?(value.exact?'exact':'area'):value[id]??'';
  }
}
for(const input of all('#properties input,#properties select')) input.onchange=()=>{
  const shape=doc.shapes[selected],target=shape??gameDefaults[kind],key=input.id;
  if(!input.validity.valid) {input.reportValidity();controls();return;}
  if(key==='placement') {
    target.exact=input.value==='exact';draft=[];hover=null;draw();return;
  }
  if(key==='resource'&&target.value>maxOreValue(input.value)) {
    controls();return notify('目标价值超过该矿种的上限，请先降低矿值。');
  }
  const value=['player','cells','value','count','pillars'].includes(key)?(+input.value||null):input.value;
  if(shape) {
    remember();
    if(key==='player') {
      const other=doc.shapes.find(s=>s.player===value);
      if(other) other.player=shape.player;
    }
  }
  if(key==='quantity') target.cells=target.value=null;
  if(key==='cells') target.quantity='cells';
  target[key]=value;draw();
};
function addGameObject(ring) {
  if(doc.shapes.filter(s=>gameplay(s.type)).length>=512) return notify('玩法对象不能超过 512 个。');
  const shape={...gameDefaults[kind],id:nextId(doc,kind),type:kind,rings:[ring]};
  if(kind==='start'&&!shape.player) return notify('没有空闲编号，请增加玩家人数或移动已有出生点。');
  if(kind==='ore'&&!shape.exact) {
    shape.value=shape.cells=null;
    delete shape.quantity;
  }
  if(kind==='tech'&&shape.exact) shape.count=1;
  remember();doc.shapes.push(shape);
  draft=[];hover=null;selected=-1;vertex=null;draw();
}
function controls() {
  const shape=doc.shapes[selected],editing=view==='edit'&&!trace&&!working;
  $('name').textContent=doc.name;$('name').title=doc.name;
  $('size').textContent=doc.w+' × '+doc.h;
  $('players').value=doc.players;
  gameControls(shape);
  $('nShapes').textContent=doc.shapes.filter(s=>!gameplay(s.type)).length+' 个对象';
  $('selection').hidden=!shape||gameplay(shape.type);
  $('lower').hidden=$('raise').hidden=$('copy').hidden=!!shape?.type;
  $('simplify').hidden=shape?.type==='ramp'||shape?.type==='highway';
  const ramp=shape?.type==='ramp';
  $('rampWidthRow').hidden=ramp?rampLoop(shape):!(drawing()&&kind==='ramp');
  $('rampWidthLabel').textContent=ramp?'坡面宽度':'单击宽度';
  $('rampWidth').value=(ramp?shape.lanes:rampWidth)??'';
  $('waterBrush').hidden=kind!==0||!['pen','brush'].includes(tool);
  $('strokeLevel').textContent=draft.length?levelName(strokeLevel):'自动';
  if(shape) $('selected').textContent=shape.type==='ramp'?(rampLoop(shape)?'整圈悬崖斜坡 · 拖动圆点可收短':shape.arc?'悬崖斜坡 · 拖动两端改长度':'悬崖斜坡 · 拖动可沿崖移动'):
    (featureLabels[shape.type]||materials[kindOf(shape)])+' · '+nodeCount(shape)+' 点';
  $('waterLevelRow').hidden=!shape?.water;
  if(shape?.water) $('waterLevel').value=shape.level;
  $('startRow').hidden=!doc.starts.length;
  $('referencePanel').hidden=!ref;
  $('undo').disabled=!history.length||!editing;
  $('redo').disabled=!future.length||!editing;
  $('delete').disabled=(!shape&&!draft.length)||!editing||(tool==='node'&&!vertex&&shape?.type!=='ramp'&&!draft.length);
  $('delete').title=tool==='node'?'删除选中的节点 (Delete)':'删除选中的区域 (Delete)';
  $('lower').disabled=selected<=0;$('raise').disabled=selected===doc.shapes.length-1;
  $('grid').setAttribute('aria-pressed',grid);
  $('grid').disabled=view!=='edit';
  $('compare').hidden=working||view==='edit'||!preview?.map||comparisons.length<2||
    !comparisons.every(row=>row[view]);
  $('hint').textContent=trace?'预览图片轮廓，应用后可用节点工具继续编辑。':
    view==='edit'?editHint():'滚轮缩放，拖动查看细节。点击「设计稿」继续编辑。';
  $('canvas').style.cursor=trace?'default':space||tool==='pan'?'grab':['pen','brush'].includes(tool)?'crosshair':'default';
  for(const b of all('[data-tool]')) {
    b.classList.toggle('active',b.dataset.tool===tool && editing);
    b.disabled=!!trace||working;
  }
  for(const b of all('[data-kind]')) b.classList.toggle('active',b.dataset.kind===String(kind)&&(!gameplay(kind)||drawing()||selected>=0));
  for(const b of all('[data-view]')) {
    b.classList.toggle('active',view===b.dataset.view);
    b.disabled=working || (b.dataset.view!=='edit'&&(!!trace||!preview?.[b.dataset.view]));
  }
  for(const b of all('header button')) b.disabled=working||!!trace;
  $('editPanel').inert=working;
  $('editPanel').hidden=!!trace;
  $('tracePanel').hidden=!trace;
}
function setTool(next) {
  if(view!=='edit') setView('edit');
  if(next!==tool) {draft=[];vertex=null;hover=null;edgeTap=null;}
  tool=next;
  if(tool==='pen'||tool==='brush') selected=-1;
  draw();
}
function setView(next) {
  if(next!=='edit'&&!preview?.[next]) return;
  view=next;
  $('canvas').hidden=next!=='edit';
  $('canvas').style.display=next!=='edit'?'none':'block';
  $('result').hidden=next==='edit';
  if(next!=='edit') $('result').src=preview[next];
  $('coords').textContent='';
  fit();
}
function fit() {zoom=1;pan=[0,0];draw();}
function transform() {
  const {clientWidth:w,clientHeight:h}=$('viewport');
  const margin=Math.min(w,h)*.055;
  unit=Math.max(.01,Math.min((w-margin*2)/doc.w,(h-margin*2)/doc.h)*.5*zoom);
  $('scene').setAttribute('transform','translate('+(w/2+pan[0])+' '+(h/2+pan[1])+') scale('+unit+') translate('+(-doc.w)+' '+(-doc.h)+')');
  $('result').style.transform='translate('+(pan[0]+w*(1-zoom)/2)+'px,'+(pan[1]+h*(1-zoom)/2)+'px) scale('+zoom+')';
  $('fit').textContent=Math.round(100*zoom)+'%';
}
function scaleAt(factor,event) {
  const next=clamp(zoom*factor,.25,16),rect=$('viewport').getBoundingClientRect();
  const p=event?[event.clientX-rect.left-rect.width/2,event.clientY-rect.top-rect.height/2]:[0,0];
  pan=pan.map((offset,i)=>p[i]-(p[i]-offset)*next/zoom);
  zoom=next;transform();
  for(const g of $('features').querySelectorAll('[data-grip]'))
    g.setAttribute('transform',g.dataset.grip+' scale('+1/unit+')');
  handles();
}
function draw() {
  controls();transform();
  for(const id of ['clip','paper','frame','reference','gridOverlay']) {
    $(id).setAttribute('width',doc.w*2);$(id).setAttribute('height',doc.h*2);
  }
  $('gridOverlay').style.display=grid?'block':'none';
  const source=trace?.ref||ref;
  if(source) $('reference').setAttribute('href',source.url);
  else $('reference').removeAttribute('href');
  $('reference').setAttribute('opacity',+(trace?$('blend'):$('opacity')).value/100);
  $('areas').replaceChildren();
  $('roadInk').replaceChildren();
  $('slopesInk').replaceChildren();
  $('stamps').replaceChildren();
  for(const [i,shape] of doc.shapes.entries()) {
    if(gameplay(shape.type)) continue;
    if(shape.type) {featureMark($(roadType(shape.type)?'roadInk':'stamps'),shape,i);continue;}
    svg('path',{d:pathData(shape.rings),fill:fillOf(shape),'fill-rule':'evenodd',
      'data-index':i,class:i===selected?'focus':''},$('areas'));
  }
  drawFlow();
  $('marks').replaceChildren();
  for(const [i,start] of doc.starts.entries()) {
    if(doc.shapes.some(s=>s.player===i+1)) continue;
    const [x,y]=cellCenter(start,doc.w);
    svg('circle',{cx:x,cy:y,r:4.5,fill:'#172831',stroke:'white','stroke-width':.6,
      'data-start':i,'pointer-events':tool==='select'?'all':'none',cursor:'move'},$('marks'));
    svg('text',{x,y:y+1.65,fill:'white','font-size':4.8,'text-anchor':'middle'},$('marks')).textContent=i+1;
  }
  for(const exact of [false,true]) for(const [i,s] of doc.shapes.entries()) {
    if(!gameplay(s.type)||s.exact!==exact) continue;
    const color=gameColor(s),attrs={'data-index':i,'pointer-events':'all',cursor:'move',
      fill:color,stroke:selected===i?'white':exact?'#e6ffed':color,
      'stroke-width':selected===i?3:1.5,'vector-effect':'non-scaling-stroke'};
    if(!exact) {
      svg('path',{...attrs,d:pathData(s.rings),'fill-rule':'evenodd','fill-opacity':.4,
        'stroke-dasharray':'6 3'},$('marks'));
      continue;
    }
    const [x,y]=s.rings[0][0];
    svg('circle',{...attrs,cx:x,cy:y,r:4.5},$('marks'));
    svg('text',{x,y:y+1.65,fill:'white','font-size':4.8,'text-anchor':'middle'},$('marks'))
      .textContent=s.player??(s.type==='tech'?buildings[s.building][0]:s.resource==='gems'?'宝':'矿');
  }
  handles();
}
function roadDraft(points) {
  if(kind==='highway') return highwayStroke(points,doc,tool==='brush');
  if(kind==='trail') return trailStroke(points,doc,tool==='brush');
  return null;
}
function handles() {
  const group=$('handles');group.replaceChildren();
  $('slopePreview').replaceChildren();
  $('problem').replaceChildren();
  if(problem&&!trace) {
    for(const [color,width] of [['#fff',5],['#ce381f',3]])
      svg('circle',{cx:problem[0],cy:problem[1],r:12/unit,fill:'none',stroke:color,'stroke-width':width/unit},$('problem'));
  }
  if(tool==='node'&&selected>=0&&doc.shapes[selected].type!=='ramp'&&!doc.shapes[selected].exact) {
    const shape=doc.shapes[selected];
    // Dense imported coastlines remain editable without a wall of handles.
    for(const [ri,ring] of shape.rings.entries()) {
      let last=null;
      ring.forEach(([x,y],i)=>{
        const chosen=vertex?.[0]===ri&&vertex[1]===i;
        if(!chosen&&last&&distance2(last,[x,y])*unit*unit<60) return;
        if(x*unit+pan[0]-doc.w*unit>=$('viewport').clientWidth/2+10) return;
        svg('circle',{cx:x,cy:y,r:(chosen?5:3.2)/unit,fill:chosen?'#ffad57':'white',
          stroke:'#14232b','stroke-width':1.2/unit},group);
        last=[x,y];
      });
    }
  }
  function showContact([x,y],host='highway') {
    svg('circle',{cx:x,cy:y,r:8/unit,fill:'#56f3cf55',stroke:'#57f3d2','stroke-width':2/unit,
      'data-contact':host},group);
  }
  if(drag?.contact) showContact(drag.contact.point,drag.contact.type);
  const stamp=drawing()&&kind==='ramp'&&hover ? drag?.stamp??rampStroke(doc,hover,rampWidth) : null;
  // Suppress the old stamps under the merged preview, including on a bend.
  const covered=stamp?.replace??drag?.covered;
  for(const g of $('features').querySelectorAll('[data-ramp],[data-course]'))
    g.style.display=covered?.includes(doc.shapes[+(g.dataset.ramp??g.dataset.course)])?'none':'';
  if(stamp?.shape) featureMark(group,stamp.shape);
  const measured=stamp?.shape??(drag?.resize?doc.shapes[selected]:null);
  if(measured) {
    const {lanes,rings}=measured;
    if(lanes!=null) {
      const loop=rampLoop(measured);
      const [x,y]=measured.arc?.at(drag?.reverse?0:-1)??rings[0][0];
      const badge=svg('g',{transform:'translate('+x+' '+(y-5-18/unit)+') scale('+1/unit+')'},group);
      const w=loop?64:lanes>99?86:68;
      svg('rect',{x:-w/2,y:-11,width:w,height:22,rx:6,fill:'#142329',stroke:'#78debe'},badge);
      svg('text',{y:4,fill:'#b4f4df','text-anchor':'middle','font-size':12,'font-weight':600},badge)
        .textContent=loop?'整圈悬崖斜坡':lanes===0?'最窄':(measured.arc?'约 ':'')+lanes+' 格';
    }
  }
  if(draft.length||drawing()&&roadType(kind)&&hover) {
    const path=hover&&(tool==='pen'||!draft.length)?[...draft,hover]:draft;
    const projected=roadDraft(path);
    const points=projected?.points??path;
    if(roadType(kind)) featureMark(group,{type:kind,rings:[points]});
    else svg('polyline',{points:points.map(p=>p.join(',')).join(' '),stroke:'#fff','stroke-width':2/unit,
      'stroke-linejoin':'round',fill:kind===0?fillOf({water:true,level:strokeLevel}):gameplay(kind)?gameColor({type:kind,...gameDefaults[kind]}):colors[kind],'fill-opacity':.6},group);
    for(const [x,y] of kind==='highway'?points:tool==='brush'?points.slice(0,1):points.slice(0,draft.length))
      svg('circle',{cx:x,cy:y,r:4/unit,fill:'white',stroke:'#23404c','stroke-width':1/unit},group);
    if(projected?.startHost) showContact(points[0],projected.startHost);
    if(projected?.snap) showContact(projected.snap,projected.host);
  }
}
new ResizeObserver(()=>{transform();handles();}).observe($('viewport'));

function pointer(e) {
  const {x,y}=new DOMPoint(e.clientX,e.clientY).matrixTransform($('scene').getScreenCTM().inverse());
  return [x,y];
}
const inside=([x,y])=>x>=0&&x<=doc.w*2&&y>=0&&y<=doc.h*2;
function nearest(p,edge=false) {
  const shape=doc.shapes[selected];
  let best=(10/unit)**2,match=null;
  if(shape&&!shape.exact&&shape.type!=='ramp') shape.rings.forEach((ring,ri)=>{
    const positions=edge&&roadType(shape.type)?roadPoints(shape):ring;
    let anchor=0;
    positions.forEach((a,i)=>{
      if(a===ring[anchor+1]) anchor++;
      if(edge&&roadType(shape.type)&&i+1===positions.length) return;
      const d=edge?segmentDistance2(p,a,positions[(i+1)%positions.length]):distance2(p,a);
      if(d<best) {best=d;match=[ri,positions===ring?i:anchor];}
    });
  });
  return match;
}
function penPoint(p,e) {
  if(kind==='trail') return trailPenPoint(draft.at(-1),p,doc,e.shiftKey);
  return kind!=='highway'&&e.shiftKey&&draft.length?snapEdge(draft.at(-1),p):p;
}
function flowMark(group,[a,b],down,invalid=false) {
  const x=(a[0]+b[0])/2,y=(a[1]+b[1])/2;
  const heading=Math.atan2(down[1],down[0])*180/Math.PI;
  const stroke={'stroke-width':2,'vector-effect':'non-scaling-stroke','stroke-linecap':'round'};
  svg('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:invalid?'#ffac84':'#b6fffa',...stroke},group);
  const arrow=svg('g',{transform:'translate('+x+' '+y+') rotate('+heading+')'},group);
  svg('path',{d:'M-4 -2.5L-1 0L-4 2.5 M0 -2.5L3 0L0 2.5',stroke:'white',
    fill:'none','stroke-linejoin':'round',...stroke},arrow);
}
function drawFlow() {
  $('flow').replaceChildren();
  flows=waterFlows(doc);
  for(const {lip,down,invalid} of flows) flowMark($('flow'),lip,down,invalid);
}
function showFlow(shape) {
  const contacts=flows.filter(f=>f.high===shape||f.low===shape);
  if(contacts.some(f=>f.invalid)) return status('相接的水域跨了多级，请补一片中间水面。',true);
  if(contacts.length) {
    const {high,low}=contacts[0];
    return status(levelName(high.level)+' → '+levelName(low.level)+'，生成时自动规划瀑布。两岸空间充足时，宽水面可自动分流。');
  }
  status('已画好'+levelName(shape.level)+'水域。下一笔会重新取水位。');
}
function featureMark(group,shape,index=-1) {
  const points=shape.rings[0],active=index<0||index===selected;
  const attrs={'data-index':index,'stroke-linecap':'round','stroke-linejoin':'round'};
  if(shape.type==='ramp') {
    const anchor=cliffAt(doc.shapes,points[0],3),[x,y]=points[0];
    const g=svg('g',{'data-ramp':index},group);
    if(shape.arc) {
      const ink=svg('g',{'data-course':index},index<0?$('slopePreview'):$('slopesInk'));
      const points=shape.arc.map(p=>p.join(',')).join(' '),fill=anchor?'#b98147':'#a5453f';
      const loop=rampLoop(shape);
      for(const [width,stroke] of [[9.6,active?'white':'#583d27'],[8.4,fill],[5,'#ffefc7'],[3.5,fill],[.75,'#ffefc7']])
        svg(loop?'polygon':'polyline',{...attrs,points,fill:'none',stroke,'stroke-width':width,'stroke-linecap':'butt'},ink);
      for(const [end,[cx,cy]] of [shape.arc[0],shape.arc.at(-1)].entries()) {
        if(loop&&!end) continue;
        const grip='translate('+cx+' '+cy+')';
        const handle=svg('g',{'data-grip':grip,transform:grip+' scale('+1/unit+')'},g);
        svg('circle',{...attrs,r:active?5:3.5,fill:active?'#81f1cf':'#fff5d6',stroke:'#3c3024','stroke-width':1.25},handle);
        if(index>=0) svg('circle',{...attrs,r:8,fill:'transparent','data-end':end},handle);
      }
      return;
    }
    g.setAttribute('transform','translate('+x+' '+y+') rotate('+(anchor?.angle??0)+')');
    const width=rampSize(shape.lanes),side=width/2-1.6;
    svg('rect',{...attrs,x:-width/2,y:-4.5,width,height:9,rx:1,
      fill:anchor?'#b98147':'#a5453f',stroke:active?'white':'#583d27','stroke-width':active ? .85 : .55},g);
    svg('path',{...attrs,d:[-2,0,2].map(y=>'M'+(-side)+' '+y+'H'+side).join(' '),stroke:'#ffefc7','stroke-width':.75},g);
    return;
  }
  const highway=shape.type==='highway';
  const route=roadPoints(shape);
  const base={...attrs,'stroke-linejoin':highway?'miter':'round','stroke-linecap':highway?'butt':'round',points:route.map(p=>p.join(',')).join(' '),fill:'none'};
  const width=highway?4.2:2.2;
  svg('polyline',{...base,stroke:active?'white':highway?'#39474f':'#835337','stroke-width':width+(active?1.8:.8)},group);
  svg('polyline',{...base,stroke:highway?'#5e6a71':'#d89f60','stroke-width':width},group);
  if(highway) svg('polyline',{...base,stroke:'#fff4d3','stroke-width':.5,'stroke-dasharray':'3 3'},group);
  // A highway has a flat cap. A click exactly at its tip can be a
  // fraction of a pixel beyond the painted stroke, especially off paper.
  if(index>=0&&(tool==='node'||tool==='select')) for(const [x,y] of [points[0],points.at(-1)])
    svg('circle',{cx:x,cy:y,r:7/unit,fill:'transparent','data-index':index},group);
}
function rampPoint(p) {
  const at=cliffAt(doc.shapes,p,Math.max(3,12/unit))?.point;
  if(!at||!inside(at)) return null;
  const [x,y]=mapCell(at,doc.w);
  return Math.abs(x-y)<doc.w && x+y>doc.w && x+y<=doc.w+2*doc.h ? at : null;
}
function finish() {
  const road=roadType(kind);
  if(draft.length<(road?2:3)) return notify(road?'请至少画出一段道路。':'至少需要三个节点。');
  const route=roadDraft(draft);
  const ring=route?.points??(tool==='brush'?simplify(draft,1.6):draft);
  if(kind==='highway'&&!spacedHighway(ring)) {
    if(tool==='brush') cancel();
    return notify('公路每段至少留 6 格，请拉开端点或拐点。');
  }
  if(gameplay(kind)) return addGameObject(ring);
  const shape=road?{type:kind,rings:[ring]}:layer(kind,[ring]);
  if(shape.water) shape.level=strokeLevel;
  remember();doc.shapes.push(shape);
  draft=[];hover=null;selected=-1;vertex=null;draw();
  if(shape.water) showFlow(shape);
  if(route?.startHost&&route.snap) status('小路两端均已吸附，生成时会规划两处路口。');
  else if(route?.startHost) status('小路起点已吸附到'+featureLabels[route.startHost]+'。');
  else if(route?.snap) status(featureLabels[kind]+'末端已吸附到'+featureLabels[route.host??'highway']+'，生成时在此接入。');
  else if(kind==='highway') status('公路已沿格线绘制。按 N 拖动拐点，两侧路段会保持直角。');
  else if(road) status('已画好小路。按 N 可继续调整曲线，路口和过崖位置在规划时确定。');
}
function cancel() {
  if(drag?.before) doc=drag.before.doc;
  drag=null;draft=[];hover=null;vertex=null;selected=-1;draw();
}
function removeSelected() {
  if(draft.length) {draft.pop();draw();return;}
  if(selected<0) return;
  const shape=doc.shapes[selected];
  if(tool==='node'&&!vertex&&shape.type!=='ramp') return;
  if(vertex&&roadType(shape.type)&&shape.rings[0].length<=2) return notify('道路至少需要两个节点。按 V 选择整条道路可删除。');
  if(vertex && !roadType(shape.type) && shape.rings[vertex[0]].length<=3 && shape.rings.length===1)
    return notify('闭合区域至少需要三个节点，切换选择工具可删除整个区域。');
  if(vertex) {
    const [r,i]=vertex;
    let path;
    if(shape.type==='highway') {
      const remaining=shape.rings[r].filter((_,k)=>i!==k);
      path=highwayStroke(remaining,{...doc,shapes:[]}).points;
      if(!spacedHighway(path)) return notify('删除这个拐点会让路段过短，请先拖开相邻节点。');
    }
    remember();
    if(path) shape.rings[r]=path;
    else if(!roadType(shape.type)&&shape.rings[r].length===3) shape.rings.splice(r,1);
    else shape.rings[r].splice(i,1);
    vertex=null;
  } else {
    remember();
    if(shape.type==='start') for(const s of doc.shapes) if(s.owner===shape.id) {
      s.owner='';notify('关联对象已解除玩家指定。');
    }
    doc.shapes.splice(selected,1);selected=-1;
  }
  draw();
}
function reorder(offset) {
  const to=selected+offset;
  if(to<0||to>=doc.shapes.length) return;
  remember(); doc.shapes.splice(to,0,...doc.shapes.splice(selected,1));selected=to;draw();
}
$('delete').onclick=removeSelected;
$('lower').onclick=()=>reorder(-1);$('raise').onclick=()=>reorder(1);
$('copy').onclick=()=>{
  remember();
  const clone=structuredClone(doc.shapes[selected]);
  clone.rings=clone.rings.map(r=>r.map(([x,y])=>[x+6,y+6]));
  doc.shapes.splice(++selected,0,clone);vertex=null;draw();
};
$('simplify').onclick=()=>{
  const shape=doc.shapes[selected],old=nodeCount(shape);
  remember();
  shape.rings=shape.rings.map(ring=>simplify(ring,1.6,roadType(shape.type)));vertex=null;
  draw();notify('简化前 '+old+' 点，当前 '+nodeCount(shape)+' 点。');
};
const viewport=$('viewport');
viewport.addEventListener('wheel',e=>{
  e.preventDefault();scaleAt(e.deltaY>0?1/1.16:1.16,e);
},{passive:false});
viewport.oncontextmenu=e=>e.preventDefault();
viewport.onpointerdown=e=>{
  if(working||drag||e.target.closest('button,#zoom,#compare')) return;
  if(e.button===2) {cancel();return;}
  // pointerdown runs before the browser commits a focused number input.
  // Commit the brush amount before placing a stamp or redrawing controls.
  const active=document.activeElement;
  if(active?.matches('#properties input')) {
    if(!active.reportValidity()) {e.preventDefault();return;}
    active.blur();
  }
  viewport.setPointerCapture(e.pointerId);
  if(view!=='edit'||tool==='pan'||space||e.button===1) {
    drag={type:'pan',x:e.clientX-pan[0],y:e.clientY-pan[1]};return;
  }
  if(trace) return;
  const p=pointer(e);
  if(drawing()) {
    if(gameplay(kind)&&gameDefaults[kind].exact) {
      const site=snapSite(p,doc);
      if(!site) return notify('请单击地图内的格子。');
      return addGameObject([site]);
    }
    if(kind==='ramp') {
      const q=rampPoint(p);
      if(!q) return notify('请点在相差一级的陆地崖线上，避开水岸。');
      hover=q;
      const click=rampStroke(doc,q,rampWidth);
      drag={type:'ramp',start:p,measure:rampDrag(doc,q),click,stamp:click};
      handles();return;
    }
    if(!draft.length&&kind===0) strokeLevel=surfaceAt(doc.shapes,p).level;
    if(tool==='brush') {draft=[p];hover=null;drag={type:'brush'};}
    else if(roadType(kind)&&draft.length>=2&&distance2(p,draft.at(-1))*unit*unit<36) {finish();return;}
    else if(!roadType(kind)&&draft.length>=3&&distance2(p,draft[0])*unit*unit<100) {finish();return;}
    else {
      const next=penPoint(p,e);
      if(!draft.length||distance2(draft.at(-1),next)*unit*unit>4) draft.push(next);
      hover=null;
    }
    handles();controls();return;
  }
  if(tool==='select'&&e.target.dataset.start!==undefined) {
    selected=-1;vertex=null;
    drag={type:'start',index:+e.target.dataset.start,start:p,before:checkpoint()};draw();return;
  }
  vertex=tool==='node'?nearest(p):null;
  if(!vertex && !(tool==='node'&&nearest(p,true))) selected=Number(e.target.dataset.index??-1);
  const last=edgeTap;edgeTap=null;
  if(selected>=0) {
    const shape=doc.shapes[selected];
    kind=kindOf(shape);
    if(tool==='node') {
      vertex=nearest(p);
      const edge=!vertex&&nearest(p,true);
      if(edge) {
        // Updating an SVG path replaces the event target. Pair pointer
        // presses by geometric edge even when no DOM dblclick survives.
        const [ri,i]=edge;
        if(e.shiftKey||(last&&last.shape===shape&&last.ri===ri&&last.i===i&&
            e.timeStamp-last.time<500&&distance2(p,last.p)*unit*unit<36)) {
          insertNode(shape,ri,i,p);
        } else edgeTap={shape,ri,i,p,time:e.timeStamp};
      }
    }
    if(vertex||tool==='select'||shape.type==='ramp'||shape.exact) {
      drag={type:vertex?'node':'shape',start:p,before:checkpoint()};
      if(roadType(shape.type)) drag.links=roadLinks(doc,selected);
      if(shape.type==='ramp'&&shape.arc&&e.target.dataset.end!=null) {
        const end=+e.target.dataset.end;
        const arc=end?shape.arc:shape.arc.slice().reverse();
        drag.fixed=arc[0];drag.reverse=!end;
        drag.resize=rampDrag(doc,arc[0],arc);
      }
    }
  }
  draw();
};
function measureRamp(gesture,p) {
  // A click stays a click no matter how long the pointer was held.
  if(!gesture.moved&&distance2(gesture.start,p)*unit*unit<16) return gesture.click;
  gesture.moved=true;
  return gesture.measure?.(p,Infinity,8/unit)??gesture.click;
}
viewport.onpointermove=e=>{
  if(drag?.type==='pan') {pan=[e.clientX-drag.x,e.clientY-drag.y];transform();return;}
  if(view!=='edit'||trace||working) return;
  const p=pointer(e);
  $('coords').textContent=inside(p)?'X / Y  '+mapCell(p,doc.w).join(' , '):'地图框外';
  if(!drag) {
    if(kind==='ramp'&&drawing()) {hover=rampPoint(p);handles();}
    if(kind===0&&!draft.length&&drawing()) {
      const hit=doc.shapes[e.target.dataset.index];
      $('strokeLevel').textContent=levelName(hit?.type?surfaceAt(doc.shapes,p).level:hit?.level??0);
    }
    if(tool==='pen'&&draft.length||drawing()&&roadType(kind)) {hover=penPoint(p,e);handles();}
    return;
  }
  if(drag.type==='ramp') {
    drag.stamp=measureRamp(drag,p);
    handles();return;
  }
  if(drag.type==='brush') {
    if(distance2(draft.at(-1),p)*unit*unit>9) {draft.push(p);handles();}
    return;
  }
  if(!drag.changed&&distance2(p,drag.start)*unit*unit<4) return;
  if(drag.type==='start') {
    const [x,y]=mapCell(p,doc.w);
    if(Math.abs(x-y)<doc.w&&x+y>doc.w&&x+y<=doc.w+2*doc.h) {
      doc.starts[drag.index]=[x,y];drag.changed=true;draw();
    }
    return;
  }
  const shape=doc.shapes[selected];
  if(shape.exact) {
    const origin=drag.before.doc.shapes[selected].rings[0][0];
    const site=snapSite(p.map((v,i)=>origin[i]+v-drag.start[i]),doc);
    if(site) {shape.rings=[[site]];drag.changed=true;draw();}
    return;
  }
  if(shape.type==='ramp') {
    if(drag.fixed) {
      const result=drag.resize?.(p,Infinity,8/unit);
      if(result) {
        result.shape.arc[0]=drag.fixed;
        if(drag.reverse) result.shape.arc.reverse();
        drag.covered=result.replace.filter(s=>s!==shape);
        doc.shapes[selected]=result.shape;drag.changed=true;draw();
      }
      return;
    }
    const source=drag.before.doc.shapes[selected];
    const q=rampPoint(p.map((v,i)=>v-drag.start[i]+source.rings[0][0][i]));
    if(q) {
      if(source.arc) {
        if(rampLoop(source)) return;
        const moved=centeredRamp(doc,q,source.lanes,source);
        if(!moved||rampLoop(moved)) return;
        doc.shapes[selected]=moved;
      } else {shape.rings=[[q]];delete shape.sweep;}
      drag.changed=true;draw();
    }
    return;
  }
  if(shape.type==='highway') {
    const before=drag.before.doc,source=before.shapes[selected];
    const path=drag.type==='node'?moveHighwayNode(source,vertex[1],p,before):
      moveHighway(source.rings[0],drag.start,p,before);
    if(path) {
      shape.rings=[path];followRoad(doc,drag.links,shape);
      drag.changed=true;draw();
    }
    return;
  }
  drag.changed=true;
  if(drag.type==='node') {
    const ring=shape.rings[vertex[0]],index=vertex[1];
    if(shape.type==='trail'&&(index===0||index===ring.length-1))
      drag.contact=trailContact(doc,p,shape);
    ring[index]=drag.contact?.point??p;
  } else {
    const dx=p[0]-drag.start[0],dy=p[1]-drag.start[1];
    shape.rings=drag.before.doc.shapes[selected].rings.map(r=>r.map(([x,y])=>[x+dx,y+dy]));
  }
  $('flow').replaceChildren();
  if(shape.type==='trail') {followRoad(doc,drag.links,shape);draw();return;}
  if(gameplay(shape.type)) {draw();return;}
  $('areas').querySelector('[data-index="'+selected+'"]').setAttribute('d',pathData(shape.rings));handles();
};
viewport.onpointerup=e=>{
  if(!drag) return;
  const old=drag;drag=null;
  if(old.type==='pan') handles();
  else if(old.type==='ramp') {
    hover=null;
    const stamp=measureRamp(old,pointer(e));
    const {shape,replace}=stamp;
    if(shape===replace[0]) {handles();return;}
    remember();applyRamp(doc.shapes,stamp);draw();
    status(rampLoop(shape)?'已绘制整圈悬崖斜坡。':shape.lanes==null?'已放置悬崖斜坡，宽度自动。沿崖拖动可指定两端。':
      shape.lanes===0?'已设置最窄悬崖斜坡。':(shape.arc?'沿崖坡面约 ':'坡面宽 ')+shape.lanes+' 格，不含两侧坡翼。');
  }
  else if(old.type==='brush') {
    if(roadType(kind)&&distance2(draft.at(-1),pointer(e))) draft.push(pointer(e));
    if(draft.length>=(roadType(kind)?2:3)) finish();else cancel();
  } else if(old.changed) {
    remember(old.before);
    if(old.covered?.length) {
      const current=doc.shapes[selected];
      doc.shapes=doc.shapes.filter(s=>!old.covered.includes(s));
      selected=doc.shapes.indexOf(current);
    }
    draw();
  }
};
viewport.onpointercancel=cancel;
viewport.onpointerleave=()=>{
  $('coords').textContent='';
  if(!drag&&hover) {hover=null;handles();}
  if(!draft.length) $('strokeLevel').textContent='自动';
};
function insertNode(shape,ri,i,p) {
  const ring=shape.rings[ri];
  if(shape.type==='highway') {
    const at=highwayStroke([ring[i],p],{...doc,shapes:[]}).points.at(-1);
    if(!at||!spacedHighway([ring[i],at,ring[i+1]])||
       segmentDistance2(at,ring[i],ring[i+1])>0) return notify('请在直路中段插点，两侧各留 6 格。');
    p=at;
  }
  remember();ring.splice(i+1,0,p);vertex=[ri,i+1];
}
viewport.ondblclick=e=>{
  if(view!=='edit'||trace||working||tool!=='node'||selected<0||e.target.closest('button')) return;
  const p=pointer(e),edge=nearest(p,true);
  if(!edge||nearest(p)) return;
  const [ri,i]=edge;
  insertNode(doc.shapes[selected],ri,i,p);draw();
};
for(const [i,text] of [...materials.entries(),...Object.entries(featureLabels)]) {
  const b=document.createElement('button'),swatch=document.createElement('i');
  swatch.className='swatch';
  if(typeof i==='number') swatch.style.background=colors[i];
  else b.title=i==='ramp'?'沿陆崖拖出悬崖斜坡的起点和终点，单击按选定宽度放置':i==='highway'?'沿格线画公路，靠近主路自动吸附':'小路两端可吸附到小路或公路，按回车或双击结束';
  b.dataset.kind=i;b.append(swatch,text);
  b.onclick=()=>{
    if(view!=='edit') setView('edit');
    if(i!==kind) {draft=[];hover=null;vertex=null;}
    kind=i;
    const shape=doc.shapes[selected];
    if(shape&&!shape.type&&typeof kind==='number') {
      if(kindOf(shape)!==kind) {
        remember();doc.shapes[selected]=layer(kind,shape.rings);
        if(kind===0) doc.shapes[selected].level=shape.level;
      }
      draw();
    } else if(shape&&roadType(shape.type)&&roadType(kind)) {
      if(shape.type!==kind) {
        const path=kind==='highway'?highwayStroke(shape.rings[0],doc,true).points:shape.rings[0];
        if(kind==='highway'&&!spacedHighway(path)) {kind=shape.type;return notify('道路太短，无法改成公路。');}
        remember();shape.type=kind;shape.rings=[path];vertex=null;delete shape.linear;
      }
      draw();
    } else setTool(tool==='brush'?'brush':'pen');
  };
  $('swatches').append(b);
}
$('undo').onclick=()=>travel(history,future);$('redo').onclick=()=>travel(future,history);
$('fit').onclick=fit;$('minus').onclick=()=>scaleAt(1/1.25);$('plus').onclick=()=>scaleAt(1.25);
$('grid').onclick=()=>{grid=!grid;draw();};
$('help').onclick=()=>$('helpDialog').showModal();$('closeHelp').onclick=()=>$('helpDialog').close();
for(const b of all('[data-tool]')) b.onclick=()=>setTool(b.dataset.tool);
for(const b of all('[data-view]')) b.onclick=()=>setView(b.dataset.view);
$('rampWidth').onchange=()=>{
  const input=$('rampWidth'),shape=doc.shapes[selected];
  const width=input.value===''?null:+input.value;
  if(!input.validity.valid||width!=null&&!Number.isSafeInteger(width)) {
    controls();return notify('请填写非负整数，或留空自动选宽。');
  }
  if(shape?.type==='ramp') {
    if(shape.lanes===width) return;
    const measured=width!=null&&(shape.arc||width>6)?centeredRamp(doc,shape.rings[0][0],width):null;
    remember();
    if(measured) doc.shapes[selected]=measured;
    else {shape.lanes=width;delete shape.sweep;delete shape.arc;}
  } else rampWidth=width;
  draw();
};
$('waterLevel').onchange=()=>{
  if(!doc.shapes[selected]?.water) return;
  remember();doc.shapes[selected].level=+$('waterLevel').value;draw();showFlow(doc.shapes[selected]);
};
$('clearStarts').onclick=()=>{remember();doc.starts=[];draw();};
$('players').onchange=()=>{
  const before=checkpoint();
  if(doc.shapes.some(s=>s.player>+$('players').value)) {
    controls();return notify('请先删除或改号超出人数的固定出生点。');
  }
  doc.players=+$('players').value;doc.starts=[];
  remember(before);draw();
};
$('roll').onclick=()=>{
  $('seed').value=crypto.getRandomValues(new Uint32Array(1))[0];invalidate();controls();
};
$('opacity').addEventListener('input',draw);
for(const input of all('#editPanel input:not(#properties input):not(#fills input):not(#opacity):not(.outputPanel input):not(#rampWidth)')) input.addEventListener('input',invalidate);
window.addEventListener('keydown',e=>{
  if(drag&&e.key==='Escape') {cancel();return;}
  if(working||trace||drag||document.querySelector('dialog[open]')||e.target.closest('input,select,textarea')) return;
  const key=e.key.toLowerCase(),mod=e.ctrlKey||e.metaKey;
  if(mod) {
    if(key==='z'||key==='y'||key==='s') {
      e.preventDefault();
      $(key==='s'?'save':key==='y'||e.shiftKey?'redo':'undo').click();
    }
    return;
  }
  if(key==='0') fit();
  if(key==='escape') {if(view==='edit') cancel();else setView('edit');return;}
  if(view!=='edit') return;
  const tools={v:'select',p:'pen',n:'node',h:'pan',b:'brush'};
  if(tools[key]) setTool(tools[key]);
  if(key==='g') $('grid').click();
  if(key===' ') {e.preventDefault();space=true;controls();}
  if(key==='enter'&&draft.length) {e.preventDefault();finish();}
  if(['delete','backspace'].includes(key)) {e.preventDefault();removeSelected();}
});
window.addEventListener('keyup',e=>{if(e.key===' ') {space=false;controls();}});
window.addEventListener('blur',()=>{space=false;});


function busy(label) {
  working=!!label;$('busy').hidden=!label;
  $('busy').querySelector('span').textContent=label||'';
  controls();
}
async function api(action,body) {
  if(location.protocol==='file:') throw Error('请从启动脚本打开本机工作台，再调用独立生成器。');
  const response=await fetch('/api/'+action,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const result=await response.json();
  if(!response.ok) throw Error(result.error+(result.id?'\n快照目录 '+result.id:''));
  return result;
}
function options() {
  const values={};
  for(const input of all('#seed,#start-area,#basicSliders input,#extraSliders input')) {
    if(!input.value||!input.reportValidity()) throw Error('请检查地图参数。');
    values[input.id]=Number(input.value);
  }
  values.tech=+$('tech').checked;
  return values;
}
function explain(message) {
  const saving=message.match(/insufficient bridge saving .*?saving=(-?\d+) required=(\d+)/);
  if(saving) return '道路在这里跨水。架桥'+(+saving[1]>0?'只能缩短 '+saving[1]+' 格':'无法缩短路程')+
    '，至少需要缩短 '+saving[2]+' 格。请调整过水位置或沿岸绕行。';
  const rules=[
    ['unseparated cliff tiers','两级崖线重叠，请在高地外侧补上低一级台地，或向内移动高地边缘。'],
    ['water above adjacent land','高位水面超出了自动补岸范围，请把水边往台地内收，或按 V 选中水域调整水位。'],
    ['water covers the whole map','水域覆盖了整张地图，请用平原画出陆地或岛屿。'],
    ['invalid water step','两片水的落差超过一级，请补一片中间水面，或按 V 选中水域调整水位。'],
    ['incompatible network heights','道路在这里没有足够的直段安放坡面或桥头。请把过崖处拉直，给两端留出落脚点。'],
    ['no native grade for the requested interface','这段道路没有可接的坡面。请让过崖处沿地图格线延伸一小段。'],
    ['no dry cliff for drawn ramp','悬崖斜坡附近没有可用的陆崖，请移到相差一级的陆地交界。'],
    ['drawn ramp width conflicts','这里已有不同宽度的通道，请改为自动宽度，或将悬崖斜坡移开。'],
    ['invalid drawn ramp width','悬崖斜坡宽度必须是非负整数，留空可自动选宽。'],
    ['invalid drawn ramp endpoints','悬崖斜坡缺少完整的起点、终点或宽度。'],
    ['no free shoulder for drawn ramp','悬崖斜坡端点附近没有安放坡翼的空间，请将端点沿崖线移开几格。'],
    ['drawn ramp overlaps','坡面与其他通道或岸边重叠，请把端点拖到空旷处。'],
    ['drawn circuit requires','整圈悬崖斜坡需要一条完整的陆崖，请让两端避开水岸和地图边界。'],
    ['ramp outside map','悬崖斜坡需要落在地图内的陆崖上。'],
    ['drawn slope meets adjacent tier','两级悬崖在标记处靠得太近，坡面无法落地。请在这里拉开两条崖线。'],
    ['drawn slope landing mismatch','标记处的坡面和相邻地形接不上，请调整附近的崖线或悬崖斜坡端点。'],
    ['reserved port approach','标记处需要给相邻通道留出接入空间，请调整附近的崖线或路口。'],
    ['no landing space for drawn ramp','悬崖斜坡两侧没有可连通的落脚点，请检查相邻台地、岸线和道路。'],
    ['road outside map','这条路完全在图框外。道路可以出图，请让其中一段经过地图。'],
    ['unreachable bridge route','跨水道路的两端在可玩范围内无法连通。请检查标记处的道路及通往桥头的路段。'],
    ['unreachable bridge landing','跨水道路有一处桥头无法到达，请检查标记附近的岸线和悬崖斜坡。'],
    ['blocked bridge landing','这处桥头没有可通行的落脚点，请把过水段移到较平坦的岸边。'],
    ['insufficient bridge saving','这段桥绕行距离太短，未达到架桥条件。请调整过河位置。'],
    ['no compatible road junction','这里放不下路口，请把交点移到直路段，并让两侧留出接入空间。'],
    ['two distinct points','道路起点和终点落在同一格，请拉开两点。'],
    ['drawn road needs room','这条路在图框内太短，请将图内路段加长。'],
    ['water contact too near map boundary','两片水相接处离地图边缘太近，请把交界移到图内，给两岸留出空间。'],
    ['water contact would separate a basin','调整水口后会截断水面，请加宽交界处的狭窄水道。'],
    ['water levels need an open contact','水面相互包围，无法判断流向。请改成两片水在一侧相接。'],
    ['waterfall requires a straight','上下游接触处过于曲折，请让两片水在一段较开阔的岸边相接。'],
    ['multiple downstream','该水域连接了多个下游水面，请保留一个下游。'],
    ['misses the map','有区域在地图内不足一格，请放大、移动或删除该区域。'],
    ['not a NewGenerator','请打开 NewGenerator 的规划图、引导图或地形 SVG。普通图片请通过「导入图片」提取轮廓。'],
    ['failed stage=plan-starts','当前地形无法容纳全部出生点。请检查平地、道路和出生区大小。'],
    ['failed stage=read-design','无法读取地形，请检查区域、层级和地图尺寸。'],
  ];
  return rules.find(([match])=>message.includes(match))?.[1] ||
    message.split('\n').find(s=>s.includes('failed')) || message.slice(0,160);
}

function reportError(message) {
  // The first coordinate of a failed survey is the brush anchor.
  // Prefer the conflicting cell when the planning detail supplies one.
  const locations=Array.from(message.matchAll(/\bat \((\d+),\s*(\d+)\)/g));
  const match=message.includes('no landing space for drawn ramp')?locations.at(-1):locations[0];
  const objects=new Map(doc.shapes.filter(s=>s.id).map(s=>[s.id,s]));
  const object=message.split(/[^\w.-]+/).map(token=>objects.get(token)).find(Boolean);
  const unreachable=message.match(/unreachable ore at .*?free cells=(\d+)/);
  const shortage=message.match(/needs (\d+) connected(?:, reachable)? free land cells; available (\d+)/);
  const rods=message.match(/ore pillars at .*?requested (\d+) fitted (\d+)/);
  const reason=rods?' 需要 '+rods[1]+' 根矿柱，当前可以放 '+rods[2]+' 根。每根周围须留 8 格同种矿石。':
    message.includes('ore pillars block access')?' 矿柱会堵住通道，请移动矿区或减少矿柱。':
    unreachable?' 有 '+unreachable[1]+' 格空地，但出生点无法走到这里。请检查悬崖斜坡或过水通道。':
    shortage?' 需要 '+shortage[1]+' 格相连的空地，当前可用 '+shortage[2]+' 格。':
    message.includes('no walkable descent')?' 所在高地没有可通行的下坡通道。请检查悬崖斜坡或连通性。':
    message.includes('no visible buildable 6x6')?' 周围缺少连续可见的 6×6 可建造平地。':
    message.includes('on water')?' 位于水面，请移到陆地。':
    message.includes('overlaps')?' 与其他指定对象重叠，请移开。':
    message.includes('empty area')?' 范围内没有可用格，请扩大范围。':' 无法放置，请检查位置和可用空间。';
  const title=object?gameNames[object.type]+' '+object.id+reason:explain(message);
  let where='';
  if(object) {
    selected=doc.shapes.indexOf(object);kind=object.type;vertex=null;
    problem=object.rings[0][0];$('locate').hidden=false;
    setTool('select');
  }
  if(match) {
    const at=[+match[1],+match[2]],position=cellCenter(at,doc.w);
    if(inside(position)) {
      problem=position;
      const anchorOnly=locations.length===1&&message.includes('no landing space for drawn ramp');
      where=(anchorOnly?' 悬崖斜坡定位格 (':' 地图格 (')+at.join(', ')+')';
      $('locate').hidden=false;
    }
  }
  $('log').textContent=message;$('diagnostics').open=false;
  $('diagnostics').hidden=message===title;
  status(title+where,true);notify(title+where);handles();
  $('diagnostics').parentElement.scrollIntoView({block:'nearest'});
}
$('locate').onclick=()=>{
  if(!problem) return;
  zoom=4;transform();
  pan=[(doc.w-problem[0])*unit,(doc.h-problem[1])*unit];
  transform();handles();
};
// Keep only result URLs. An edited drawing or a changed non-seed
// control starts a new pair. Preview-only runs never displace a map.
let comparisonKey='',comparisons=[];
function saveComparison(result,design,opts,render) {
  const key=JSON.stringify({...opts,seed:undefined,...render})+design.replace(/ data-seed="\d+"/,'');
  if(key!==comparisonKey) comparisons=[];
  comparisonKey=key;
  comparisons=comparisons.filter(r=>r.seed!==result.seed).slice(-1);
  comparisons.push(result);
  $('compare').replaceChildren();
  for(const row of comparisons) {
    const button=document.createElement('button');
    button.textContent='种子 '+row.seed;
    button.onclick=()=>{
      if(!row[view]||working) return;
      $('seed').value=row.seed;
      displayResult(row);
      $('result').src=row[view];
    };
    $('compare').append(button);
  }
}
function showAdvisories(result,amounts) {
  const box=$('advisories'),rows=[];
  const notices=result.advisories??Array.from((result.log||'').matchAll(/^ADVISORY ([^\r\n]+)/gm),m=>m[1]);
  const marker=id=>doc.shapes.find(s=>s.id===id)?.rings[0][0];
  const seat=id=>doc.shapes.find(s=>s.type==='start'&&s.player===Number(id))?.rings[0][0];
  for(const line of notices) {
    const access=line.match(/^layout-access=(\w+) id=(\S+) x=(\d+) y=(\d+)$/);
    const area=line.match(/^layout-start-area=(\d+) requested=(\d+)(?: player=(\d+))?/);
    if(access) {
      const [,type,id,x,y]=access;
      const label={crest:id+' 号出生点所在高地没有下坡通道',start:id+' 号出生点与其他陆地不连通',
        ore:'矿区 '+id+' 没有可用的陆路',tech:'科技建筑 '+id+' 没有可用的陆路'}[type];
      if(label) rows.push([label,cellCenter([+x,+y],doc.w)]);
    } else if(area) {
      rows.push([(area[3]?area[3]+' 号':'')+'出生区 '+area[1]+' 格，目标 '+area[2]+' 格',seat(area[3])]);
    }
  }
  for(const [id,target,actual] of amounts) if(+target&&+target!==+actual)
    rows.push(['矿区 '+id+' 实际价值 '+actual+'，目标 '+target,marker(id)]);
  if(!rows.length) return;
  box.hidden=false;box.textContent=rows.length+' 条提醒';
  for(const [label,at] of rows) {
    const row=document.createElement(at?'button':'p');
    row.textContent=label;
    if(at) {
      row.className='outline';row.title='在设计稿上定位';
      row.onclick=()=>{setView('edit');problem=at;$('locate').onclick();};
    }
    box.append(row);
  }
}
function displayResult(result) {
  preview=result;
  for(const [i,b] of [...$('compare').children].entries())
    b.setAttribute('aria-pressed',comparisons[i]===result);
  $('downloadPlan').hidden=false;$('downloadPlan').href=result.plan;
  $('downloadPlan').download=doc.name+'-'+result.seed+'.plan.svg';
  if(result.map) {
    $('download').hidden=false;$('download').href=result.map;
    $('download').download=doc.name+'-'+result.seed+'.yrm';
  }
  const text=result.map?'YRM 回读通过 · 种子 '+result.seed:'规划完成，尚未铺装。';
  const log=result.advisories?.map(a=>'ADVISORY '+a).join('\n')??result.log;
  const minerals=log?.match(/ADVISORY layout-mineral-excess=(\d+)/);
  const tech=log?.match(/ADVISORY layout-tech-excess=(\d+)/);
  const amounts=result.minerals??Array.from((result.log||'').matchAll(/^MINERAL (\S+) target=(\d+) actual=(\d+) cells=(\d+)(?: pillars=(\d+))?/gm),m=>m.slice(1));
  const receipts=amounts.map(([id,target,actual,cells,pillars])=>'\n'+id+' · '+cells+' 格'+
    (+pillars?'，'+pillars+' 根矿柱':'')+'，价值 '+actual+(!+target||target===actual?'':'（目标 '+target+'）'));
  status(text+receipts.join('')+
    (minerals?'\n指定矿区超出对应预算 '+minerals[1]+'，已保留。':'')+
    (tech?'\n指定科技建筑超过自动配额 '+tech[1]+' 座，已全部保留。':'')+
    '\nRelease/TerrainStudio/'+result.id+
    (result.map&&!result.image?'\n未取得渲染图，显示规划预览。'+(result.renderError||''):''));
  showAdvisories(result,amounts);
}
async function generate(action) {
  if(draft.length) return notify('请先完成轮廓，或按 Esc 取消绘制。');
  const full=action==='generate';
  try {
    const missing=freePlayers(doc);
    if(doc.fill?.start===false&&missing.length)
      return notify('请指定 '+missing.join('、')+' 号出生点，或开启出生点自动补齐。');
    const opts=options();
    busy(full?'正在生成并回读 YRM…':'正在检查区域并规划道路…');
    invalidate();status(full?'正在生成地图…':'正在规划…');
    const design=serialize({...doc,options:opts}),render={highlightOre:$('highlightOre').checked,markPlayers:$('markPlayers').checked};
    const result=await api(action,{svg:design,options:opts,...render,stages:$('stages').checked});
    result.seed=opts.seed;
    if(full) saveComparison(result,design,opts,render);
    displayResult(result);
    setView(result.image?'image':'plan');
    $('output').scrollIntoView({block:'nearest'});
  } catch(e) {
    reportError(e.message);
  } finally {busy(null);}
}
$('plan').onclick=()=>generate('plan');
$('generate').onclick=()=>generate('generate');
$('save').onclick=()=>{
  if(draft.length) return notify('请先完成轮廓或按 Esc 取消绘制。');
  const a=document.createElement('a');
  try {a.href=URL.createObjectURL(new Blob([serialize({...doc,options:options()})],{type:'image/svg+xml;charset=utf-8'}));}
  catch(e) {return notify(explain(e.message));}
  a.download=doc.name+'.terrain.svg';a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),1000);
};
let sizeAxis='width';
function syncImageSize(commit) {
  if(!pending||$('keepRatio').disabled) return;
  const help=$('dimHelp');
  if(!$('keepRatio').checked) {
    help.textContent='可分别设置宽高，宽高之和不能超过 511 格。';
    return;
  }
  const value=$(sizeAxis).valueAsNumber;
  if(!Number.isInteger(value)) return;
  const size=linkedImageSize(pending,sizeAxis,value);
  // Leave the active field alone while the user is still typing a number.
  const other=sizeAxis==='width'?'height':'width';
  $(other).value=size[other];
  if(commit) $(sizeAxis).value=size[sizeAxis];
  help.textContent=size[sizeAxis]===value?'按原图比例取整，宽高之和不能超过 511 格。':
    '每边至少 12 格，宽高之和最多 511 格。'+(commit?'已':'将')+'调整为 '+size.width+' × '+size.height+'。';
}
for(const axis of ['width','height']) {
  $(axis).oninput=()=>{sizeAxis=axis;syncImageSize(false);};
  $(axis).onchange=()=>{sizeAxis=axis;syncImageSize(true);};
}
$('keepRatio').onchange=()=>syncImageSize(true);
function dimensions(image=null) {
  pending=image;
  $('templateRow').hidden=!!image;$('template').value='';
  $('ratioRow').hidden=!image;
  $('width').disabled=$('height').disabled=false;
  $('newTitle').textContent=image?'设置底图尺寸':'新建地图';
  if(image) {
    sizeAxis='width';
    const ratio=image.width/image.height;
    const w=Math.round(Math.min(256,256*ratio,508*ratio/(ratio+1),Math.max(136,180*ratio)));
    const size=linkedImageSize(image,'width',w);
    $('originalSize').textContent='原图 '+image.width+' × '+image.height+' 像素';
    $('keepRatio').checked=!!size;$('keepRatio').disabled=!size;
    $('width').value=size?size.width:ratio>1?499:12;
    $('height').value=size?size.height:ratio>1?12:499;
    $('dimHelp').textContent=size?'按原图比例取整，宽高之和不能超过 511 格。':
      '原图比例超出地图尺寸范围，无法保持比例。每边至少 12 格，宽高之和最多 511 格。';
  } else {
    $('width').value=doc.w;$('height').value=doc.h;
    $('dimHelp').textContent='宽高之和不能超过 511。新建后可用撤销返回。';
  }
  $('confirmNew').textContent=image?'预览轮廓':'创建';
  $('newDialog').showModal();
}
$('template').onchange=()=>{
  const id=$('template').value;
  $('width').disabled=$('height').disabled=!!id;
  $('width').value=templates[id]?.[1]??doc.w;
  $('height').value=templates[id]?.[2]??doc.h;
  $('dimHelp').textContent=id?'载入示例的地形和参数，可撤销返回。':
    '宽高之和不能超过 511。新建后可用撤销返回。';
};
$('new').onclick=()=>dimensions();
$('newDialog').onclose=()=>{pending=null;releaseImages();};
$('cancelNew').onclick=()=>$('newDialog').close();
$('newForm').onsubmit=async e=>{
  e.preventDefault();
  syncImageSize(true);
  const w=+$('width').value,h=+$('height').value;
  if(w+h>511) {$('dimHelp').textContent='宽高之和为 '+(w+h)+'，请缩小到 511 以内。';return;}
  const id=$('template').value;
  $('newDialog').close();
  if(pending) return startTrace(pending,w,h);
  if(!id) {
    replace({name:'未命名地图',w,h,players:doc.players,starts:[],shapes:[]});
    status('已新建地图。选择一种地形，绘制第一个闭合轮廓。');return;
  }
  try {
    busy('正在打开示例…');
    const design=id==='west'?example():await openDesign(await (await fetch('examples/'+id+'.terrain.svg')).text());
    if(!design) throw Error('无法打开示例。');
    replace({...design,name:templates[id][0]},id==='river'?roadOptions:baseOptions);
    status(id==='gameplay'?'已载入 1 对 7 守城。选择玩法对象可查看编号、矿量或建筑数量。':
      id==='waterfall'?'一块一级台地和两片水域。上游水位为一级，下游为海平面。两片水域沿台地直边相接，可直接生成瀑布。':
      id==='valley'?'点选悬崖斜坡可拖动。按 N 调整弯道。生成时会在两片水之间规划分流，在道路交点安排路口。':
      id==='river'?'已载入双级瀑布。规划时会自动处理公路、小路和桥头。':'已载入示例，可编辑地形或更换种子。');
    $('editPanel').parentElement.scrollTop=0;
  } catch(err) {notify(err.message);}
  finally {busy(null);}
};
async function openDesign(raw) {
  const design=parseDesign(raw);
  if(!design) return parseDesign((await api('import',{svg:raw})).svg);
  const roads=design.shapes.filter(s=>s.type==='highway');
  if(roads.length>1||roads.some(s=>s.legacy)) {
    // Ask the same guide projector used by generation. Pass only the
    // roads, so opening an unfinished sketch never validates its lakes
    // or replaces editable terrain polygons with generated outlines.
    const shapes=roads.map(s=>({type:s.type,rings:s.legacy?[s.legacy]:s.rings}));
    const svg=serialize({...design,players:0,starts:[],shapes});
    const result=parseDesign((await api('import',{svg})).svg);
    const projected=result.shapes.filter(s=>s.type==='highway');
    if(projected.length!==roads.length||projected.some(s=>s.legacy))
      throw Error('公路未能对齐格线，请检查道路拐点。');
    roads.forEach((road,i)=>{road.rings=projected[i].rings;delete road.legacy;});
  }
  return design;
}
async function load(file) {
  if(!file||working||trace) return;
  const name=file.name.replace(/(\.(plan|terrain|guides))?\.[^.]+$/i,'')||'未命名地图';
  try {
    if(/\.svg$/i.test(file.name)) {
      if(file.size>8*1024*1024) throw Error('SVG 文件超过 8 MiB。');
      busy('正在读取地形和水级…');
      const raw=await file.text();
      const design=await openDesign(raw);
      if(!design) throw Error('无法识别地形格式。');
      replace({...design,name},baseOptions);
      const message=design.legacyOreValue?'已忽略旧稿圈选矿区的目标价值，改按范围铺矿。原文件未改动。':design.limitedLevels?'高于三级的地形已按三级载入，原文件未改动。':
        design.joinedRamps?'已合并相邻的自动宽度悬崖斜坡，原文件未改动。':
        design.shapes.some(s=>roadType(s.type))?'道路可延伸到图框外，按 N 调整节点。':'按 N 调整轮廓节点。';
      status('已打开 '+file.name+'。'+message);
      if(design.limitedLevels||design.legacyOreValue) notify(message);
    } else {
      if(!['image/png','image/jpeg','image/webp','image/bmp'].includes(file.type)) throw Error('请选择 PNG、JPEG、WebP、BMP 或地形 SVG。');
      if(file.size>32*1024*1024) throw Error('图片超过 32 MiB。');
      busy('正在读取底图…');
      const bitmap=await createImageBitmap(file);
      if(bitmap.width*bitmap.height>40000000) {bitmap.close();throw Error('图片超过 4000 万像素。');}
      const img={name,width:bitmap.width,height:bitmap.height,bitmap,url:URL.createObjectURL(file)};
      images.add(img);dimensions(img);
    }
  } catch(e) {notify(explain(e.message));}
  finally {busy(null);}
}
function choose(accept) {
  $('file').value='';$('file').accept=accept;$('file').click();
}
$('open').onclick=()=>choose('.svg');
$('image').onclick=()=>choose('.png,.jpg,.jpeg,.webp,.bmp');
$('file').onchange=()=>load($('file').files[0]);
window.ondragover=e=>e.preventDefault();
window.ondrop=e=>{e.preventDefault();if(!document.querySelector('dialog[open]')) load(e.dataTransfer.files[0]);};

function startTrace(source,w,h) {
  const surface=document.createElement('canvas');
  surface.width=w;surface.height=h;
  const ctx=surface.getContext('2d',{willReadFrequently:true});
  ctx.imageSmoothingEnabled=false;
  ctx.drawImage(source.bitmap,0,0,w,h);
  const pixels=ctx.getImageData(0,0,w,h).data,palette=paletteOf(pixels);
  if(!palette.length) return notify('图片完全透明，请换一张有地形内容的图片。');
  trace={ref:source,before:checkpoint(),pixels,palette};
  doc={name:source.name,w,h,players:doc.players,shapes:[],starts:[]};
  selected=-1;vertex=null;draft=[];tool='select';
  $('palette').replaceChildren();
  for(const entry of palette) {
    const swatch=document.createElement('i'),row=document.createElement('label'),select=document.createElement('select');
    const color='#'+entry.rgb.map(v=>v.toString(16).padStart(2,'0')).join('');
    row.className='row';swatch.className='swatch';swatch.style.background=color;
    materials.forEach((name,i)=>select.add(new Option(name,i)));
    select.value=entry.kind;select.onchange=()=>{entry.kind=+select.value;retrace();};
    row.append(swatch,color,select);$('palette').append(row);
  }
  $('mode').value=palette.every(({rgb:c})=>Math.max(...c)-Math.min(...c)<5)?'height':'color';
  $('resolution').textContent=source.width+' × '+source.height;
  $('blend').value=20;refreshRanges();
  setView('edit');retrace();$('tracePanel').parentElement.scrollTop=0;
}
function retrace() {
  if(!trace) return;
  const mode=$('mode').value,gray=mode==='height';
  $('palette').hidden=gray;$('thresholds').hidden=!gray;
  $('traceTips').textContent=gray?'低于海平面为水域，越亮地势越高。阈值依次升高，256 表示关闭该级。':'按原图主色指定地形，透明区域作平原。相近色合并，最多显示 10 种。';
  const thresholds=all('#thresholds input').map(input=>+input.value);
  $('apply').disabled=true;
  try {
    const result=vectorize(trace.pixels,doc.w,doc.h,{mode,palette:trace.palette,thresholds,
      smooth:+$('smooth').value,minimum:+$('minimum').value,gap:+$('gap').value});
    doc.shapes=result.shapes;
    const count=doc.shapes.reduce((n,s)=>n+s.rings.length,0);
    $('stats').textContent=count+' 条轮廓 · 已过滤 '+result.removed+' 个碎片'+(result.trimmed?' · 已调整台地间距':'');
    $('apply').disabled=false;
    draw();
  } catch(e) {$('stats').textContent=e.message;}
}
$('mode').onchange=retrace;
for(const input of all('#tracePanel input')) input.addEventListener('input',input.id==='blend'?draw:retrace);
$('apply').onclick=()=>{
  if(!trace) return;
  remember(trace.before);ref=trace.ref;trace=null;pending=null;
  $('opacity').value=0;refreshRanges();setTool('select');
  $('editPanel').parentElement.scrollTop=0;
  status('已提取轮廓。可叠加底图对照或调整节点。');
};
$('cancelTrace').onclick=()=>{
  doc=trace.before.doc;ref=trace.before.ref;trace=null;pending=null;releaseImages();fit();
};
$('retrace').onclick=()=>startTrace(ref,doc.w,doc.h);
fit();
