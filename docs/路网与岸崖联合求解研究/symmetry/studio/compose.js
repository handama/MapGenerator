'use strict'
const $=id=>document.getElementById(id)
const {N,L,XY,dist,cells,adj,INF}=Studio,Lab=TerrainLab
const sym={0:'左右镜像','-1':'上下镜像','-2':'斜轴 ↘','-3':'斜轴 ↗',2:'中心对称',3:'三方旋转',4:'四方旋转'}
const params={kind:['对称',sym],seats:['每方人数',{1:'一人',2:'两人',3:'三人',4:'四人'}],land:['山势',Lab.names[0]],growth:['山体组合',Lab.names[3]],wet:['水系',Lab.names[1]],hydro:['水陆组合',Lab.names[4]],roads:['公路',Lab.names[2]]}
params.economy=['矿区分布',Lab.names[5]]
let m,d,tab=0,layer=2,closed=[],target=0,from=0,to=1,sequence=0,sheets=[]
function outcome(v){
 const actual=Lab.names[5][v.realized].replace('中路',v.resources.some(r=>r.role==='交锋区富矿')?'交锋区':'中路')
 return v.realized===v.economy?actual:actual+'（未满足的矿区已留空）'
}
function siteName(r){return r.role+(r.team!=null?' · '+(r.team+1)+' 方近':r.owner!=null?' · '+(r.owner+1)+' 号':'')}
function summary(v){
 const {total,outside,middle}=v.budget,n=v.starts.length
 const labels=['人均家矿 '+Math.round(total/n)]
 if(outside>middle)labels.push('外围 '+Math.round((outside-middle)/n))
 if(middle)labels.push('公共 '+Math.round(middle/n))
 if(outside)labels.push('家外合计 '+(outside/total).toFixed(2)+' 倍')
 return labels.join(' · ')
}
const tone=['#a9cf9f','#e5d9aa','#dca577','#b77053']
const key=[['水面','#286c8d'],['平地',tone[0]],['+4',tone[1]],['+8',tone[2]],['+12',tone[3]],['坡口','#fffbd9'],['桥位','#f67534'],['金矿','#ffcc29'],['富矿','#ae205d'],['矿柱','#512f14']]
const textLen=a=>a>=INF?'—':String(a)
function coords(i){return [(i%N+(i/N|0))/2,((i/N|0)-i%N+2*L)/2]}
function point(i){return [i%N+.5,(i/N|0)+.5]}
function title(model){return ['land','wet','roads'].map(k=>params[k][1][model[k]]).join(' · ')}
function subtitle(model){return sym[model.kind]+'　'+model.n+' 方 × '+model.seats+' 人　种子 '+model.seed}
function diagram(c,m,detail=2,active=false){
 const g=c.getContext('2d'),factor=c.width/N,see=k=>!active||$(k).checked
 g.setTransform(factor,0,0,factor,0,0);g.fillStyle='#286c8d';g.fillRect(0,0,N,N)
 g.lineCap='round';g.lineJoin='round'
 function tile(i,col){
  const [x,y]=point(i),v=1.12
  g.fillStyle=col;g.beginPath();g.moveTo(x-v,y);g.lineTo(x,y-v);g.lineTo(x+v,y);g.lineTo(x,y+v);g.fill()
 }
 function line(rows,w,col,dash=[],abstract=false){
  if(!rows.length)return
  g.beginPath();g.strokeStyle=col;g.lineWidth=w;g.setLineDash(dash)
  rows.forEach((i,k)=>{const p=abstract?i.map(a=>(a+1)*L+.5):point(i);if(k)g.lineTo(...p);else g.moveTo(...p)})
  g.stroke();g.setLineDash([])
 }
 function disk(i,r,fill,edge,size=.55){
  g.beginPath();g.arc(...point(i),r,0,Math.PI*2)
  if(fill){g.fillStyle=fill;g.fill()}g.lineWidth=size;g.strokeStyle=edge;g.stroke()
 }
 for(const i of cells)if(m.z[i]>=0)tile(i,tone[m.z[i]])
 for(const i of cells)if(m.z[i]>=0)for(const j of adj[i]){
  if(m.z[i]<=m.z[j])continue
  const [x,y]=point(i),[u,v]=point(j),coast=m.z[j]<0
  g.lineWidth=coast&&m.z[i]===0?.57:1.26
  g.strokeStyle=coast&&m.z[i]===0?'#65a398':'#674437'
  g.beginPath();g.moveTo(x,v);g.lineTo(u,y);g.stroke()
 }
 if(!detail){
  g.fillStyle='#f6f1d799';g.fillRect(0,0,N,N)
  const color={ridge:'#954020',peaks:'#64284a',valley:'#106354',river:'#075a8f',isles:'#744a16'}
  for(const a of m.strokes)line(a.pts,1.25,color[a.layer],[],true)
  if(see('highways'))for(const a of m.lines)line(a,1.05,'#343337',[2.5,1])
 }
 if(detail===2&&see('mine'))for(const f of m.resources)for(const i of f.draw)tile(i,f.kind?'#af215f':'#ffcd27')
 if(detail===2&&see('highways'))for(const a of m.lines){
  line(a,3.1,'#ebdec0');line(a,2.35,'#48585c');line(a,.27,'#f2e5c2',[1.2,1.5])
 }
 if(detail>0)for(let k=0;k<m.links.length;k++){
  const e=m.links[k],off=active&&closed.includes(k),ext=e.a-e.b
  const a=e.water?[e.a,e.b]:[adj[e.a].includes(e.a+ext)?e.a+ext:e.a,adj[e.b].includes(e.b-ext)?e.b-ext:e.b]
  if(off){line(a,1.35,'#84352b',[1.6,1.4]);disk(e.a,2.3,'#a83230','white');continue}
  if(e.water){line(a,3.3,'#803e2c');line(a,2.35,'#fd823b')}
  else{line(a,3.65,'#8e603e');line(a,2.94,e.road&&see('highways')&&detail===2?'#f6c881':'#fff9d9')}
 }
 if(detail===2&&see('mine'))for(const {pillar} of m.resources)if(pillar!=null){
  const [x,y]=point(pillar)
  g.fillStyle='#512f14';g.strokeStyle='#fffbcb';g.lineWidth=.45
  g.fillRect(x-1.55,y-1.55,3.1,3.1);g.strokeRect(x-1.55,y-1.55,3.1,3.1)
  g.fillStyle='#ffe785';g.fillRect(x-.58,y-.58,1.16,1.16)
 }
 if(active&&detail===2){
  if(see('via')){line(d.via,1.62,'#963917');line(d.via,.72,'#fffaec',[2,1.5])}
  if(see('short')){line(d.route,1.5,'#0b6173');line(d.route,.68,'#d9fffe',[2,1.8])}
  if(see('via')&&m.resources[target])disk(m.resources[target].at,5.6,null,'#771744',.9)
 }
 if(active&&see('courts')){
  m.courts.forEach((group,j)=>{
   for(const i of group)tile(i,'#12656361')
   disk(m.starts[j],Math.SQRT2*m.coreRadius,'#eefbe647','#20635a',.52)
  })
 }
 if(see('homes'))m.starts.forEach((i,k)=>{
  const teamColor=['#153c69','#973c26','#006452','#65428e'][Math.floor(k/m.seats)]
  disk(i,4,m.islands?teamColor:active&&(k===from||k===to)?'#0a353e':'#203748','#fffff7',.65)
  g.font='bold 4.7px Arial';g.fillStyle='white';g.textAlign='center';g.textBaseline='middle'
  g.fillText(k+1,i%N+.5,(i/N|0)+.72)
 })
}
function snapshot(){
 const fields=tab===1?{...m.opts,seed:+$('seed').value>>>0,tab}:{seed:m.seed,...m.opts,tab,layer,from,to,target,off:closed.join('.')}
 for(const k of ['via','short','mine','highways','homes','courts'])fields[k]=+$(k).checked
 history.replaceState(null,'','#'+new URLSearchParams(fields))
}
function paint(){
 if(!m)return
 diagram($('map'),m,layer,true)
 ;[...$('layers').children].forEach((b,i)=>b.classList.toggle('on',i===layer))
 $('legend').innerHTML=layer?key.map(([t,c])=>'<span><i style="background:'+c+'"></i>'+t+'</span>').join(''):'棕色　山脊　　深红　高层　　蓝色　水道　　绿色　谷地　　虚线　公路'
 snapshot()
}
function refresh(){
 d=Lab.test(m,from,to,closed,m.resources[target]?.at)
 $('status').textContent=d.ok?'出生点全通':'存在隔断'
 $('status').className='push'+(d.ok?'':' warn')
 const pairs=[['最短路线',textLen(d.length)],['经矿多走',d.extra===INF?'—':'+'+d.extra],['受影响',d.change.length+' 对'],[(from+1)+' 号到目标点',textLen(d.da)],[(to+1)+' 号到目标点',textLen(d.db)],['关闭入口',closed.length]]
 $('metrics').innerHTML=pairs.map(([k,v])=>'<div>'+k+'<b>'+v+'</b></div>').join('')
 const loss=d.change.sort((a,b)=>(b[3]-b[2])-(a[3]-a[2]))[0]
 $('evidence').textContent=loss?'变化最大的是 '+loss[0]+'、'+loss[1]+' 号，原来 '+loss[2]+' 步，'+(loss[3]>=INF?'现在不通。':'现在 '+loss[3]+' 步。'):closed.length?'此次关口未改变玩家间的最短路。':'选取任意两家，比较直达和经过指定矿区的距离。'
 $('warning').textContent=!d.ok?'关闭入口导致陆路隔断。':d.extra>=INF?'当前目标无法从两端抵达。':''
 const {shares,homes,outer,middle}=m.budget
 $('values').innerHTML=homes.map((h,i)=>'<tr>'+[
  i+1,h,Math.round(outer[Math.floor(i/m.seats)]/m.seats),Math.round(middle/homes.length),shares[i].toFixed(2)
 ].map(x=>'<td>'+x+'</td>').join('')+'</tr>').join('')
 $('distribution').textContent=outcome(m)+' · 矿柱 '+m.resources.filter(r=>r.pillar!=null).length+' 根。'+summary(m)+(m.realized?'。各家 '+Math.min(...shares).toFixed(2)+' 至 '+Math.max(...shares).toFixed(2)+' 倍。':'。')
 $('access').textContent='本片矿值 '+m.resources[target].value+'。初始到矿区边缘，按方取最近玩家　'+m.resources[target].steps.map((d,k)=>(k+1)+' 方 '+d+' 步').join('，')
 $('restore').disabled=!closed.length
 $('role').textContent=subtitle(m)+' · '+Lab.names[3][m.growth]+' · '+Lab.names[4][m.hydro]+'。共有 '+m.links.filter(e=>e.water).length+' 处跨水、'+m.links.filter(e=>!e.water).length+' 处坡口、'+m.resources.length+' 片矿区。'
 $('details').textContent='出生标高　'+m.home.map(a=>a.map(i=>m.z[i]*4).join(' / ')).join('　·　')
 const near=m.resources.filter(r=>r.owner!=null)
 $('audit').textContent='每家留地 '+m.baseSize+' 格 · 近矿 '+near[0].draw.length+' 格。初始到矿 '+near.map(r=>Math.min(...r.draw.map(i=>m.routes[r.owner][i]))).join(' / ')+' 步。'
 $('title').textContent=title(m)
 $('roadOff').disabled=!m.links.some(e=>e.road&&e.water)
 $('roadOff').textContent=m.links.some((e,i)=>e.road&&e.water&&!closed.includes(i))?'关闭公路桥':'开放公路桥'
 paint()
}
function message(v=''){$('error').textContent=v;$('error').hidden=!v}
function controls(){
 let o={seed:+$('seed').value>>>0}
 for(let k in params)if($(k).value!=='')o[k]=+$(k).value
 return o
}
function put(o){
 $('seed').value=o.seed
 for(let k in params)$(k).value=o[k]??''
}
function openMap(o,state=null,existing=null){
 try{
  const draft=existing||Lab.generate(o)
  m=draft;put(m.opts);from=state?.from??0;to=state?.to??m.seats
  if(!m.starts[from]&&from>=m.starts.length)from=0
  if(to>=m.starts.length||to===from)to=from?0:m.seats
  closed=state?.off?.filter(k=>m.links[k])||[]
  target=state?.target??Math.max(0,m.resources.findIndex(a=>a.at===m.civic))
  if(!m.resources[target])target=0
  for(const k of ['a','b','goal'])$(k).replaceChildren()
  m.starts.forEach((i,j)=>{for(const k of ['a','b'])$(k).add(new Option(j+1+' 号',j))})
  m.resources.forEach((f,i)=>$('goal').add(new Option(siteName(f)+' · '+coords(f.at).join(', '),i)))
  $('a').value=from;$('b').value=to;$('goal').value=target
  message();setTab(0);refresh()
 }catch(e){message('种子 '+o.seed+' · '+e.message+'。这组条件保留供检查。');console.error(e)}
}
// These captions belong to the review gallery. Re-open each plan from
// the same public generator inputs. No coast, player or bridge coordinates.
const islandAlbum=[
 ['大岛屿','所有玩家同住主岛，外岛可以单独发展。',[
  [11,1,'双峰隘口','两片高地之间只留一段地峡，公路交叉处两侧都是富矿。'],
  [10,2,'两翼金港','主岛留给八家展开。两侧各有一座金矿岛，各接一座桥。'],
  [16,3,'双湾环城','公路围住中央富矿，海湾向内切开，两端另有外岛金矿。']]],
 ['群岛','一家一岛，桥的位置决定先遇见谁。',[
  [1,3,'七岛渡口','四家各有一座桥直达矿岛，两方到富矿边缘分别要走 55 和 54 步。'],
  [14,3,'贯岛干线','公路斜穿狭长的矿岛。另两家各有一座普通桥从侧面上岛。'],
  [5,3,'四方交界','八家环海分布。四座小岛各放一片富矿，每方都靠近其中两片。']]],
 ['组队岛屿','队友同岛，跨海以后才会遇到对手。',[
  [17,3,'双湾对峙','两队隔着弯曲的海峡，中央富矿离双方分别为 67 和 68 步。'],
  [6,3,'三岸会合','三队各占一岸。中央岛的富矿价值 36,000，三方到矿边相差两步。'],
  [5,3,'四角内海','海心保持开阔，富矿沿岸分布。两人一组分别守住两个方向。']]]
]
function albumRow(parent,j){
 const [title,desc]=islandAlbum[j]
 const section=document.createElement('section')
 section.className='island-set'
 section.innerHTML='<header><b>0'+(j+1)+'</b><h2>'+title+'</h2><span>'+desc+'</span></header><div></div><footer>'+
  key.filter(([label])=>label!=='矿柱').map(([label,color])=>'<span><i style="background:'+color+'"></i>'+label+'</span>').join('')+
  '<span class="push">同色编号为队友</span></footer>'
 parent.append(section)
 return section.querySelector('div')
}
function setTab(i){
 tab=i;sequence++
 $('editor').hidden=!!i;$('compare').hidden=!i
 ;['desk','grid','edit','ore','island'].forEach((k,j)=>$(k).classList.toggle('on',j===i))
 for(const id of ['seed','go','new'])$(id).hidden=i===4
 document.querySelector('label[for="seed"]').hidden=i===4
 if(i)gallery(sequence)
 else if(m)put(m.opts)
 if(m)snapshot()
}
async function gallery(token){
 sheets=[]
 const group=$('gallery');group.replaceChildren()
 group.classList.toggle('plans',tab===3)
 group.classList.toggle('showcase',tab===4)
 $('compareHead').innerHTML='<strong>'+(tab===1?'从当前种子连续生成九张 · 点击大图研究':'固定种子 '+m.seed+' · 独立调换山势、水系和路网')+'</strong><button id="nextNine">'+(tab===1?'下一组九张':'换一个种子')+'</button>'
 const fixed=Object.keys(params).filter(k=>m.opts[k]!=null).map(k=>params[k][1][m.opts[k]])
 if(tab===1&&fixed.length){
  $('compareHead').querySelector('strong').textContent='保留 '+fixed.join(' · ')+'，其余随机'
  const reset=document.createElement('button')
  reset.textContent='解除条件'
  reset.onclick=()=>{openMap({seed:+$('seed').value>>>0});setTab(1)}
  $('nextNine').before(reset)
 }
 $('intro').textContent=tab===1?'连续种子，不筛除难例。规划台选定的条件会保留，标为随机的条件会重新组合。':'第一张为当前方案。后续分别交换构图因素，沿用同一组种子分支。'
 if(tab===3){
  $('compareHead').querySelector('strong').textContent='种子 '+m.seed+'　相同地形与出生点 · 四种矿区分布'
  $('intro').textContent='按矿格密度估价，以下均为人均值。紫红为公共富矿，按全图人数均分。黄色为金矿，带深棕矿柱的外围矿按较近一方人数均分。'
 }
 $('nextNine').onclick=()=>{if(tab===1){$('seed').value=(+$('seed').value+9)>>>0;gallery(++sequence);snapshot()}else{const last=tab;openMap({...m.opts,seed:(m.seed+1)>>>0});setTab(last)}}
 if(tab===4){
  $('compareHead').innerHTML='<strong>岛屿设计选集　·　点击任一张进入规划台</strong>'
  $('intro').textContent='选集使用固定种子实时生成。进入规划台后，保留水系并切换到随机图册，可继续比较同类岛屿。'
 }
 let row=group
 const fields=['growth','wet','roads','land','hydro','land','roads','wet']
 const root=+$('seed').value>>>0
 for(let j=0;j<(tab===3?4:9);j++){
  if(token!==sequence)return
  const category=Math.floor(j/3),selected=tab===4?islandAlbum[category][2][j%3]:null
  if(selected&&j%3===0)row=albumRow(group,category)
  const o=selected?{seed:selected[0],economy:selected[1],wet:10+category}:tab===1?{...m.opts,seed:(root+j)>>>0}:tab===3?{...m.opts,economy:j}:{seed:m.seed,...Object.fromEntries(Object.keys(params).map(k=>[k,m[k]]))}
  if(tab===2&&j){
   let k=fields[j-1]
   if(!m.land&&k==='growth')k='land'
   if(!m.wet&&k==='hydro')k='wet'
   const delta=1+fields.slice(0,j-1).filter(x=>x===k||!m.land&&k==='land'&&x==='growth'||!m.wet&&k==='wet'&&x==='hydro').length
   o[k]=(m[k]+delta)%params[k][1].length
  }
  const el=document.createElement('article');row.append(el)
  try{
   const v=Lab.generate(o)
   const name=selected?selected[2]:tab===3?Lab.names[5][j]+(v.realized!==j?' → '+Lab.names[5][v.realized]:''):title(v)
   const sub=selected?subtitle(v)+'　'+v.links.filter(e=>e.water).length+' 座桥':tab===3?summary(v):subtitle(v)+' · '+outcome(v)+(v.realized?' · 家外 '+(v.budget.outside/v.budget.total).toFixed(2)+' 倍':'')
   el.innerHTML='<h3>'+name+'</h3><canvas width="804" height="804" tabindex="0" role="button" aria-label="打开种子 '+v.seed+'"></canvas><p>'+sub+'</p>'
   const c=el.querySelector('canvas')
   if(selected){
    el.prepend(c)
    el.querySelector('p').textContent=selected[3]
    const meta=document.createElement('small');meta.textContent=sub;el.append(meta)
   }
   diagram(c,v);sheets.push({c,name,sub,config:o})
   el.onclick=()=>{layer=2;openMap(o,null,v);window.scrollTo(0,0)}
   c.onkeydown=e=>{if(e.key==='Enter')el.click()}
  }catch(e){el.textContent='种子 '+o.seed+'　'+e.message}
  await new Promise(resolve=>setTimeout(resolve,10))
 }
}
for(const [k,[label,values]]of Object.entries(params)){
 const el=document.createElement('select'),lab=document.createElement('label')
 lab.htmlFor=el.id=k;lab.textContent=label;el.add(new Option('随机',''))
 for(const [v,t] of Object.entries(values))el.add(new Option(t,v))
 $('opts').append(lab,el)
 el.onchange=()=>openMap(controls())
}
$('hold').onclick=()=>{const o={seed:m.seed};for(const k in params)o[k]=m[k];openMap(o)}
$('reset').onclick=()=>openMap({seed:m.seed})
const randomSeed=()=>crypto.getRandomValues(new Uint32Array(1))[0]
$('random').onclick=()=>openMap({seed:randomSeed()})
$('new').onclick=()=>{if(tab===1){$('seed').value=randomSeed();gallery(++sequence);snapshot()}else{const last=tab;openMap({...controls(),seed:randomSeed()});if(last)setTab(last)}}
$('go').onclick=()=>{const prev=tab;openMap(controls());if(prev)setTab(prev)}
$('seed').onkeydown=e=>{if(e.key==='Enter')$('go').click()}
$('desk').onclick=()=>{if(m){put(m.opts);setTab(0);refresh()}}
$('grid').onclick=()=>setTab(1)
$('edit').onclick=()=>setTab(2)
$('ore').onclick=()=>setTab(3)
$('island').onclick=()=>setTab(4)
;[...$('layers').children].forEach((b,i)=>b.onclick=()=>{layer=i;paint()})
for(const k of ['via','short','mine','homes','highways','courts'])$(k).onchange=()=>{layer=2;paint()}
$('a').onchange=()=>{if(+$('a').value===to){to=from;$('b').value=to}from=+$('a').value;$('short').checked=true;refresh()}
$('b').onchange=()=>{if(+$('b').value===from){from=to;$('a').value=from}to=+$('b').value;$('short').checked=true;refresh()}
$('goal').onchange=()=>{target=+$('goal').value;layer=2;$('via').checked=true;refresh()}
$('restore').onclick=()=>{closed=[];refresh()}
$('roadOff').onclick=()=>{
 const keys=m.links.flatMap((e,k)=>e.water&&e.road?[k]:[])
 closed=keys.every(k=>closed.includes(k))?closed.filter(k=>!keys.includes(k)):[...new Set(closed.concat(keys))]
 $('short').checked=true;refresh()
}
function detect(e){
 const box=$('map').getBoundingClientRect(),x=Math.floor(N*(e.clientX-box.left)/box.width),y=Math.floor(N*(e.clientY-box.top)/box.height)
 const i=Math.max(0,Math.min(N*N-1,y*N+x+(x+y)%2))
 let best=5,pick=null
 m.links.forEach(({a,b,cost},k)=>{
  for(let j=0;j<=cost;j++){
   const delta=dist(i,a+(b-a)*j/cost)
   if(delta<best){best=delta;pick={type:'gate',k}}
  }
 })
 m.resources.forEach((f,k)=>{
  const delta=Math.min(f.pillar==null?Infinity:dist(i,f.pillar),...f.draw.map(j=>dist(i,j)))
  if(delta<best){best=delta;pick={type:'site',k}}
 })
 $('map').style.cursor=pick?'pointer':'crosshair'
 $('readout').textContent='('+coords(i).join(', ')+')　'+(m.z[i]<0?'水面':'标高 '+4*m.z[i])+'　'+
  (!pick?'选择一个坡口、桥位或矿区':pick.type==='gate'?(m.links[pick.k].water?'桥位':'坡口')+' · 点击'+(closed.includes(pick.k)?'开放':'关闭'):m.resources[pick.k].role+' · 点击查看经矿路线')
 return pick
}
$('map').onpointermove=detect
$('map').onclick=e=>{
 const p=detect(e);if(!p)return
 if(p.type==='site'){$('goal').value=p.k;$('goal').onchange()}
 else{closed=closed.includes(p.k)?closed.filter(j=>j!==p.k):closed.concat(p.k);layer=2;$('short').checked=true;refresh()}
}
function download(blob,suffix){
 const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download='自由构图-'+$('seed').value+suffix;a.click()
 setTimeout(()=>URL.revokeObjectURL(a.href),2500)
}
$('save').onclick=()=>{
 const items=tab?sheets:[{c:$('map'),name:title(m),sub:subtitle(m)}]
 if(!items.length)return
 const w=tab?804:1206,h=w+134,out=document.createElement('canvas'),cols=tab===3?2:tab?3:1
 out.width=(w+40)*cols;out.height=h*Math.ceil(items.length/cols)
 const g=out.getContext('2d');g.fillStyle='#142f36';g.fillRect(0,0,out.width,out.height)
 items.forEach(({c,name,sub},i)=>{g.save();g.translate(i%cols*(w+40)+20,Math.floor(i/cols)*h)
  g.fillStyle='white';g.font='bold 28px Microsoft YaHei';g.fillText(name,0,42);g.drawImage(c,0,62)
  g.font='23px Microsoft YaHei';g.fillText(sub,0,w+105);g.restore()})
 out.toBlob(b=>download(b,'.png'))
}
$('json').onclick=()=>download(new Blob([JSON.stringify(tab?{href:location.href,plans:sheets.map(v=>v.config)}:{config:m.opts,href:location.href,economy:m.economy,realized:m.realized,budget:m.budget,starts:m.starts,courts:m.courts,coreRadius:m.coreRadius,links:m.links,closed,resources:m.resources,highways:m.lines,heights:[...m.z],waterLevel:[...m.waterLevel],strokes:m.strokes,grid:N,unused:m.unused})]),'.json')
$('link').onclick=async()=>{try{await navigator.clipboard.writeText(location.href);$('link').textContent='已复制';setTimeout(()=>$('link').textContent='复制本机链接',1400)}catch{prompt('本机方案链接',location.href)}}
const query=new URLSearchParams(location.hash.slice(1))
if(query.has('shape')||query.has('locks')){for(const k of [...query.keys()])if(k!=='seed')query.delete(k);query.set('tab',1)}
const o={seed:+(query.get('seed')||1)>>>0}
for(let k in params)if(query.has(k)&&Object.hasOwn(params[k][1],query.get(k)))o[k]=+query.get(k)
for(let k of ['short','via','mine','highways','homes','courts'])if(query.has(k))$(k).checked=!!+query.get(k)
layer=query.has('layer')?+query.get('layer'):2
put(o);openMap(o,{from:+query.get('from'),to:+query.get('to'),target:query.has('target')?+query.get('target'):undefined,off:query.get('off')?.split('.').filter(Boolean).map(Number)})
if(!query.size)setTab(1)
else if(+query.get('tab'))setTab(+query.get('tab'))
