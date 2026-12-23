'use strict'
const $=s=>document.getElementById(s)
const {L,N,INF,XY,cells,adj,dist}=Studio
const modes=['沿途经过','开捷径','留支路']
const notes=['把公共地带串进路线，同时尽量保留一条长度相近的外路。','优先缩短穿越距离，兼顾两家到公共宝石的距离。','把宝石留在主通路侧面，经过它要多走一段。']
const palette=['#aacc9e','#e0d4a4','#dfa36b','#ba7651'],sea='#286a8a',gold='#ffcd33',gems='#ae255f',dark='#183340'
const num=v=>v>=INF?'—':v
const lengthOf=(m,q)=>q.map(h=>m.homes[h].length).reduce((x,y)=>x+y,0)
const seat=(m,k)=>1+(m.opt.member||0)+k*m.opt.players
const letters='ABCD'
const fieldNames=['河流与分汊','山脊与高台','河谷与两岸','海岸与岬角']
const styleNames=['延伸','分枝','围合']
const options=['kind','land','shape','players','member','flank']
let moving=false,gemSite=-1
let m,d,opt,layer=2,mode=0,team=0,third=1,locks=[],closed=[],editing=false,tab=0,currentNear,preview=[],noteTimer
const examples=[
 [42,2,0,0,2,1,0],[27,-2,1,1,2,0,2],[105,3,2,2,2,1,1],
 [15,-1,3,1,3,1,0],[97,4,0,1,2,0,0],[8,0,2,0,2,0,1],
 [31,2,1,2,3,0,0],[71,-3,0,2,1,1,2],[19,3,3,0,2,0,0]]
function buttons(id,active){
 [...$(id).querySelectorAll('button')].forEach((el,k)=>el.classList.toggle('on',active===k))
}
function point(i){return [i%N+.5,Math.floor(i/N)+.5]}
function coords(i){const [x,y]=point(i);return Math.round((x+y-1)/2)+', '+Math.round((y-x+N-1)/2)}
function symbol(g,i,color,r,stroke,width){
 const [x,y]=point(i)
 g.beginPath();g.arc(x,y,r,0,2*Math.PI)
 if(color){g.fillStyle=color;g.fill()}
 if(stroke){g.lineWidth=width;g.strokeStyle=stroke;g.stroke()}
}
function paint(canvas,m,d,view=2,live=false){
 const g=canvas.getContext('2d'),s=canvas.width/N
 g.setTransform(s,0,0,s,0,0)
 g.fillStyle=sea;g.fillRect(0,0,N,N)
 const part=['#d2dba5','#92cbaf','#b9bdde','#e6b88d']
 function tile(i,color){
  const [x,y]=point(i),r=1.13
  g.beginPath();g.moveTo(x-r,y);g.lineTo(x,y-r);g.lineTo(x+r,y);g.lineTo(x,y+r);g.fillStyle=color;g.fill()
 }
 function path(a,col,w,dash=[]){
  if(!a.length)return
  g.beginPath();g.moveTo(...point(a[0]))
  for(let i=1;i<a.length;i++)g.lineTo(...point(a[i]))
  g.lineCap='round';g.lineJoin='round';g.strokeStyle=col;g.lineWidth=w;g.setLineDash(dash);g.stroke();g.setLineDash([])
 }
 for(const i of cells)if(m.z[i]>=0){
  const color=view?palette[m.z[i]]:m.mid[i]?'#ffefc1':part[m.side[i]]
  tile(i,color)
 }
 for(const i of cells)if(m.z[i]>=0)for(const j of adj[i]){
  const coast=m.z[j]<0
  if(!coast&&!(view?m.z[i]>m.z[j]:m.mid[i]>m.mid[j]))continue
  const [x,y]=point(i),[u,v]=point(j)
  g.lineWidth=coast?.62:1.35;g.strokeStyle=coast?'#71a499':'#704538'
  g.beginPath();g.moveTo(x,v);g.lineTo(u,y);g.stroke()
 }
 if(view===2&&(!live||$('mine').checked))for(const a of m.ore){
  for(const i of a.cells)tile(i,a.type?gems:gold)
 }
 function gate(e,marked){
  const {a,b,water}=e
  if(water){
   path([a,b],marked?'#8d4025':'#42565b',3.45)
   path([a,b],marked?'#fc7436':'#95a6a0',2.35)
  }else{
   const x=a-b
   path([a+x,b-x],'#946540',4.6)
   path([a+x,b-x],marked?'#ff823c':'#fff8df',3.45)
  }
 }
 if(view)for(const e of m.fixed)gate(e,false)
 if(view)for(const e of d.gates)gate(e,true)
 if(view===2){
  const line=(route,color,shade,dash=[])=>{path(route,shade,1.4);path(route,color,.78,dash)}
  if(!live||$('bypass').checked)line(d.around,'#e5ffff','#146775',[2,1.6])
  if(!live||$('line').checked)line(d.via,'#ffefd2','#863718',[2,1.4])
  if(live&&$('best').checked)line(d.real,'#f8f6ff','#5d438a')
  symbol(g,m.gem,null,4.55,'#fffdef',.62)
  symbol(g,m.gem,null,5.3,'#8c214f',.36)
  if(live&&($('candidate').checked||editing)){
   for(let k=0;k<m.n;k++)for(const e of m.optLists[k]){
    symbol(g,e.b,'#f8f6d6',1.12,'#163942',.45)
   }
   if(currentNear){
    gate(currentNear.e,true);symbol(g,currentNear.e.b,'#fff9de',1.9,'#133941',.5)
   }
  }
  for(let j=0;j<m.n;j++){
   const e=d.selected[j],off=!d.gates.includes(e)
   if(off)path([e.a,e.b],'#923735',1.6,[1,2])
   if(live&&(editing||locks[j]!=null||off)){
    symbol(g,e.a,off?'#ac4226':'#14343b',2.9,'white',.44)
    g.fillStyle='white';g.textAlign='center';g.textBaseline='middle';g.font='bold 3.3px Arial'
    g.fillText(off?'×':letters[j],...point(e.a))
   }
  }
 }
 if(view===0)for(const a of m.sites)for(const i of a)symbol(g,i,'#fffae54d',7.8,'#34474388',.65)
 m.homes.forEach((homes,k)=>homes.forEach((i,j)=>{
  const hot=j===(m.opt.member||0)&&(k===d.k||k===d.h)
  symbol(g,i,hot?'#112e3c':'#344d55',4.05,hot?'#fffaee':'#edf3ec',hot?.8:.48)
  g.font='bold 4.8px Arial';g.textAlign='center';g.textBaseline='middle';g.fillStyle='white'
  const [x,y]=point(i);g.fillText(1+k*m.opt.players+j,x,y+.2)
 }))
}
function caption(m){return fieldNames[m.land]+' · '+styleNames[m.shape]+'　'+m.n+' 方 × '+m.opt.players+' 人'}
function legend(){
 const q=layer?[['低地',palette[0]],['+4',palette[1]],['+8',palette[2]],['+12',palette[3]],['水面',sea],['崖线','#825742'],['坡口','#fff8df'],['外桥','#95a6a0'],['公共区入口','#fc7436']]:
  [['公共地带','#ffefc1'],['第一方','#d2dba5'],['第二方','#92cbaf'],['水面',sea]]
 if(layer===2&&$('mine').checked)q.push(['普通矿',gold],['宝石',gems])
 $('legend').innerHTML=q.map(([s,col])=>'<span><i style="background:'+col+'"></i>'+s+'</span>').join('')
}
function mapOnly(){if(m&&d)paint($('map'),m,d,layer,true)}
function err(message=''){$('error').textContent=message;$('error').hidden=!message}
function syncHash(){
 if(!m||!d)return
 const state={...opt,mode,team,layer,tab,locks:locks.map(i=>i??'-').join('.'),off:closed.join('.')}
 const url='#'+new URLSearchParams(state)
 history.replaceState(null,'',url)
}
function refresh(){
 buttons('layers',layer);buttons('mode',mode);buttons('third',third)
 $('title').textContent=caption(m)
 $('role').textContent=opt.players===1?'单人占据主场地。':opt.players===2?'第三块场地用作矿区，切到三人可改为出生点。':'第三块场地已换成出生点，前两家位置保留。'
 $('third').querySelectorAll('button').forEach(b=>b.disabled=opt.players===1)
 $('desc').textContent=notes[mode]
 $('pick').textContent=editing?'完成选点':'手选入口'
 $('pick').classList.toggle('on',editing)
 $('help').textContent=editing?'点白色候选点即可固定。每方可选一处，也可以在下方解除。':'关闭一处入口，检查公共区和外路能否相互替代。'
 $('move').classList.toggle('on',moving)
 if(moving)$('help').textContent='点击公共地带内部，重新选定宝石位置。'
 const change=d.impact[0]
 $('impact').textContent=closed.length?(d.impact.length+' 对出生点受影响。'+(change?'最大变化为 '+change.from+' ↔ '+change.to+'，'+change.before+' → '+num(change.after)+' 步。':'')+(d.lost?d.lost+' 家无法到达宝石。':'')):d.rows+' 组候选入口'
 $('gateList').replaceChildren()
 for(let j=0;j<m.n;j++){
  const e=d.selected[j],off=closed.includes(j),el=document.createElement('div')
  el.innerHTML='<span>'+letters[j]+' · '+(e.water?'桥位':'坡口')+'　('+coords(e.b)+')</span>'
  if(locks[j]!=null){
   const b=document.createElement('button');b.textContent='解除固定'
   b.onclick=()=>{locks[j]=null;recalc()};el.append(b)
  }
  const b=document.createElement('button')
  b.textContent=off?'重新开放':'临时关闭';b.className=off?'shut':''
  b.onclick=()=>{closed=off?closed.filter(t=>t!==j):[...closed,j];layer=2;recalc()}
  el.append(b);$('gateList').append(el)
 }
 const r=d.r,idx=m.refs[d.h],metric=[['穿公共区',d.connected?r.cross:'—'],['外路',num(r.around)],['最短路',num(d.lengths[seat(m,d.h)-1])],
  [seat(m,d.k)+' 号到矿',num(d.reach[m.refs[d.k]])],[seat(m,d.h)+' 号到矿',num(d.reach[idx])],['经矿绕行',d.connected?'+'+r.extra:'—']]
 $('metrics').innerHTML=metric.map(([k,v])=>'<div>'+k+'<b>'+v+'</b></div>').join('')
 $('status').textContent=d.allOK?'出生点全通':'存在隔断'
 $('status').className=d.allOK?'':'warn'
 $('evidence').textContent=(!d.connected?'指定入口已关闭。':r.around===INF?'这两家之间没有独立外路。':
  r.cross===r.around?'穿公共区与外路等长。':'穿公共区比外路'+(r.cross>r.around?'长 ':'短 ')+Math.abs(r.cross-r.around)+' 步。')+
  (d.connected?(r.extra?'去宝石核心还要多走 '+r.extra+' 步。':'有一条穿越路线经过宝石核心。'):'')+
  (d.reach[m.refs[d.k]]===INF?'公共宝石不可达。':'')
 legend();mapOnly();syncHash()
}
function recalc(){
 try{d=Studio.decide(m,mode,team,locks,closed);err();refresh();return true}
 catch(e){err(e.message);return false}
}
function controls(){
 const kind=+$('kind').value
 $('players').options[2].disabled=kind>2
 if(kind>2&&$('players').value==='3')$('players').value='2'
 const players=+$('players').value
 if($('member').selectedIndex>=players)$('member').selectedIndex=0
 ;[...$('member').options].forEach((o,k)=>o.disabled=k>=players)
 return {seed:Number($('seed').value)>>>0,kind,shape:$('shape').selectedIndex,land:$('land').selectedIndex,players,third,flank:$('flank').selectedIndex,member:$('member').selectedIndex,gem:gemSite}
}
function mount(o){
 $('seed').value=o.seed;$('kind').value=o.kind;$('shape').selectedIndex=o.shape
 $('land').selectedIndex=o.land;$('players').value=o.players;third=o.third
 $('flank').selectedIndex=o.flank||0;$('member').selectedIndex=o.member||0;gemSite=o.gem??-1
}
function build(preserve=false){
 const next=controls()
 try{
  const draft=Studio.prepare(next)
  const k=preserve&&team<draft.n?team:0
  const solution=Studio.decide(draft,mode,k,preserve?locks:[],preserve?closed:[])
  opt=next;m=draft;d=solution;team=k;currentNear=null
 if(!preserve){locks=[];closed=[];editing=false;moving=false}
  $('seed').value=opt.seed
  $('team').replaceChildren()
  for(let j=0;j<(m.n===2?1:m.n);j++){
   $('team').add(new Option(seat(m,j)+' 号 ↔ '+seat(m,(j+1)%m.n)+' 号',j))
  }
  $('team').value=team
  err();show(0);refresh();return true
 }catch(e){
  err('种子 '+next.seed+' · '+e.message+(m?'。保留上一个可查看的草图。':''))
  if(opt)mount(opt)
  return false
 }
}

function show(index){
 if(!m)return
 tab=index;buttons('nav',tab)
 $('editor').hidden=!!tab;$('compare').hidden=!tab
 if(tab)gallery()
 syncHash()
}
function gallery(){
 preview=[];$('gallery').replaceChildren()
 const title=tab===1?'固定地形 · 种子 '+opt.seed+' · '+caption(m):'不同分隔与场地的组合 · 点击任一草图进入规划台'
 $('compareHead').innerHTML='<strong>'+title+'</strong>'
 $('intro').textContent=tab===1?'三张均开放所有入口、解除手选锁定。橙褐色为穿公共区的路线，蓝绿色为外路。经矿绕行相对穿越路线计算，目标为宝石核心点。':'这些是固定参数运行的示例。每张草图都可换种子、改变人数、固定入口。没有读取比赛地图作为底图。'
 for(const item of tab===1?[0,1,2]:examples){
  const art=document.createElement('article')
  $('gallery').append(art)
  try{
   const [seed,kind,land,shape,players,third,goal]=tab===1?[,,,,,,item]:item
   const current=tab===1?m:Studio.prepare({seed,kind,land,shape,players,third})
   const result=Studio.decide(current,goal,tab===1?team:0)
   const r=result.r
   const name=tab===1?modes[goal]:caption(current)
   const line='穿越 '+r.cross+'　外路 '+num(r.around)+'　经矿 +'+r.extra
   const sub=tab===1?'经指定入口到矿 '+r.da+' / '+r.db+' 步':('种子 '+seed+'　'+modes[goal])
   art.innerHTML='<h3>'+name+'</h3><canvas width="804" height="804" tabindex="0" role="button" aria-label="打开'+name+'"></canvas><p>'+sub+'</p><b>'+line+'</b>'
   art.classList.toggle('focus',tab===1&&mode===goal)
   const c=art.querySelector('canvas')
   paint(c,current,result);preview.push({c,name,line,sub})
   c.onclick=()=>{
    mode=goal;layer=2
    if(tab===1){locks=[];closed=[];editing=false;show(0);recalc()}
    else{mount(current.opt);build()}
    window.scrollTo(0,0)
   }
   c.onkeydown=e=>{if(e.key==='Enter')c.click()}
  }catch(e){art.textContent='该组合未成立 · '+e.message}
 }
}
function bind(id,cb){[...$(id).querySelectorAll('button')].forEach((b,i)=>b.onclick=()=>cb(i))}
bind('nav',show);bind('mode',i=>{mode=i;layer=2;recalc()})
bind('layers',i=>{layer=i;editing=false;refresh()})
bind('third',i=>{third=i;build()})
for(const k of options)$(k).onchange=()=>{if(!['players','member'].includes(k))gemSite=-1;build()}
for(const k of ['mine','line','bypass','candidate','best'])$(k).onchange=()=>{layer=2;refresh()}
$('team').onchange=()=>{team=+$('team').value;recalc()}
$('go').onclick=()=>{gemSite=-1;build()}
$('seed').onkeydown=e=>{if(e.key==='Enter')build()}
$('new').onclick=()=>{gemSite=-1;$('seed').value=crypto.getRandomValues(new Uint32Array(1))[0];build()}
$('clear').onclick=()=>{editing=moving=false;currentNear=null;locks=[];closed=[];gemSite=-1;build()}
$('pick').onclick=()=>{moving=false;editing=!editing;layer=2;currentNear=null;refresh()}
$('move').onclick=()=>{moving=!moving;editing=false;layer=2;currentNear=null;$('mine').checked=true;refresh()}
function hover(ev){
 const box=$('map').getBoundingClientRect(),x=ev.clientX-box.left,y=ev.clientY-box.top
 const u=Math.max(0,Math.min(N-1,Math.floor(x/box.width*N))),v=Math.max(0,Math.min(N-1,Math.floor(y/box.height*N)))
 const i=v*N+u+((u+v)%2?(u===N-1?-1:1):0)
 let last=currentNear;currentNear=null
 if(editing||$('candidate').checked){
  let delta=6
  m.optLists.forEach((list,k)=>list.forEach((e,j)=>{
   const r=dist(i,e.b)
   if(r<delta){delta=r;currentNear={e,k,j}}
  }))
 }
 if(last?.e!==currentNear?.e)mapOnly()
 const tag=currentNear?letters[currentNear.k]+' · 点击固定 ('+coords(currentNear.e.b)+')':
  (m.z[i]<0?'水面':(m.mid[i]?'公共区':letters[m.side[i]]+' 侧')+' · 标高 '+m.z[i]*4)+'　('+coords(i)+')'
 const tip=$('tip');tip.textContent=tag;tip.hidden=false
 tip.style.left=Math.max(0,Math.min(x+11,box.width-tip.offsetWidth))+'px'
 tip.style.top=(y<44?y+18:y-40)+'px'
 return i
}
$('map').onpointermove=hover
$('map').onpointerleave=()=>{$('tip').hidden=true;currentNear=null;mapOnly()}
$('map').onclick=e=>{
 if(moving){
  const i=hover(e)
  if(!m.mid[i]||m.clear[i]<2){err('请在公共区内部选择有空间的位置。');return}
  moving=false;gemSite=i;build(true);return
 }
 if(!editing&&!$('candidate').checked){editing=true;layer=2;refresh();return}
 hover(e);if(!currentNear)return
 const {k,j}=currentNear,old=locks[k],before=closed
 locks[k]=j;closed=closed.filter(o=>o!==k)
 if(!recalc()){locks[k]=old;closed=before}
}
function download(url,suffix){
 const a=document.createElement('a');a.href=url;a.download='场地研究-'+opt.seed+'-'+['规划台','同图对照','图册'][tab]+suffix
 a.click();setTimeout(()=>URL.revokeObjectURL(url),5000)
}
$('json').onclick=()=>{
 const state={version:1,params:opt,mode,team,locks,closed,link:location.href,sites:m.sites,homes:m.homes,gem:m.gem,
  fixed:m.fixed,entrances:d.selected,cellIndex:'i = y * '+N+' + x, x+y even; screen diagram, not game cells',rows:N,
  heights:Array.from(m.z),shared:Array.from(m.mid),fields:m.ore,stats:d.r}
 download(URL.createObjectURL(new Blob([JSON.stringify(state)],{type:'application/json'})),'.json')
}
$('save').onclick=()=>{
 const c=document.createElement('canvas'),g=c.getContext('2d')
 const data=tab?preview:[{c:$('map'),name:$('title').textContent+' · 种子 '+opt.seed+' · '+modes[mode],sub:$('status').textContent,line:$('evidence').textContent}]
 const w=tab?804:1206,x=w+44,y=w+152
 c.width=x*(tab?3:1);c.height=y*Math.ceil(data.length/(tab?3:1))
 g.fillStyle='#142c35';g.fillRect(0,0,c.width,c.height)
 data.forEach((a,i)=>{
  g.save();g.translate(i%3*x+22,Math.floor(i/3)*y)
  g.fillStyle='#fcf8e8';g.font='bold 28px Microsoft YaHei';g.fillText(a.name,0,44)
  g.drawImage(a.c,0,66,w,w)
  g.fillStyle='#d7e4dc';g.font='23px Microsoft YaHei';g.fillText(a.sub+'　'+a.line,0,w+113,w)
  g.restore()
 })
 c.toBlob(b=>download(URL.createObjectURL(b),'.png'))
}
$('copy').onclick=async()=>{
 try{await navigator.clipboard.writeText(location.href);$('copy').textContent='已复制';clearTimeout(noteTimer);noteTimer=setTimeout(()=>$('copy').textContent='复制方案链接',1600)}
 catch{prompt('复制本机链接',location.href)}
}
function load(){
 const q=new URLSearchParams(location.hash.slice(1))
 const get=(k,x)=>q.has(k)&&Number.isFinite(+q.get(k))?+q.get(k):x
 const restore=(k)=>q.get(k)?q.get(k).split('.').map(n=>n==='-'?null:+n):[]
 const value=(k,x,allowed)=>allowed.includes(get(k,x))?get(k,x):x
 mode=value('mode',0,[0,1,2]);team=get('team',0);layer=value('layer',2,[0,1,2]);closed=restore('off');locks=restore('locks')
 mount({seed:get('seed',42),kind:value('kind',2,[0,-1,-2,-3,2,3,4]),land:value('land',0,[0,1,2,3]),shape:value('shape',0,[0,1,2]),
  players:value('players',2,[1,2,3]),third:value('third',1,[0,1]),member:value('member',0,[0,1,2]),flank:value('flank',0,[0,1,2,3]),gem:get('gem',-1)})
 if(build(true))show(value('tab',0,[0,1,2]))
}
load()
