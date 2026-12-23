'use strict'
const $=id=>document.getElementById(id)
const {board:{N,L,cells,adj,graph,walk,INF},coords,at}=Structure48
const params={
 order:['支流',{2:'两支',3:'三支',4:'四支'}],seats:['每方',{1:'一人',2:'两人',3:'三人',4:'四人'}],
 hub:['中心',{braid:'分汊',lake:'湖盆',island:'湖心岛',narrows:'窄口'}],
 source:['上游',{fork:'分流岛',reach:'长河',pools:'串潭'}],
 turn:['走势',{curve:'弧线',straight:'顺直',hook:'回折'}],
 roads:['主桥',{road:'公路',timber:'木桥'}],
 secondary:['外跨',{free:'留空',cut:'断桥',link:'通行'}]
}
const example={seed:48,order:2,seats:3,hub:'braid',turn:'hook',source:'fork',roads:'road',secondary:'cut'}
const palette=['#aed2a5','#e3d9ac','#d6a878','#b97957'],water=['#275779','#327fa5']
const key=[['水面 0',water[0]],['水面 +4',water[1]],['平地',palette[0]],['+4',palette[1]],['+8',palette[2]],['+12',palette[3]],['瀑布','#b2faff'],['坡口','#fff2d6'],['浅水口','#5fe0d8'],['桥','#f87936'],['断桥','#885045'],['金矿','#ffca1b'],['富矿','#ac205e']]
$('legend').innerHTML=key.map(([k,v])=>'<span><i style="background:'+v+'"></i>'+k+'</span>').join('')
const canvas=$('map'),g=canvas.getContext('2d')
let m
const format=d=>d>=INF?'不通':d+' 步'
function render(){
 if(!m)return
 const {plan,Z,starts,links,paths,resources,courts,bridges}=m
 const {W,broken,falls}=plan,point=i=>[i%N+.5,Math.floor(i/N)+.5]
 const f=canvas.width/N
 g.setTransform(f,0,0,f,0,0)
 g.lineCap='round';g.lineJoin='round'
 function stroke(points,color,w,d=[]){
  g.beginPath();g.lineWidth=w;g.strokeStyle=color;g.setLineDash(d)
  for(const q of points)g.lineTo(...q)
  g.stroke();g.setLineDash([])
 }
 function tile(i,color){
  const [x,y]=point(i)
  g.fillStyle=color;g.beginPath();g.moveTo(x-1.23,y);g.lineTo(x,y-1.23);g.lineTo(x+1.23,y);g.lineTo(x,y+1.23);g.closePath();g.fill()
 }
 function dot(i,r,fill,color){
  g.beginPath();g.arc(...point(i),r,0,Math.PI*2)
  if(fill){g.fillStyle=fill;g.fill()}g.lineWidth=.88;g.strokeStyle=color;g.stroke()
 }
 g.fillStyle=palette[2];g.fillRect(0,0,N,N)
 for(const i of cells)if(Z[i]!==2)tile(i,Z[i]<0?water[W[i]]:palette[Z[i]])
 for(const i of cells)if(Z[i]>=0)for(const j of adj[i]){
  if(Z[i]<=Z[j])continue
  const [x,y]=point(i),[a,b]=point(j),shore=W[j]===Z[i]
  stroke([[x,b],[a,y]],shore?'#57958c':'#744a39',shore?.8:1.52)
 }
 for(const [a,b] of falls){
  const [x,y]=point(a),[u,v]=point(b)
  stroke([[x,v],[u,y]],'#b2faff',2.52)
 }
 if($('land').checked)for(const [k,q] of courts.entries()){
  for(const i of q)tile(i,'#14766b55')
  dot(starts[k],Math.sqrt(m.disk*2),null,'#17625b')
 }
 if($('ore').checked)for(const r of resources)for(const i of r.draw)tile(i,r.kind?'#ae205d':'#ffca1c')
 for(const line of paths){
  stroke(line.map(point),'#f2e5c0',5.1);stroke(line.map(point),'#435356',4.1);stroke(line.map(point),'#fcf3d2',.4,[2,2])
 }
 const open=e=>!($('off').checked&&bridges.includes(e)||$('ford').checked&&e.ford||$('other').checked&&e.access)
 for(const e of [...links,...broken]){
  const d=e.b-e.a,pair=e.water?[point(e.a),point(e.b)]:[point(e.a-2*d),point(e.b+2*d)]
  if(e.broken||!open(e)){
   for(const [a,b] of [pair,pair.slice().reverse()]){
    stroke([a,a.map((v,j)=>v+.29*(b[j]-v))],'#7b3b35',4.3)
    stroke([a,a.map((v,j)=>v+.27*(b[j]-v))],'#efa678',2.3)
   }
  }else{
   stroke(pair,e.ford?'#15777c':'#794934',e.ford?3.75:5.1)
   stroke(pair,e.ford?'#5fe0d8':e.water?e.timber?'#d9954d':'#ff7537':'#fff7de',e.ford?2.55:3.9)
  }
 }
 if($('show').checked)for(const a of plan.arms){
  for(const [p,q] of [[a.trunk[3],a.trunk[2]],...a.runs.map(v=>[v[9],v[5]])]){
   const dx=q[0]-p[0],dy=q[1]-p[1],len=Math.hypot(dx-dy,dx+dy)
   const x=(dx-dy)/len,y=(dx+dy)/len
   const c=point(at(...p.map(Math.round))),t=(l,w)=>[c[0]+l*x-w*y,c[1]+l*y+w*x]
   for(const [color,w] of [['#206380',2.6],['#e7ffff',1.2]]){
    stroke([t(-3,0),t(5,0)],color,w)
    stroke([t(2,2.5),t(5,0),t(2,-2.5)],color,w)
   }
  }
 }
 const a=+$('from').value,b=+$('to').value,goal=starts[b]
 const network=graph(Z,links.filter(open))
 const path=walk(network,starts[a],true)
 const changed=starts.map((p,i)=>i===a?path.d:walk(network,p)),flips=[]
 let pairs=0
 starts.forEach((p,i)=>{
  const rivals=starts.filter((q,j)=>Math.floor(i/m.cfg.seats)!==Math.floor(j/m.cfg.seats))
  const near=d=>rivals.reduce((a,b)=>d[a]<=d[b]?a:b)
  const before=near(m.routes[i]),after=near(changed[i])
  if(m.routes[i][before]<m.routes[i][after]&&changed[i][before]>changed[i][after])
   flips.push((i+1)+' 号最近对手　'+(starts.indexOf(before)+1)+' → '+(starts.indexOf(after)+1))
  for(let j=0;j<i;j++)pairs+=changed[i][starts[j]]!==m.routes[i][starts[j]]
 })
 $('delta').textContent=$('off').checked||$('other').checked||$('ford').checked?
  pairs+' / '+starts.length*(starts.length-1)/2+' 对路程改变\n'+flips.join('\n'):
  '若关闭主桥，'+m.changed.length+' 对路程改变，'+m.flips.length+' 家最近对手更替。'
 if($('trace').checked){
  const pts=path.to(goal).map(point)
  stroke(pts,'#16394b',3.2);stroke(pts,'#ffffff',1.5,[3,1.42])
 }
 starts.forEach((i,k)=>{
  dot(i,6.4,'#183447','#fffef7')
  g.font='bold 8px Arial';g.fillStyle='white';g.textAlign='center';g.textBaseline='middle'
  const [x,y]=point(i);g.fillText(k+1,x,y+.4)
 })
 $('length').textContent=format(path.d[goal])+'　原 '+format(m.routes[a][goal])
}
function selectState(obj){
 $('seed').value=obj.seed??1
 for(const k of Object.keys(params))$(k).value=obj[k]??''
 run()
}
function run(){
 const seed=+$('seed').value>>>0,opt={}
 for(const k of Object.keys(params))if($(k).value)opt[k]=['order','seats'].includes(k)?+$(k).value:$(k).value
 $('err').textContent=''
 history.replaceState(null,'','#'+new URLSearchParams({seed,...opt}))
 for(const k of ['off','ford','other','trace'])$(k).checked=false
 try{
  if(opt.order&&opt.order*opt.seats>8)throw Error('人数超过 8，请调整每方人数。')
  m=Hydro49.generate(seed,opt)
 }catch(e){
  $('err').textContent='种子 '+seed+' · '+e.message;m=null
  g.resetTransform();g.clearRect(0,0,canvas.width,canvas.height)
  for(const k of ['info','length','delta','system','from','to'])$(k).textContent=''
  return
 }
 const {cfg,starts,links,plan,bridges,changed,flips}=m
 $('from').innerHTML=$('to').innerHTML=starts.map((_,j)=>'<option value="'+j+'">'+(j+1)+' 号</option>').join('')
 const pair=flips[0]||changed[0]||[1,2]
 $('from').value=pair[0]-1;$('to').value=pair[1]-1
 const sum=keys=>keys.map(k=>params[k][1][cfg[k]]).join(' · ')
 $('info').textContent=sum(['turn','source','hub'])+'\n'+cfg.order+' 方 × '+cfg.seats+' 人 · 每家 '+cfg.area+' 格\n每家近矿 '+m.resources[0].value.toLocaleString()
 $('other').disabled=!links.some(e=>e.access)
 $('system').textContent=plan.arms.length+' 股上游  +4 → 0\n'+bridges.length+' 座主桥 · '+plan.broken.length+' 座预断桥\n'+plan.shallow.filter(e=>e.w===0).length+' 个中央浅水口 · '+plan.shallow.filter(e=>e.w===1).length+' 个上游浅水口\n'+links.filter(e=>e.access).length+' 座联络桥 · '+links.filter(e=>!e.water).length+' 个坡口'
 $('ford').disabled=!plan.shallow.length;$('off').disabled=!bridges.length
 render()
}
for(const [k,[label,group]] of Object.entries(params)){
 const el=document.createElement('label');el.textContent=label
 const select=document.createElement('select');select.id=k;select.add(new Option('随机',''))
 for(const [value,name] of Object.entries(group))select.add(new Option(name,value))
 el.append(select);$('options').append(el)
}
$('apply').onclick=run;$('seed').onkeydown=e=>{if(e.key==='Enter')run()}
$('next').onclick=()=>selectState({seed:crypto.getRandomValues(new Uint32Array(1))[0]})
$('example').onclick=()=>selectState(example)
$('save').onclick=()=>{if(m){const a=document.createElement('a');a.href=canvas.toDataURL();a.download='汇水-'+m.seed+'.png';a.click()}}
for(const k of ['land','ore','show','trace','from','to','ford','off','other'])$(k).onchange=render
for(const [seed,title] of [[4,'四向串潭'],[9,'三股弧流'],[11,'四向长河'],[12,'湖心岛'],[16,'两组桥'],[17,'回折入湖'],[21,'木桥与分汊'],[23,'回折与断续浅滩']]){
 const button=document.createElement('button')
 button.innerHTML='<img alt="" width="100%" style="display:block;margin:6px auto" src="hydro49-'+seed+'.png">'+title+' · '+seed
 button.onclick=()=>{selectState({seed});window.scrollTo(0,0)}
 $('samples').append(button)
}
canvas.onmousemove=e=>{
 if(!m)return
 const b=canvas.getBoundingClientRect(),x=(e.clientX-b.left)*N/b.width-L,y=(e.clientY-b.top)*N/b.height-L
 const i=at(Math.round((y+x)/2),Math.round((y-x)/2))
 if(i<0)return
 const h=m.Z[i]
 $('pos').textContent='('+coords(i).map(t=>t+L+1).join(', ')+')　'+(h<0?'水位 '+4*m.plan.W[i]:'标高 '+4*h)
}
selectState(location.hash?Object.fromEntries(new URLSearchParams(location.hash.slice(1))):example)
