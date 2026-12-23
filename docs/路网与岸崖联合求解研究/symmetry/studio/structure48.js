// Geometric planning study, in native X/Y steps. No terrain tiles are selected here.
const Structure48=(()=>{
'use strict'
const lib=typeof Studio==='undefined'?require('./engine.js'):Studio
const lab=typeof TerrainLab==='undefined'?require('./terrain.js'):TerrainLab
const board=lib.forRadius(200),{N,L,SIZE,cells,adj,XY,geometry,randomStream,harmonics,field,band,graph,walk,INF,clearance,flood,choose}=board
const {appraise,prices}=lab.forBoard(board)
const {min,max,abs,cos,sin,round,hypot,PI}=Math,turn=2*PI
const modes=[
 {label:'邻家共享矿岛',order:4,seats:2,network:'cycle',sea:true,tiers:2},
 {label:'错位水道与捷径',order:2,seats:3,network:'parallel',channels:true},
 {label:'双环与内台',order:2,seats:3,network:'parallel',sea:true,loops:2},
 {label:'高低交错的湖岸',order:4,seats:2,network:'cycle',lake:true,tiers:2}
]
const at=(x,y)=>abs(x)+abs(y)>L?-1:(L+x+y)*N+L+x-y
const coords=i=>[(i%N+Math.floor(i/N))/2-L,(Math.floor(i/N)-i%N)/2]
const point=(a,r)=>[cos(a)*r,sin(a)*r]
const toScreen=([x,y])=>[(x-y)/L,(x+y)/L]
const spin=([x,y],angle)=>[x*cos(angle)-y*sin(angle),y*cos(angle)+x*sin(angle)]
const seq=n=>Array.from({length:n},(_,k)=>k)
const sq=(i,j)=>((i%N-j%N)**2+(Math.floor(i/N)-Math.floor(j/N))**2)/2
const axes=[N+1,N-1],side=d=>abs(d)===N+1?N-1:N+1
function make(mode,seed,options={}){
 const cfg={...modes[mode],area:800,...options}
 const {area,order,seats}=cfg,total=order*seats
 const geo=geometry(order),r=randomStream(seed,'relations')
 const reach=Math.ceil(Math.sqrt(area/PI)),disk=Math.floor(area/(2*PI))
 const rough=harmonics(randomStream(seed,'coast'),geo,8,15,true)
 const local=harmonics(randomStream(seed,'detail'),geo,16,14,false)
 const Z=new Int8Array(SIZE).fill(-1),road=new Uint8Array(SIZE),blocked=road.slice()
 const homes=[],claims=[],strokes=[],lines=[],links=[],courts=[],starts=[],resources=[]
 const claim=(p,kind=1,role='公共富矿')=>claims.push({p,kind,role})
 const addLine=p=>{lines.push(p);return p}
 const step=turn/order
 // Alternating seats and interstitial sites. A solid rim and an open sea
 // use the same angular ordering and different ways of joining neighbours.
 const plan=cfg.compose?.({board,seed,cfg,Z,links,blocked,homes,lines,claims,claim,rough,local,reach,coords,at,spin,side})
 if(!plan&&cfg.network==='cycle'){
  const delta=turn/total,phase=(r()-.5)*delta*.23
  const outer=L*(.573+.016*r()),inner=outer*(.664+.04*r())
  const slots=seq(total).map(j=>phase+j*delta)
  if(cfg.sea){
   const ring=(distance,shift)=>slots.map(a=>point(a+shift*delta,distance))
   const rim=ring(outer,.5),joints=ring(inner,0)
   const land=field(),stroke=(pts,w)=>{
    band(land,pts.map(toScreen),w*Math.SQRT2/L)
    if(pts.length>1)strokes.push(pts)
   }
   function weave(a,b,width){
    for(let j=0;j<a.length;j++)for(const k of [j,(j+1)%a.length])stroke([a[j],b[k]],width)
   }
   const neck=3.6+r()*1.4
   for(const [j,p] of rim.entries()){
    homes.push(p)
    stroke([p,point(slots[j]+.5*delta,outer+reach*.44)],reach*1.47)
   }
   for(const p of joints){stroke([p],reach*.82);claim(p,1,'邻接富矿')}
   weave(rim,joints,neck)
   let last=joints
   for(let t=1;t<cfg.tiers;t++){
    const next=ring(inner*(1-t/cfg.tiers),t%2*.5)
    if(t%2)weave(next,last,neck*.84)
    else weave(last,next,neck*.84)
    for(const p of next)stroke([p],reach*.58)
    last=next
   }
   for(const p of last)stroke([p,[0,0]],neck*.87)
   stroke([[0,0]],reach*1.17);claim([0,0])
   // Preserve the inner half of each connector even at a local noise minimum.
   for(const i of cells)if(land[i]*L/Math.SQRT2+max(-neck*.42,1.22*rough[i]+.9*local[i])>0)Z[i]=1
  }else{
   const lake=reach*(1.58+r()*.32),cuts=field(),tips=field(),backs=field(),foothills=field()
   const sweep=(r()-.5)*reach
   for(const [j,a] of slots.entries()){
    const low=j%2===0
    homes.push(point(a,low?outer*.84:outer))
    const ray=(u,v)=>spin([u,v],a)
    if(low){
     band(cuts,[ray(lake,0),ray(inner*.83,sweep),ray(outer*.91,0),ray(outer*1.21,-sweep)].map(toScreen),
      [.069,.175,.235,.147])
     // An outer cap needs a corresponding shelf beyond every valley.
     // Extend it through the physical rim so no crescent gets trapped behind it.
     const depth=min(...slots.filter((_,i)=>i%2===0).map(t=>L/(abs(cos(t))+abs(sin(t)))))
     if(depth>outer*1.21+2*reach)
      band(backs,[ray(outer*1.39,-reach*1.12),ray(outer*1.43,reach*.2),ray(L+reach,0)].map(toScreen),[.114,.154,.14])
    }else{
     band(tips,[ray(lake,0),ray(inner*.70,0)].map(toScreen),[.084,.127])
     band(foothills,[ray(outer*.69,-reach*.43),ray(outer*.72,reach*.54)].map(toScreen),[.067,.088])
     claim(ray(inner*.64,0),1,'湖岸富矿')
    }
   }
   for(const i of cells){
    const [x,y]=coords(i),d=hypot(x,y),noise=5*Math.tanh((3.2*rough[i]+1.2*local[i])/5)
    if(cfg.lake&&d<lake+noise)continue
    const high=cuts[i]*L+noise<0
    Z[i]=high?1:0
    if(high&&cfg.tiers>1&&max(tips[i],backs[i],foothills[i])*L+noise>0&&cuts[i]*L+noise< -6&&d>lake+noise+5)Z[i]=2
   }
  }
 }else if(!plan){
  // A bundle of two lanes can be open or joined at both ends. Closed
  // bundles delimit terraces, open ones cross separate arms of the water.
  const spacing=reach*(2.5+r()*.3),half=Math.floor(L*.58),width=round(spacing)
  if(cfg.loops){
   const x=half-round(reach*.56),y=round(width*1.48),lip=round(reach*(.5+r()*.3))
   const levelWidth=round(reach*1.58)
   const radii=seq(cfg.loops).map(k=>[x-2*k*levelWidth,y-k*levelWidth])
   function loop([a,b],k){
    const l=k===0?lip:0,h=a-round(levelWidth*(.51+.17*r()))
    const pts=[[a,0],[a,b-l],[h,b-l],[h,b],[-h,b],[-h,b-l],[-a,b-l],[-a,0]]
    const path=pts.concat(pts.slice(1).map(([u,v])=>[-u,-v]))
    addLine(path.filter(([u,v],j)=>!j||u!==path[j-1][0]||v!==path[j-1][1]))
   }
   radii.forEach(loop)
   const split=x-levelWidth,by=y-levelWidth*.5,basin=x-2*levelWidth-reach*.62
   const box=(x,y,a,b,k)=>Math.hypot(max(0,abs(x)-a+k),max(0,abs(y)-b+k))-k
   for(const i of cells){
    const [u,v]=coords(i),noise=reach*.41*Math.tanh((2.2*rough[i]+1.4*local[i])/(reach*.41))
    if(cfg.sea&&box(u,v,x+reach*1.6,y+reach*1.12,reach*2.35)>noise)continue
    Z[i]=1
    if(box(u,v,split,by,reach*1.36)<noise)Z[i]=2
    if(box(u,v,basin,y-levelWidth-reach*.76,reach)<noise)Z[i]=1
   }
   for(let k=0;k<order;k++){
    const place=p=>spin(p,k*step)
    for(const s of [-1,1])homes.push(place([x,s*reach*1.65]))
    const inner=place([split-reach*1.36,0])
    if(seats===3)homes.push(inner);else claim(inner,0,'高台金矿')
    for(const s of [-1,1])claim(place([split*.46,s*(by-reach*.48)]),1,'内环富矿')
   }
   claim([0,0])
  }else{
   const lag=round(reach*(2.2+.5*r())),span=round(width*(.86+.11*r()))
   const water=field(),shelf=field(),bend=reach*(.35+r()*.42)
   for(let k=0;k<order;k++){
    const p=(u,v)=>spin([u,v],k*step).map(round)
    addLine([p(-width,-half),p(-width,half)])
    homes.push(p(-width,lag-3*reach),p(-width,-half+reach*1.8))
    if(seats===3)homes.push(p(width+reach*1.23,-lag-2.65*reach))
    const thalweg=seq(25).map(j=>{
     const t=(j-12)/12
     return p(-width+t*span*1.25,lag+bend*sin(t*PI))
    })
    band(water,thalweg.map(toScreen),seq(25).map(j=>(8+1.5*cos(j*PI/6))*Math.SQRT2/L))
    for(const sign of [-1,1]){
     const end=thalweg[sign===1?24:0]
     band(shelf,[end,p(-width+sign*span,lag+sign*reach*1.9)].map(toScreen),.116)
     claim(p(-width+sign*span,lag+sign*reach*1.22),1,'渡口富矿')
    }
   }
   for(const i of cells){
    const noise=rough[i]*2.6+local[i]*1.7
    if(cfg.channels&&water[i]*L+noise>=0)continue
    Z[i]=shelf[i]*L+noise>0?0:1
   }
  }
 }
 const localOK=i=>{
  if(i<0||!XY[i]||Z[i]<0)return false
  const u=i%N+1,v=Math.floor(i/N)+1-4*Z[i]
  return u>6&&u<2*(L-2)&&v>10&&v<2*(L-5)+3
 }
 // Expand every axis-aligned road to its three usable columns.
 const paths=[]
 for(const nodes of lines){
  const path=[at(...nodes[0])]
  for(let j=1;j<nodes.length;j++){
   let [x,y]=nodes[j-1], [u,v]=nodes[j]
   if(x!==u&&y!==v)throw Error('非轴向公路')
   while(x!==u||y!==v){x+=Math.sign(u-x);y+=Math.sign(v-y);path.push(at(x,y))}
  }
  if(path.includes(-1))throw Error('公路越界')
  paths.push(path)
  let last=0
  for(let j=1;j<path.length;j++){
   const p=path[j],d=p-path[j-1],t=side(d)
   for(const q of [p,p-d])for(let v=-1;v<=1;v++)road[q+t*v]=1
   if(Z[p]<0)continue
   const a=path[last],cost=j-last
   if(cost>1){
    if(Z[a]!==Z[p]||cost>31)throw Error('跨水轴不合规')
    links.push({a,b:p,cost,water:true,road:true})
    for(let k=last-2;k<=j+2;k++)for(let v=-2;v<=2;v++)blocked[path[k]+v*t]=1
   }else if(Z[a]!==Z[p])throw Error('公路穿出台面 '+coords(a)+' to '+coords(p)+' h '+Z[a]+' '+Z[p])
   last=j
  }
 }
 const {label,groups}=flood(cells,(i,p)=>Z[i]>=0&&(p==null||Z[i]===Z[p]))
 const clear=clearance(Z),pairs=new Map()
 let targets=homes.map(p=>at(...p.map(round)))
 // All dry level transitions use the same oriented six-row station test.
 for(const i of cells)if(localOK(i)&&!road[i])for(const j of adj[i])if(Z[i]-Z[j]===1){
  const d=j-i,t=side(d)
  let fit=true
  for(let k=-2;k<=3&&fit;k++)for(let v=-1;v<=1;v++){
   const u=i+k*d+v*t
   if(!localOK(u)||road[u]||blocked[u]||Z[u]!==Z[k<=0?i:j]){fit=false;break}
  }
  if(!fit||targets.some(a=>sq(a,i)<(reach+4)**2))continue
  const key=label[i]+'-'+label[j]
  if(!pairs.has(key))pairs.set(key,[])
  pairs.get(key).push({a:i,b:j,cost:1,water:false})
 }
 // Pair the entrances, rather than the entire cliff. A peer must go
 // downhill in the transformed direction and meet the same two levels.
 const all=[...pairs.values()].flat(),placed=[],project=(i,k)=>spin(coords(i),k*step)
 const distance=(i,[x,y])=>{const [a,b]=coords(i);return hypot(x-a,y-b)}
 const paired=new Map()
 for(const e of all){
  const peers=[e]
  let error=0
  for(let k=1;k<order;k++){
   const p=project(e.a,k),q=project(e.b,k)
   const cost=f=>{
    if(Z[f.a]!==Z[e.a])return Infinity
    const [u,v]=coords(f.a),[x,y]=coords(f.b)
    if((x-u)*(q[0]-p[0])+(y-v)*(q[1]-p[1])<Math.SQRT1_2-1e-6)return Infinity
    return distance(f.a,p)
   }
   const mate=choose(all,cost)
   if(!mate||cost(mate)>reach*.75)break
   error+=cost(mate);peers.push(mate)
  }
  if(peers.length===order)paired.set(e,{peers,error})
 }
 // Thin concentric benches compete for the same frontage. Supply one
 // physical entrance to each unconnected face before optional extra cuts.
 if(plan){
  const parent=groups.map((_,i)=>i)
  const find=i=>parent[i]===i?i:parent[i]=find(parent[i])
  const union=e=>{parent[find(label[e.a])]=find(label[e.b])}
  const needed=e=>find(label[e.a])!==find(label[e.b])
  links.forEach(union)
  const footprint=e=>{
   const d=e.b-e.a,t=side(d),p=[]
   for(let j=-2;j<=3;j++)for(let v=-2;v<=2;v++)p.push(e.a+j*d+v*t)
   return p
  }
  const install=e=>{
   placed.push(e);links.push(e);union(e)
   for(const i of footprint(e))blocked[i]=1
  }
  const priority=e=>min(groups[label[e.a]].length,groups[label[e.b]].length)
  const scores=new Map(all.map(e=>[e,(paired.get(e)?.error??Infinity)-
   min(clear[2*e.a-e.b],clear[2*e.b-e.a])+(plan.gateCost?.(e)??0)]))
  const order=all.slice().sort((a,b)=>scores.get(a)-scores.get(b)||priority(b)-priority(a))
  for(const e of order)if(needed(e)&&paired.has(e)){
   const orbit=paired.get(e).peers
   const reservation=orbit.flatMap(footprint)
   if(reservation.some(i=>blocked[i])||new Set(reservation).size!==reservation.length)continue
   orbit.forEach(install)
  }
  for(const e of order)if(needed(e)&&!footprint(e).some(i=>blocked[i]))install(e)
 }
 for(const candidates of pairs.values()){
  const count=min(8,Math.ceil(candidates.length/(2*reach)))
  const same=e=>label[e.a]===label[candidates[0].a]&&label[e.b]===label[candidates[0].b]
  while(placed.filter(same).length<count){
   const best=choose(candidates,e=>{
    const orbit=paired.get(e)
    if(!orbit)return Infinity
    let space=100
    for(const f of orbit.peers)for(const h of placed)space=min(space,Math.sqrt(sq(f.a,h.a)))
    if(space<reach*1.2)return Infinity
    return -space+orbit.error*2-clear[2*e.a-e.b]+local[e.a]
   })
   if(!best)break
   for(const e of paired.get(best).peers){
    placed.push(e);links.push(e)
    const d=e.b-e.a,t=side(d)
    for(let j=-2;j<=3;j++)for(let v=-2;v<=2;v++)blocked[e.a+j*d+v*t]=1
   }
  }
 }
 if(plan)targets=plan.assign({localOK,clear,road,label,groups,links,blocked})
 const diskOffsets=[]
 for(let x=-reach;x<=reach;x++)for(let y=-reach;y<=reach;y++)if(x*x+y*y<=disk)diskOffsets.push(x*(N+1)+y*(N-1))
 const held=blocked.slice()
 for(let h=0;h<seats;h++){
  const seedSite=targets[h],candidates=cells.filter(i=>sq(i,seedSite)<reach*reach&&Z[i]===Z[seedSite]&&clear[i]>=Math.floor(Math.sqrt(disk)))
  candidates.sort((a,b)=>sq(a,seedSite)-sq(b,seedSite))
  let found
  for(const c of candidates){
   const [x,y]=coords(c)
   const points=seq(order).map(k=>at(...spin([x+.5,y+.5],step*k).map(t=>round(t-.5))))
   if(points.some(i=>Z[i]!==Z[c]||diskOffsets.some(d=>!localOK(i+d)||held[i+d]||Z[i+d]!==Z[i])))continue
   found=points;break
  }
  if(!found)throw Error('缺同组净空圆 '+h)
  for(const [k,p] of found.entries()){
   starts[k*seats+h]=p
   for(const d of diskOffsets)held[p+d]=1
  }
 }
 const g=graph(Z,links),routes=starts.map(i=>walk(g,i))
 if(routes.some(q=>starts.some(i=>q[i]>=INF)))throw Error('安置后存在隔断')
 // Grow all courts in tandem. Flat roads are buildable, reserved gate rows are not.
 const fronts=starts.map((a,h)=>{
  const court=courts[h]=diskOffsets.map(d=>a+d),front=new Set()
  const expose=i=>{for(const j of adj[i])if(!held[j]&&localOK(j)&&Z[j]===Z[a])front.add(j)}
  court.forEach(expose);return {a,front,expose,court}
 })
 for(let k=diskOffsets.length;k<area;k++)for(const {a,front,expose,court} of fronts){
  const p=choose(front,j=>held[j]?Infinity:sq(j,a))
  if(p==null)throw Error('连片基地不足')
  court.push(p);front.delete(p);held[p]=1;expose(p)
 }
 function deposit(target,kind,role,owner,amount){
  const allowed=i=>localOK(i)&&!held[i]&&!road[i]&&routes[0][i]<INF&&clear[i]>1&&
   (owner==null||label[i]===label[starts[owner]]&&routes[owner][i]<=reach*2.5)
  // Rate space available to a connected field. A road can leave a tiny
  // pocket nearer the waypoint than the actual mineral district.
  let center
  if(plan){
   const district=owner==null?cells:cells.filter(i=>sq(i,target)<=(reach*2.5)**2)
   const space=flood(district,(i,p)=>allowed(i)&&(p==null||Z[p]===Z[i]))
   center=choose(district,i=>{
    const id=space.label[i]
    if(id<0)return Infinity
    return sq(i,target)+max(0,amount-space.groups[id].length)*(owner==null?2:reach*reach)
   })
  }else center=choose(cells,i=>allowed(i)?sq(i,target):Infinity)
  if(center==null)throw Error('缺矿区 '+role)
  const pool=new Set([center]),order=[],rnd=randomStream(seed,'resource'+center)
  while(pool.size&&order.length<amount){
   const i=choose(pool,j=>sq(center,j)+rnd()*12)
   order.push(i);pool.delete(i);held[i]=1
   for(const j of adj[i])if(allowed(j)&&Z[j]===Z[i])pool.add(j)
  }
  for(const i of order)for(const j of [i-2,i+2,i-2*N,i+2*N,...adj[i]])held[j]=1
  resources.push({at:center,draw:order,kind,role,owner})
 }
 starts.forEach((i,j)=>deposit(i,0,'家矿',j,round(area*.16)))
 // Price a connected prefix, then offer the same set of boundary additions
 // to every owner. Choose a common price without copying anyone's shape.
 function balance(fields){
  const choices=fields.map(({draw})=>{
   const values=prices(draw,25),options=new Map()
   const minSize=Math.floor(draw.length*.64)
   for(let n=minSize;n<draw.length;n++){
    const base=draw.slice(0,n),prefix=new Set(base)
    options.set(values[n],base)
    for(const i of draw.slice(n))if(adj[i].some(j=>prefix.has(j))){
     const full=base.concat(i)
     options.set(prices(full,25).at(-1),full)
    }
   }
   return options
  })
  const common=[...choices[0].keys()].filter(value=>choices.every(c=>c.has(value)))
  if(!common.length)throw Error('近矿缺少等价组合')
  const value=max(...common)
  fields.forEach((f,j)=>f.draw=choices[j].get(value))
 }
 balance(resources)
 for(const c of claims)deposit(at(...c.p.map(round)),c.kind,c.role,null,round(area*.106))
 appraise(resources)
 return {cfg,seed,mode,Z,starts,links,paths,strokes,resources,courts,routes,groups,label,disk,plan}
}
return {board,modes,make,coords,at,sq}
})()
if(typeof module!=='undefined')module.exports=Structure48
