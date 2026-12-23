// Independent layout study. Inherits the curve envelope and multi-scale noise of study 36.
const Studio=(function makeBoard(radius){
'use strict'
radius??=100
const PI=Math.PI,T=PI*2,C=Math.cos,S=Math.sin
function rng(seed){let x=seed|0;return ()=>{x=(Math.imul(x,1664525)+1013904223)>>>0;return x/4294967296}}
function geometry(kind){
 const mirror=kind<2, count=mirror?2:kind
 const angle=mirror?[PI/2,0,PI/4,-PI/4][-kind]:0
 function transform([x,y],k){
  if(!k)return [x,y]
  if(mirror)return [[-x,y],[x,-y],[y,x],[-y,-x]][-kind]
  if(kind===2)return [-x,-y]
  const a=T*k/count
  return [x*C(a)-y*S(a),x*S(a)+y*C(a)]
 }
 return {mirror,count,angle,transform}
}
const plus=([x,y],[u,v])=>[x+u,y+v], times=([x,y],a)=>[x*a,y*a]
const mix=(p,q,a)=>plus(times(p,1-a),times(q,a))
const gap=(p,q)=>Math.hypot(p[0]-q[0],p[1]-q[1])
const polar=(a,r)=>[r*C(a),r*S(a)]
const frame=(a,x,y)=>plus(polar(a,x),polar(a+PI/2,y))
const along=(n,fn)=>Array.from({length:n+1},(_,i)=>fn(i/n))
function randomStream(seed,label){
 let z=seed|0
 for(const ch of label)z=Math.imul(z^ch.charCodeAt(0),16777619)
 return rng(z)
}
// A stroke contributes a signed distance to a variable-width envelope.
// These sampled fields are diagram data only. No game cells are imported or emitted.
const N=2*radius+1,L=radius
function field(){return new Float32Array(N*N).fill(-4)}
const ix=([x,y])=>Math.max(0,Math.min(N-1,Math.round((1+y)*L)))*N+Math.max(0,Math.min(N-1,Math.round((1+x)*L)))
function band(buffer,pts,width,reach=.075){
 for(let j=0;j<Math.max(1,pts.length-1);j++){
  const [a,b]=pts[j], [c,d]=pts[j+1]||pts[j], dx=c-a,dy=d-b,dd=dx*dx+dy*dy
  const w=typeof width==='number'?width:width[j],e=typeof width==='number'?width:width[j+1]??w
  const r=Math.max(w,e)+reach
  const x0=Math.max(0,Math.floor((1+Math.min(a,c)-r)*L)),x1=Math.min(N-1,Math.ceil((1+Math.max(a,c)+r)*L))
  const y0=Math.max(0,Math.floor((1+Math.min(b,d)-r)*L)),y1=Math.min(N-1,Math.ceil((1+Math.max(b,d)+r)*L))
  for(let y=y0;y<=y1;y++)for(let x=x0;x<=x1;x++){
   const u=x/L-1-a,v=y/L-1-b,t=dd?Math.max(0,Math.min(1,(u*dx+v*dy)/dd)):0
   const m=u-t*dx,h=v-t*dy,z=w+(e-w)*t-Math.sqrt(m*m+h*h),i=y*N+x
   if(z>buffer[i])buffer[i]=z
  }
 }
}
function harmonics(r,{count,transform},frequency,harmonics,symmetric){
  const out=new Float32Array(N*N)
  for(let j=0;j<harmonics;j++){
   const v=polar(T*r(),frequency*(1+r())*1.91**Math.floor(j/5)),phase=T*r()
   const mult=symmetric?count:1,amp=.563**Math.floor(j/5)/Math.sqrt(mult*2.5)
   for(let m=0;m<mult;m++){
    const [a,b]=transform(v,m)
    const c=along(N-1,t=>amp*C((t*2-1)*a+phase)),s=along(N-1,t=>amp*S((t*2-1)*a+phase))
    for(let y=0;y<N;y++){
     const u=C((y/L-1)*b),v=S((y/L-1)*b)
     for(let x=0,i=y*N;x<N;x++)out[i+x]+=u*c[x]-v*s[x]
    }
   }
  }
  return out
 }

const SIZE=N*N, cells=[], adj=Array.from({length:SIZE},()=>[]),XY=[], INF=1e7
for(let j=0;j<SIZE;j++){
 const x=j%N,y=(j/N)|0
 XY[j]=[x/L-1,y/L-1]
 if((x+y)%2)continue
 cells.push(j)
 for(let dx of [-1,1])for(let dy of [-1,1]){
  if(x+dx>=0&&x+dx<N&&y+dy>=0&&y+dy<N)adj[j].push(j+dx+N*dy)
 }
}
const dist=(i,j)=>gap(XY[i],XY[j])*L
const choose=(list,cost)=>{
 let winner=null,lowest=Infinity
 for(const x of list){let v=cost(x);if(v<lowest){lowest=v;winner=x}}
 return winner
}
function rank(a,b){
 for(let j=0;j<a.length;j++)if(a[j]!==b[j])return a[j]-b[j]
 return 0
}
function flood(source,allowed){
 const label=new Int32Array(SIZE).fill(-1),groups=[]
 for(const i of source)if(label[i]<0&&allowed(i)){
  const q=[i];label[i]=groups.length
  for(let p=0;p<q.length;p++)for(const k of adj[q[p]])if(label[k]<0&&allowed(k,q[p])){
    label[k]=groups.length;q.push(k)
  }
  groups.push(q)
 }
 return {label,groups}
}
// Only the two diagonal directions of the native editor are edges in the walk graph.
function graph(z,links,exclude=null){
 const g=Array(SIZE)
 for(const i of cells)if(z[i]>=0&&(!exclude||!exclude[i])){
  g[i]=[]
  for(const k of adj[i])if(z[i]===z[k]&&(!exclude||!exclude[k]))g[i].push(k,1)
 }
 for(const {a,b,cost} of links)if(g[a]&&g[b]){g[a].push(b,cost);g[b].push(a,cost)}
 return g
}
function walk(g,start,path=false){
 const d=new Int32Array(SIZE).fill(INF),prev=path?new Int32Array(SIZE).fill(-1):null
 const q=[start],here=new Uint8Array(SIZE)
 d[start]=0
 for(let j=0;j<q.length;j++){
  const i=q[j],edges=g[i];here[i]=0
  if(!edges)continue
  for(let k=0;k<edges.length;k+=2){
   const v=edges[k],nd=d[i]+edges[k+1]
   if(nd>=d[v])continue
   d[v]=nd;if(path)prev[v]=i
   if(!here[v]){here[v]=1;q.push(v)}
  }
 }
 return path?{d,to(end){
  if(d[end]===INF)return []
  // Among equally short walks, draw one near the straight segment.
  // A fixed neighbour order otherwise produces artificial zigzags at map edges.
  const line=[],a=XY[start],b=XY[end],dx=b[0]-a[0],dy=b[1]-a[1]
  for(let i=end;i!==-1;){
   line.push(i)
   if(i===start)break
   let next=prev[i],best=Infinity
   for(let j=0;j<g[i].length;j+=2){
    const k=g[i][j]
    if(d[k]+g[i][j+1]!==d[i])continue
    const cost=Math.abs((XY[k][0]-a[0])*dy-(XY[k][1]-a[1])*dx)
    if(cost<best){best=cost;next=k}
   }
   i=next
  }
  return line.reverse()
 }}:d
}
function clearance(z){
 const q=[],d=new Int16Array(SIZE).fill(999)
 for(const i of cells)if(adj[i].length<4||adj[i].some(k=>z[k]!==z[i])){d[i]=0;q.push(i)}
 for(let j=0;j<q.length;j++)for(const k of adj[q[j]])if(d[k]>d[q[j]]+1){d[k]=d[q[j]]+1;q.push(k)}
 return d
}
function geometryFor(opt){
 const {seed,kind,land,shape}=opt,geo=geometry(kind),n=geo.count
 const rnd=randomStream(seed,'composition'),spin=rnd()*T
 const angle=geo.mirror?geo.angle+PI/2:n===2?spin:spin+PI/n
 const toTeam=(p,j)=>geo.transform(p,j)
 const dirs=Array.from({length:n},(_,j)=>Math.atan2(...toTeam(polar(angle,1),j).reverse()))
 const sym=harmonics(randomStream(seed,'macro'),geo,5,15,true)
 const fine=harmonics(randomStream(seed,'detail'),geo,12,15,false)
 const low=harmonics(randomStream(seed,'ridges'),geo,4,15,true)
 const shared=field(),cut=field(),backs=field(),cape=field()
 const amp=(rnd()-.5)*.29,swirl=(rnd()-.5)*.56,phase=rnd()*T
 // The same band operation thickens a branching divide, an open seam or a closed loop.
 const seam=shape===0,ring=shape===2
 const axis=angle+PI/2,half=.37+rnd()*.135
 if(seam){
  const curve=along(36,t=>{
   const r=2*t-1,offset=geo.mirror?0:amp*S(r*PI)
   return frame(axis,r*half,offset)
  })
  if(n===2){
   band(shared,curve,along(36,t=>.122+.058*C((t-.5)*T)+.048*(1+S(t*PI*5+phase))),.34)
  }else{
   for(let j=0;j<n;j++)band(shared,along(20,t=>polar(dirs[j]+swirl*S(PI*t),t*half)),along(20,t=>.16-.054*t+.026*C(t*T)),.34)
  }
 }else if(ring){
  const wave=.04+rnd()*.066
  const trace=along(84,t=>polar(T*t,.346+wave*C(n*(T*t-angle))))
  band(shared,trace,along(84,t=>.116+.025*C(2*n*(T*t-angle))),.33)
 }else{
  const m=n===2?2+(rnd()>.5?2:0):n,shift=geo.mirror?0:swirl
  const start=n===2?axis:angle+PI/n
  for(let k=0;k<m;k++){
   const a=start+k*T/m,arm=.28+rnd()*.10
   band(shared,along(22,t=>polar(a+shift*t,t*arm)),along(22,t=>.207-.107*t+.037*C(T*t)),.32)
  }
 }
 const wings=field(),neck=field(),common=field()
 const contour=randomStream(seed,'rims'),bend=contour()*.26-.13
 for(let k=0;k<n;k++){
  const a=angle+T*(k+.5)/n
  const grow=geo.mirror?0:swirl
  const p=along(35,t=>polar(a+grow*S(t*PI*1.18),t*1.57))
  band(cut,p,along(35,t=>.038+.023*(1+C(phase+t*PI*3.6))),.48)
  const u=toTeam(polar(angle,.68),k)
  const f=toTeam(frame(angle,.73,.32),k)
  const c=toTeam(frame(angle,.77,-.29),k)
  // Long outer terraces share a bearing with the site. Their ends may break away.
  band(backs,along(18,t=>mix(mix(f,u,t),mix(u,c,t),t)),.18,.18)
  const shoulder=toTeam(frame(angle,.64,.32),k)
  band(cape,[shoulder,toTeam(frame(angle,.64+rnd()*.17,.48+rnd()*.2),k)],.115+rnd()*.04,.14)
  const sweep=(s,t)=>toTeam(frame(angle,s,t),k)
  band(common,along(28,t=>sweep(.68+.24*Math.pow(2*t-1,2)+bend*S(T*t),1.04*t-.52)),.212,.2)
  for(let sign of [-1,1]){
   const start=sweep(.53,sign*.23),tip=sweep(1.27,sign*(.49+sign*bend))
   band(wings,along(17,t=>plus(mix(start,tip,t),toTeam(polar(angle+PI/2,sign*.08*S(t*T)),k))),.157,.18)
  }
  band(neck,[sweep(.65,0),sweep(1.53,bend)],.067,.15)
 }
 const z=new Int8Array(SIZE).fill(-1),mid=new Uint8Array(SIZE),side=new Int8Array(SIZE)
 const dry=land===1,high=land!==2&&land!==0,inner=high?1:0,outer=land===2?1:0
 const rift=new Float32Array(SIZE)
 for(const i of cells){
  const [x,y]=XY[i],r=Math.hypot(x,y),a=Math.atan2(y,x)
  let near=-2
  for(let k=0;k<n;k++){
   const closeness=C(a-dirs[k]-(geo.mirror?0:swirl*S(r/1.57*PI*1.18)))
   if(closeness>near){near=closeness;side[i]=k}
  }
  const grain=.026*sym[i]+.013*fine[i]
  const f=shared[i]+grain,crack=cut[i]+.022*low[i]+.011*fine[i]
  rift[i]=crack
  if(f>0){mid[i]=1;z[i]=inner;continue}
  if(ring&&r<.325+.09*C(n*(a-angle))){z[i]=-1;continue}
  if(land===0&&(f>-.084-.015*low[i]||crack>0))continue
  if(land===2&&crack>0&&f<-.135)continue
  if(land===3&&(crack>0&&f<-.15||r>1.02+.086*low[i]+.035*fine[i]))continue
  z[i]=outer
  if(dry&&crack>-.076&&f<-.19){
   z[i]=1+(crack>.019+.03*sym[i]&&f<-.32?1:0)
  }else if(f<-.12&&crack<-.065){
   const h=backs[i]+.069*low[i]+.018*fine[i],sp=cape[i]+.038*sym[i]+.013*fine[i]
   if(opt.flank===1){
    const body=common[i]+.045*sym[i]+grain
    if(body>0)z[i]=outer+1
    if(body>.073&&neck[i]+.047*low[i]>-.02)z[i]=outer+2
   }else if(opt.flank===2){
    const lip=wings[i]+.043*low[i]+grain
    if(lip>0)z[i]=outer+1
    if(lip>.082&&r>.79+grain)z[i]=outer+2
   }else if(opt.flank===3){
    if(neck[i]+.026*low[i]>0&&r>.74)z[i]=-1
    else if(sp>-.058||h>0&&low[i]>.25)z[i]=outer+1
   }else{
    if(h>.029||sp>0)z[i]=outer+1
    if(sp>.102&&h>.07)z[i]=outer+2
   }
  }
 }
 // Keep one actual shared face. Never join detached fragments by proximity.
 const inside=flood(cells,i=>!!mid[i]).groups.sort((a,b)=>b.length-a.length)
 if(!inside.length)throw Error('公共地形未形成')
 for(const f of inside.slice(1))for(const i of f){mid[i]=0;z[i]=land===0?-1:outer}
 // Clear isolated specks of secondary relief when their neighbours agree.
 for(const f of flood(cells,(i,j)=>!mid[i]&&(j==null||z[i]===z[j])).groups)if(f.length<20){
  const around=f.flatMap(i=>adj[i]).filter(i=>!mid[i]&&z[i]!==z[f[0]])
  if(around.length)for(const i of f)z[i]=z[around[0]]
 }
 return {z,mid,side,geo,inner,outer,dirs,rift,seed,land,shape,n,clear:clearance(z)}
}

// Extract legal directions in the study grid. The native tile solver is deliberately absent.
function edges(m){
 const {z,mid,side,land,n}=m
 const {groups,label}=flood(cells,(i,j)=>z[i]>=0&&(j==null||z[i]===z[j]&&mid[i]===mid[j]))
 const rims=new Map(), crossings=new Map(), access=[]
 const key=(a,b)=>Math.min(a,b)*SIZE+Math.max(a,b)
 const append=(list,id,item)=>{if(!list.has(id))list.set(id,[]);list.get(id).push(item)}
 for(const i of cells)if(z[i]>=0)for(const v of adj[i]){
  const delta=v-i
  let j=v,len=1
  while(j>=0&&j<SIZE&&z[j]<0&&len<29&&adj[j].includes(j+delta)){j+=delta;len++}
  if(j<=i||z[j]<0)continue
  const water=len>1
  if(water?z[i]!==z[j]:Math.abs(z[i]-z[j])!==1)continue
  if(!adj[i].includes(i-delta)||!adj[j].includes(j+delta)||label[i-delta]!==label[i]||label[j+delta]!==label[j])continue
  let a=i,b=j
  if(mid[a]){a=j;b=i}
  const gate={a,b,cost:len,water}
  if(mid[b]!==mid[a]){
   if((land===0)===water)access.push(gate)
  }else if(!mid[a]&&!water){
   append(rims,key(label[a],label[b]),gate)
  }else if(!mid[a]&&water&&side[a]!==side[b]){
   // Index cuts by the facing direction. Two teams can share two different ends.
   const dir=Math.atan2(XY[a][1]+XY[b][1],XY[a][0]+XY[b][0])
   const index=Math.round((dir-m.dirs[0])*n/T-.5)
   append(crossings,(index+n*2)%n,gate)
  }
 }
 const fixed=[]
 // Connect useful secondary terraces. A pair of broad faces can offer two approaches.
 for(const list of rims.values()){
  const x=list[0],small=Math.min(groups[label[x.a]].length,groups[label[x.b]].length)
  if(small<28)continue
  const at=choose(list,e=>-m.clear[e.a*2-e.b]-m.clear[2*e.b-e.a]+.09*dist(e.a,x.a))
  fixed.push(at)
  const other=choose(list,e=>-dist(e.a,at.a))
  if(dist(other.a,at.a)>26)fixed.push(other)
 }
 for(const list of crossings.values()){
  const e=choose(list,e=>e.cost+Math.abs(Math.hypot(...XY[e.a])-.79)*45)
  if(e)fixed.push(e)
 }
 return {fixed,access,groups,label}
}
function prepare(opt){
 const m=geometryFor(opt)
 const {z,n,side,dirs,mid,clear,geo}=m
 const {fixed,access,groups,label}=edges(m)
 const ground=graph(z,fixed,mid)
 const center=cells.filter(i=>mid[i]),dry=cells.filter(i=>z[i]>=0&&!mid[i])
 const inside=graph(z,[],Uint8Array.from(mid,x=>1-x))
 const loc=(a,r,t=0)=>frame(a,r,t)
 const sites=[],reserve=[],proto=[]
 // Build reusable courts. Seating changes only the occupation of these uncommitted plots.
 const rng=randomStream(opt.seed,'seats')
 const shoulder=opt.third===1?.54:.78
 const wings=opt.third===1?.77:.61
 const spread=(n===4?.207:.248)+.055*rng()
 const top=opt.players===1?[[.72,0]]:[[wings,-spread],[wings,spread],[shoulder,0]]
 for(let k=0;k<n;k++){
  const valid=dry.filter(i=>side[i]===k&&groups[label[i]].length>=120)
  const seats=[]
  for(const [r,t] of top){
   const target=geo.transform(loc(dirs[0],r,t),k)
   const mirror=k?geo.transform(XY[proto[seats.length]],k):target
   const costs=i=>{
    if(clear[i]<3||reserve.some(j=>dist(i,j)<16))return Infinity
    const wanted=k&&z[i]!==z[proto[seats.length]]?.12:0
    return gap(XY[i],target)+gap(XY[i],mirror)*.65+wanted+Math.max(0,7-clear[i])*.053
   }
   const home=choose(valid,costs)
   if(home===null)throw Error('这一侧没有足够的平地容纳完整场地')
   seats.push(home);reserve.push(home)
   if(!k)proto.push(home)
  }
  sites.push(seats)
 }
 const homes=sites.map(q=>q.slice(0,opt.players))
 const refs=homes.map(q=>q[opt.member||0]??q[0])
 // Restrict candidates to reachable same-side approaches. Include an adjacent
 // side only when a face curves beyond its original radial boundary.
 const outside=refs.map(i=>walk(ground,i,true))
 const anchor=polar(dirs[0]+PI/2,(opt.shape===2?.33:0))
 const gem=mid[opt.gem]&&clear[opt.gem]>=2?opt.gem:choose(center,i=>gap(XY[i],anchor)+Math.max(0,6-clear[i])*.055)
 const insideGoal=walk(inside,gem,true)
 const optLists=outside.map((wf,k)=>{
  const available=access.filter(e=>wf.d[e.a]!==INF&&insideGoal.d[e.b]!==INF&&reserve.every(h=>dist(h,e.a)>7))
  const own=available.filter(e=>side[e.a]===k)
  const subset=own.length?own:available
  const keep=[]
  for(const e of subset.slice().sort((a,b)=>a.cost-b.cost||wf.d[a.a]-wf.d[b.a])){
   if(keep.every(o=>dist(o.b,e.b)>=4))keep.push({...e,leg:wf.d[e.a]+e.cost,team:k})
  }
  if(!keep.length)throw Error('这一侧与公共地带之间缺少可达的同高桥位或坡口')
  return keep
 })
 const ore=[],used=[gem,...reserve]
 function deposit(i,type,count){
  if(i===null)return
  used.push(i)
  const rnd=randomStream(m.seed,'field'+i)
  const pool=[i],seen=new Set(pool),land=[]
  while(pool.length&&land.length<count){
   const j=Math.floor(rnd()*pool.length),p=pool.splice(j,1)[0]
   if(reserve.some(q=>q!==i&&dist(q,p)<6)||ore.some(o=>dist(o.i,p)<5))continue
   land.push(p)
   for(const a of adj[p])if(!seen.has(a)&&mid[a]===mid[i]&&z[a]===z[i]&&clear[a]>0){seen.add(a);pool.push(a)}
  }
  ore.push({i,type,cells:land})
 }
 deposit(gem,1,76)
 const branches=opt.shape===0?2:n
 for(let k=0;k<branches;k++){
  const dir=dirs[0]+(opt.shape===0?PI/2:opt.shape===1?PI/n:0)+T*k/branches
  const target=polar(dir,opt.shape===0?.36:.33)
  deposit(choose(center,i=>clear[i]>2&&used.every(j=>dist(i,j)>14)?gap(XY[i],target):Infinity),0,50)
 }
 for(let k=0;k<n;k++){
  const qs=sites[k]
  if(qs.length>opt.players)deposit(qs[2],0,64)
  for(const h of homes[k]){
   const target=times(XY[h],1.15)
   const i=choose(dry,i=>label[i]===label[h]&&clear[i]>=2&&used.every(j=>dist(i,j)>10)?
    gap(target,XY[i])+.012*dist(i,h):Infinity)
   deposit(i,0,42)
  }
  const aim=geo.transform(frame(dirs[0],.76,-.49),k)
  deposit(choose(dry,i=>side[i]===k&&outside[k].d[i]<INF&&clear[i]>2&&used.every(j=>dist(i,j)>16)?
    gap(XY[i],aim):Infinity),1,27)
 }
 // Candidates only refer to the common face, never to the editor's tile database.
 Object.assign(m,{opt,fixed,ground,inside,sites,homes,refs,gem,ore,insideGoal,outside,optLists,cache:new Map()})
 return m
}
function routes(m,k,h,locks=[]){
 const {optLists,outside,insideGoal,inside}=m
 const around=outside[k].d[m.refs[h]],rows=[]
 const list=j=>locks[j]!=null?[optLists[j][locks[j]]]:optLists[j]
 const goal=insideGoal.d
 for(const a of list(k)){
  if(!a)continue
  let d=m.cache.get(a.b)
  if(!d){d=walk(inside,a.b);m.cache.set(a.b,d)}
  for(const b of list(h)){
   if(!b||dist(a.b,b.b)<4||d[b.b]===INF)continue
   const cross=a.leg+d[b.b]+b.leg,da=a.leg+goal[a.b],db=b.leg+goal[b.b]
   const mismatch=gap(m.geo.transform(XY[a.b],(h-k+m.n)%m.n),XY[b.b])*L
   const extra=da+db-cross,delta=Math.abs(da-db)
   const balance=delta+.35*mismatch
   // Different design questions deliberately use different lexicographic orders.
   // The scores rank sketches, never prescribe real bridge or ramp artwork.
   const lateral=[-extra+balance*.65+cross*.16,delta,cross]
   const fast=[cross+balance+.65*extra,delta]
   const via=[(around===INF?-d[b.b]:Math.abs(cross-around))+extra+balance,-d[b.b],delta]
   rows.push({a,b,cross,around,extra,da,db,delta,scores:[via,fast,lateral]})
  }
 }
 return rows
}
function decide(m,mode,k=0,locks=[],closed=[]){
 const h=(k+1)%m.n,rows=routes(m,k,h,locks)
 if(!rows.length)throw Error('所选两处入口重叠，请换一个位置')
 let r=rows[0]
 for(const o of rows)if(rank(o.scores[mode],r.scores[mode])<0)r=o
 const selected=[]
 selected[k]=r.a;selected[h]=r.b
 for(let j=0;j<m.n;j++)if(!selected[j]){
  const target=m.geo.transform(XY[r.a.b],(j-k+m.n)%m.n)
  selected[j]=locks[j]!=null?m.optLists[j][locks[j]]:choose(m.optLists[j],e=>
   selected.some(o=>o&&dist(o.b,e.b)<4)?Infinity:gap(XY[e.b],target)+.007*Math.abs(e.leg+m.insideGoal.d[e.b]-r.da))
  if(!selected[j])throw Error('公共地带没有第三处相互独立的入口')
 }
 const gates=selected.filter((_,j)=>!closed.includes(j)),links=m.fixed.concat(gates)
 const all=graph(m.z,links)
 const reach=walk(all,m.refs[k],true)
 const path=r.extra===0?m.insideGoal.to(r.a.b).reverse().concat(m.insideGoal.to(r.b.b).slice(1)):
   walk(m.inside,r.a.b,true).to(r.b.b)
 const via=m.outside[k].to(r.a.a).concat(path,m.outside[h].to(r.b.a).reverse())
 const connected=!closed.includes(k)&&!closed.includes(h)
 const players=m.homes.flat(),lengths=players.map(i=>reach.d[i])
 const reference=graph(m.z,m.fixed.concat(selected)),impact=[]
 const reachMineral=walk(all,m.gem),unobstructed=closed.length?walk(reference,m.gem):reachMineral
 if(closed.length){
  for(let a=0;a<players.length;a++){
   const i=players[a],now=walk(all,i),then=walk(reference,i)
   for(let b=a+1;b<players.length;b++){
    const j=players[b]
    if(now[j]!==then[j])impact.push({from:a+1,to:b+1,before:then[j],after:now[j]})
   }
  }
  impact.sort((x,y)=>(y.after-y.before)-(x.after-x.before))
 }
 return {r,gates,selected,k,h,mode,rows:rows.length,
  via:connected?via:[],around:m.outside[k].to(m.refs[h]),real:reach.to(m.refs[h]),connected,
  lengths,reach:reachMineral,allOK:lengths.every(d=>d<INF),free:!closed.length,impact,
  lost:players.filter(i=>reachMineral[i]===INF&&unobstructed[i]<INF).length}
}
return {forRadius:makeBoard,prepare,decide,dist,XY,N,L,cells,adj,INF,walk,graph,
 geometry,frame,polar,along,plus,mix,times,field,band,harmonics,randomStream,clearance,choose,flood,gap,ix,SIZE}
})()
if(typeof module!=='undefined')module.exports=Studio
