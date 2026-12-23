// The drainage tree and the walk graph occupy the same ground but have
// different edges. A crossing never cuts a river or joins its water levels.
const Hydro49=(()=>{
'use strict'
const lib=typeof Structure48==='undefined'?require('./structure48.js'):Structure48
const {board:{randomStream,graph,walk,INF,adj,cells,N,L,SIZE,choose,flood,clearance},coords,sq,at}=lib
const {PI,sin,cos,min,max,abs,round,hypot}=Math
const seq=n=>Array.from({length:n},(_,k)=>k)
const pick=(r,a)=>a[Math.floor(r()*a.length)]
const clamp=(v,a,b)=>max(a,min(b,v))
const mix=(p,q,t)=>[p[0]+(q[0]-p[0])*t,p[1]+(q[1]-p[1])*t]
const norm=([x,y])=>hypot(x,y)
const dist=(p,q)=>hypot(p[0]-q[0],p[1]-q[1])
const polar=(a,r)=>[cos(a)*r,sin(a)*r]
const axis=[N+1,N-1]
const mid=e=>mix(coords(e.a),coords(e.b),.5)
function recipe(seed,options={}){
 const r=randomStream(seed,'watershed topology')
 const compatible=[2,2,2,3,4].filter(n=>n*(options.seats||1)<=8)
 const order=options.order||pick(r,compatible),maxSeats=Math.floor(8/order)
 const seats=min(maxSeats,options.seats||pick(r,order===2?[2,3,3,4]:[1,2,2]))
 const hub=options.hub||pick(r,['braid','lake','island','narrows'])
 const source=options.source||pick(r,['fork','reach','pools'])
 const turn=options.turn||pick(r,['hook','curve','straight'])
 const terraces=options.terraces??(r()<.55)
 const roads=options.roads||pick(r,['road','road','timber','road'])
 const side=pick(r,[1,-1]),angle=pick(r,[0,PI/2,PI,PI*1.5])
 const secondary=options.secondary||pick(r,['cut','cut','free','link'])
 return {order,seats,hub,source,turn,terraces,roads,side,angle,secondary,compose}
}
// Each station controls the width of a reach, its low bank and the
// water level. Widths interpolate along the arc, not in screen rows.
function compose({seed,cfg,Z,links,blocked,lines,claim,rough,local,reach,spin,side}){
 const {order:n,seats,hub,source,turn,angle,terraces,roads}=cfg
 const step=PI*2/n,r=randomStream(seed,'catchment proportions')
 const R=reach,centre=R*(max((n-1)/3,{braid:.79,lake:1.32,island:1.58,narrows:.58}[hub])+.22*r())
 const inner=centre+R*.64,throat=inner+R*.66,seat=throat+R*.93
 const bent=turn==='hook'?1:turn==='curve'?.53:0
 const elbow=seat+R*(1.25+r()*.36)
 const length=R*(3.7+.75*r()),hand=cfg.side
 const skew=(.5+r())*R*.35
 const half=R*(.34+.19*r()),delta=R*(.6+.42*r())
 const grain=rough.map((v,i)=>Math.tanh(v*.7+local[i]*.4))
 const W=new Int8Array(SIZE).fill(-1),owner=new Int8Array(SIZE).fill(-1)
 const channel=new Float32Array(SIZE).fill(-Infinity),shelf=channel.slice(),ridge=channel.slice()
 const arms=[],broken=[],falls=[],shallow=[]
 const spread=randomStream(seed,'river bank expansion')
 const embayment=spread()*.86,phase=spread()*PI,wing=R*(.12+.7*spread())
 // Draw a directed chain of tapered strokes into analytical distance fields.
 function trace(out,k,points,width){
  for(let j=1;j<points.length;j++){
   const [a,b]=points[j-1],[x,y]=points[j],dx=x-a,dy=y-b,len=dx*dx+dy*dy
   const margin=Math.ceil(max(width[j],width[j-1])+6)
   for(let u=Math.floor(min(a,x))-margin;u<=max(a,x)+margin;u++)
    for(let v=Math.floor(min(b,y))-margin;v<=max(b,y)+margin;v++){
     const i=at(u,v)
     if(i<0)continue
     const t=clamp(((u-a)*dx+(v-b)*dy)/(len||1),0,1)
     const value=width[j-1]+t*(width[j]-width[j-1])-hypot(u-a-t*dx,v-b-t*dy)
     if(value>out[i]){out[i]=value;if(out===channel)owner[i]=k}
    }
  }
 }
 const headArc=(t,s=0)=>{
  const turnAngle=bent*(n===2?PI*.49:PI*.36)
  const a=turnAngle+(.18+skew/R*.25)*(1-bent)*sin(PI*t)
  const offset=sin(PI*t)*(s+R*embayment*sin(2*PI*t+phase))
  return [elbow+cos(a)*length*t-sin(a)*offset,hand*(sin(a)*length*t+cos(a)*offset+skew)]
 }
 for(let k=0;k<n;k++){
  const bearing=angle+k*step
  const turnPoint=p=>spin(p,bearing)
  const trunk=[[0,0],[centre*.5,0],[centre,0],[throat,0],[seat,0],[elbow,hand*skew]].map(turnPoint)
  const narrow=hub==='narrows'?1.25:hub==='braid'?2.1:half
  trace(channel,k,trunk,[narrow,narrow,half*.82,half,half,half*1.27])
  const runs=[]
  for(const shift of source==='fork'?[-delta,delta]:[0]){
   const tail=seq(25).map(j=>turnPoint(headArc(j/24,shift)))
   const width=seq(25).map(j=>{
    const t=j/24
    const pool=source==='pools'?.76+.45*cos(4*PI*t):source==='fork'?.52:.9
    const ford=clamp((abs(t-.62)-.09)*6,0,1)
    return 1.26+ford*(max(2.2,half*pool*(1-.39*t))-1.26)
   })
   trace(channel,k,tail,width)
   // The narrow upstream floodplain opens after the deep, high-bank
   // reach. Its first cap must not swallow the transverse cliff bridge.
   trace(shelf,k,tail.slice(8),width.slice(8).map((w,j)=>w+R*min(j/6,.55+.46*sin(PI*j/16))))
   if(source==='fork'&&shift>0){
    // Keep the middle ground between the arms on the upstream terrace.
    const middle=seq(17).map(j=>turnPoint(headArc((j+8)/24)))
    trace(shelf,k,middle,middle.map((p,j)=>delta*min(1,j/4)))
   }
   runs.push(tail)
  }
  // A cap may overhang an upstream terrace, never a low reach.
  if(terraces){
   const arc=seq(15).map(j=>{
    const a=bearing+step*(.18+j*.037)
    return polar(a,L*(.65+.07*sin(j*.4+skew)))
   })
   trace(ridge,k,arc,arc.map((p,j)=>R*(.68+.38*cos(j*.55))))
  }
  arms.push({k,bearing,trunk,runs,focus:trunk[4]})
 }
 // The terminal basin can be a lake, a bar with two channels, a group of
 // shoals or just the continuation of the narrowest incoming reach.
 for(const i of cells){
  const [x,y]=coords(i),d=hypot(x,y),g=grain[i],jitter=1.85*g
  const [u,v]=spin([x,y],-angle)
  const inStream=channel[i]+jitter*min(1,d/centre)*(d>elbow?.19:.84)>0
  let wet=inStream
  if(hub==='lake'||hub==='island')wet||=d<centre+jitter*1.9
  if(hub==='island'&&d<centre*.53+jitter)wet=false
  if(hub==='braid'&&d<centre){
   const radial=n===2?abs(v):d
   wet||=radial<centre*.56+jitter
   if(n===2&&abs(u)<centre*.75)wet=abs(abs(v)-centre*.36)<1.35+.23*g||abs(u)<1.2&&abs(v)<centre*.36
   if(n>2&&d<centre*.32)wet=false
  }
  const sector=n*(Math.atan2(y,x)-angle)
  const lobe=(1-cos(sector))*.5
  const edge=d-jitter*1.27-wing*lobe*(.68+.32*cos(sector+phase))
  if(wet){
   // A fall is a cross-section of a tributary. A circular threshold
   // would promote little scallops of the receiving shore to new streams.
   const arm=arms[owner[i]],station=arm?x*cos(arm.bearing)+y*sin(arm.bearing):0
   W[i]=station>=centre&&inStream?1:0
   continue
  }
  Z[i]=edge<inner?0:edge<throat||shelf[i]+jitter*1.75>0?1:2
  if(ridge[i]+jitter*2>0&&Z[i]===2&&shelf[i]<-5&&channel[i]<-6)Z[i]=3
 }
 // The analytical shoulders can leave disconnected flecks at a saddle.
 // Only the connected basin containing the tributary junction is water.
 const outlines=flood(cells,i=>W[i]>=0)
 const pool=outlines.label[at(...arms[0].focus.map(round))]
 for(const [id,g] of outlines.groups.entries())if(id!==pool)for(const i of g){Z[i]=W[i];W[i]=-1}
 const caps=flood(cells,i=>Z[i]===3)
 for(const g of caps.groups)if(g.length<Math.PI*R*R*.5)for(const i of g)Z[i]=2
 const upper=flood(cells,i=>W[i]===1)
 const incoming=new Set(arms.map(a=>upper.label[at(...a.focus.map(round))]))
 for(const [k,g] of upper.groups.entries())if(!incoming.has(k))for(const i of g)W[i]=0
 // An enclosed bar between two channels belongs to their shared bench.
 // Never let the high plateau continue through the gap in the upstream fork.
 const banks=flood(cells,i=>Z[i]>=0)
 if(source==='fork')for(const g of banks.groups){
  if(g.length>PI*R*R*2||g.some(i=>adj[i].length<4))continue
  const rims=new Set(g.flatMap(i=>adj[i]).map(j=>W[j]).filter(w=>w>=0))
  if(rims.size===1&&rims.has(1))for(const i of g)Z[i]=1
 }
 // Keep a supporting layer against both banks. This projection is only
 // a study diagram; the native generator still needs directed rims.
 const elev=i=>Z[i]<0?W[i]:Z[i]
 for(let h=0;h<=1;h++)for(const i of cells)if(elev(i)===h)
  for(const j of adj[i])if(Z[j]>h+1)Z[j]=h+1
 for(const i of cells)if(W[i]===1)for(const j of adj[i])if(W[j]===0)falls.push([i,j])
 const wet=flood(cells,i=>W[i]>=0)
 const basin=wet.label[falls[0]?.[1]]
 if(basin==null||basin<0||arms.some(a=>wet.label[at(...a.focus.map(round))]!==basin))
  throw Error('未汇入同一水系')
 const flow=arms.map(a=>falls.filter(([i])=>owner[i]===a.k))
 if(flow.some(f=>!f.length))throw Error('有支流缺跌水')
 // Read actual bank-to-bank sections on BOTH native axes. Crossings are
 // opportunities, not predefined lane coordinates.
 const crosses=[],fords=[],low=[],occupied=new Set()
 const inBounds=i=>i>=0&&XYvalid(i)&&i%N>6&&i%N<N-6&&Math.floor(i/N)>10+4*max(0,Z[i])&&Math.floor(i/N)<N-10
 function XYvalid(i){return i<SIZE&&i%2===0}
 const room=(i,d,z)=>{
  let h=0
  while(h<L&&inBounds(i)&&Z[i]===z&&Z[i+side(d)]===z&&Z[i-side(d)]===z){h++;i+=d}
  return h
 }
 for(const a of cells)if(Z[a]>=0&&inBounds(a))for(const d of axis){
  if(W[a+d]<0||!adj[a].includes(a+d))continue
  const w=W[a+d],z=Z[a],t=side(d)
  let b=a+d
  while(W[b]===w&&inBounds(b)&&b-a<=d*32)b+=d
  const cost=(b-a)/d
  if(cost<2||cost>32||Z[b]!==z||!inBounds(b))continue
  const e={a,b,cost,water:true,d,w}
  if(z===w&&cost>=3&&cost<=28&&Z[a-d]===z&&Z[b+d]===z){
   if([-1,0,1].every(v=>Z[a-d+t*v]===z&&Z[b+d+t*v]===z))low.push({...e,timber:true,access:true})
  }
  if(z===w&&cost>=3&&cost<=4){
   const clear=[-1,0,1].every(v=>Z[a+t*v]===z&&Z[b+t*v]===z&&Z[a-d+t*v]===z&&Z[b+d+t*v]===z)
   if(clear&&seq(cost-1).every(j=>[0,1].every(v=>W[a+d*(j+1)+t*v]===w)))fords.push({...e,ford:true})
  }
  if(z!==w+1||cost<4||w!==1)continue
  const left=Z[a-d]===z?1+room(a-d,-d,z):0,right=Z[b+d]===z?1+room(b+d,d,z):0
  if(min(left,right)<4)continue
  if(!seq(cost-3).every(j=>[-1,0,1].every(v=>W[a+d*(j+2)+t*v]===w)))continue
  crosses.push({...e,left,right})
 }
 const spots=e=>{
  const p=[]
  for(let q=-2;q<=e.cost+2;q++)for(let s=-2;s<=2;s++)p.push(e.a+q*e.d+s*side(e.d))
  return p
 }
 function reserve(e){
  for(const i of spots(e)){occupied.add(i);blocked[i]=1}
 }
 function family(list,aim,goal){
  const used=new Set(),group=[]
  for(let k=0;k<n;k++){
   const pt=spin(aim,k*step)
   const entry=choose(list,e=>{
    const d=dist(mid(e),pt)
    if(d>goal.limit||used.has(e)||spots(e).some(i=>occupied.has(i)||used.has(i)))return Infinity
    return d+goal.score(e)
   })
   if(!entry)return []
   spots(entry).forEach(i=>used.add(i))
   group.push(entry)
  }
  group.forEach(reserve)
  return group
 }
 const carrying=family(crosses.filter(e=>min(e.left,e.right)>=7&&(roads!=='timber'||e.cost<=28)),arms[0].focus,{limit:1.6*R,score:e=>
  .52*e.cost-.14*min(e.left,e.right,3*R)-.08*(min(e.left,5*R)+min(e.right,5*R))})
 for(const e of carrying){
  if(roads==='road'){
   const end=(p,d,span)=>{
    let length=0
    while(length<min(span-1,7*R)&&!occupied.has(p+d*(length+3)))length++
    return p+d*length
   }
   // Both ends own their abutment rows. Only foreign fixtures stop an approach.
   lines.push([coords(end(e.a,-e.d,e.left)),coords(end(e.b,e.d,e.right))])
  }else links.push({...e,timber:true})
 }
 const gapTarget=arms[0].runs[0][4]
 const secondary=cfg.secondary==='free'?[]:family(crosses.filter(e=>e.cost<=28&&e.cost>=7),gapTarget,
  {limit:R*1.8,score:e=>e.cost*.38+(e.d===carrying[0]?.d?R*.5:0)})
 for(const e of secondary){
  if(cfg.secondary==='cut')broken.push({...e,broken:true})
  else links.push({...e,access:true,timber:true})
 }
 // Select exposed, narrow channels. A central island needs access in
 // every direction. An oblique bank may have no matching native ford.
 const fordGroup=(target,limit)=>{
  for(const e of family(fords,target,{limit,score:e=>e.cost*.2})){
   shallow.push(e);links.push(e)
  }
 }
 for(const run of arms[0].runs)fordGroup(run[15],R*1.45)
 const innerSites=fords.filter(e=>e.w===0)
 for(const e of innerSites.sort((a,b)=>norm(mid(a))-norm(mid(b)))){
  if(spots(e).some(i=>occupied.has(i)))continue
  if(shallow.some(f=>dist(mid(f),mid(e))<6))continue
  reserve(e);links.push(e);shallow.push(e)
 }
 // For each island, join distinct land masses first. On a shared central
 // island price several entrances separately, one facing each sector.
 const between=low.filter(e=>banks.label[e.a]!==banks.label[e.b])
 const joined=banks.groups.map((_,k)=>k)
 const root=i=>joined[i]===i?i:joined[i]=root(joined[i])
 function join(e){joined[root(banks.label[e.a])]=root(banks.label[e.b])}
 links.forEach(join);carrying.forEach(join)
 if(hub==='island'){
  const islands=between.filter(e=>e.w===0)
  const target=polar(angle+step*.5,centre*.78)
  for(const e of family(islands,target,{limit:centre,score:e=>e.cost*.47})){
   join(e);links.push(e)
  }
 }
 for(const e of between.sort((a,b)=>a.cost-b.cost)){
  if(root(banks.label[e.a])===root(banks.label[e.b])||spots(e).some(i=>occupied.has(i)))continue
  reserve(e);links.push(e);join(e)
 }
 // Homes are chosen after real entrances. Evaluate a whole symmetry orbit
 // and maximise available space, without copying any input map locations.
 function assign({localOK,clear,links,blocked}){
  const dry=cells.filter(i=>Z[i]===2&&localOK(i))
  const gateDist=clearance(Int8Array.from(Z,(z,i)=>blocked[i]?9:z))
  const good=new Uint8Array(SIZE)
  for(const i of dry)if(gateDist[i]>=R+4&&clear[i]>=R+4&&i%N>=R*2&&i%N<=N-2*R&&
    Math.floor(i/N)>R*2+10&&Math.floor(i/N)<N-R*2)good[i]=1
  const orbits=[]
  for(const i of dry)if(good[i]){
   const [x,y]=coords(i)
   const group=seq(n).map(k=>at(...spin([x+.5,y+.5],k*step).map(v=>round(v-.5))))
   if(group.some(a=>!good[a]||a!==i&&sq(a,i)<(R*3)**2))continue
   if(new Set(group).size===n)orbits.push(group)
  }
  const chosen=[],targets=[],axis=arms[0].bearing
  // Different roles: front bank, route continuation, opposite landing
  // or back country. Changing team size changes which districts are occupied.
  const stem=carrying[0],front=stem?mid(stem):arms[0].focus
  const contact=spin(front,-axis)[0]
  const first=spin([contact-R,hand*(throat+R*.82)],axis)
  const roles=[first,spin([contact-R*.5,hand*(throat+R*4.1)],axis),
   spin([contact+R*3.45,-hand*R*.31],axis+PI),spin([R*.3,hand*R*7.55],axis)]
  if(seats===2)roles[1]=roles[2]
  const spacing=n===2?PI:step
  const crossing=links.filter(e=>e.water&&!e.ford&&!e.access)
  const rival=n===2?min(2,seats-1):1
  for(let j=0;j<seats;j++){
   const aim=n===2?roles[j]:polar(axis+hand*spacing*(.32+.34*j),j===0?R*4.9:R*7)
   // The first orbit already has an opposing neighbour. Score the next
   // landing against that real distance, with and without the whole
   // bridge group, not against a desired map-specific number of steps.
   let opportunity=()=>0
   if(j>0&&j===rival&&crossing.length){
    const direct=walk(graph(Z,links),targets[0])
    const detour=walk(graph(Z,links.filter(e=>!crossing.includes(e))),targets[0])
    const previous=targets.filter((i,k)=>k>=seats)
    const before=min(...previous.map(i=>direct[i])),after=min(...previous.map(i=>detour[i]))
    opportunity=group=>{
     const others=group.slice(1)
     const near=min(...others.map(i=>direct[i])),far=min(...others.map(i=>detour[i]))
     if(far>=INF||after>=INF)return 0
     const advantage=min(before-near,far-after)
     return min(R,far-near)+clamp(advantage,-R,R*.5)
    }
   }
   const group=choose(orbits,g=>{
    if(g.some(p=>chosen.some(q=>sq(p,q)<(R*2.85)**2)))return Infinity
    return dist(coords(g[0]),aim)-.3*min(gateDist[g[0]],R*2)-opportunity(g)
   })
   if(!group)throw Error('缺少同组 800 格场地')
   chosen.push(...group)
   group.forEach((p,k)=>targets[k*seats+j]=p)
  }
  // Allocate resources to features, letting bank and summit sites compete.
  for(const a of arms){
   const p=mid(carrying[a.k]||{a:targets[a.k*seats],b:targets[a.k*seats]})
   claim(mix(p,a.trunk[2],.52),1,'桥头富矿')
   claim(a.runs[0].at(-1),0,'上游金矿')
  }
  if(hub==='island'||hub==='braid')claim([0,0],1,'汇水区富矿')
  return targets
 }
 // Chain the two descents on the same bank. Individual short ramps
 // chosen in isolation can send a player all the way around the basin.
 const approaches=arms.map(a=>polar(a.bearing+step*.5,(inner+throat)*.5))
 function gateCost(e){
  const p=mid(e)
  if(norm(p)>throat+R*1.25)return 0
  return min(...approaches.map(t=>dist(t,p)))
 }
 return {assign,gateCost,W,basin,wet,arms,falls,flow,broken,shallow,carrying}
}
function generate(seed,options={}){
 const m=lib.make(-1,seed,recipe(seed,options))
 const bridges=m.links.filter(e=>e.water&&!e.ford&&!e.access)
 const without=graph(m.Z,m.links.filter(e=>!bridges.includes(e)))
 const distOff=m.starts.map(i=>walk(without,i)),changed=[],flips=[]
 for(const [i,p] of m.starts.entries()){
  const d=m.routes[i],q=distOff[i]
  for(let j=i+1;j<m.starts.length;j++){
   const a=m.starts[j]
   if(d[a]!==q[a])changed.push([i+1,j+1,d[a],q[a]])
  }
  const host=Math.floor(i/m.cfg.seats)
  const other=m.starts.filter((p,k)=>Math.floor(k/m.cfg.seats)!==host)
  const a=choose(other,p=>d[p]),b=choose(other,p=>q[p])
  if(d[a]<d[b]&&q[b]<q[a]&&q[a]<INF)flips.push([i+1,m.starts.indexOf(a)+1,m.starts.indexOf(b)+1])
 }
 return Object.assign(m,{distOff,changed,flips,bridges})
}
return {generate,recipe}
})()
if(typeof module!=='undefined')module.exports=Hydro49
