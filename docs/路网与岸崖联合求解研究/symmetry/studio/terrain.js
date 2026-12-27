// Constructive sketch grammar. The symmetry group acts on strokes, not on pre-cut player districts.
const TerrainLab=(function makeLab(board){
'use strict'
const {geometry,frame,polar,along,plus,mix,times,field,band,harmonics,randomStream,clearance,choose,flood,gap,ix,SIZE,
 XY,L,N,dist,cells,adj,walk,graph,INF}=board??(typeof Studio==='undefined'?require('./engine.js'):Studio)
const PI=Math.PI,T=PI*2,S=Math.sin,C=Math.cos,abs=Math.abs
const range=n=>Array.from({length:n},(_,k)=>k)
const pick=(r,a)=>a[Math.floor(r()*a.length)]
const names=[
 ['开阔地','沿边抬升','并脊','合围山体','切谷','向内伸岬','层状台地','散列山群','高台开谷'],
 ['无水','海湾','分段水道','贯穿河','湖群','外海','环流','汇流','分流绕洲','断续环水','大岛屿','群岛','组队岛屿'],
 ['无公路','单干线','双干线','交叉干线','折线公路','多折干线','联络路网'],
 ['保留主形','延伸支脊','凿入谷地','连接山体','复合生长'],
 ['保留主水系','山间积水','分汊入谷','水中留岛','沿水削岸'],
 ['仅出生矿','中路富矿','外围金矿','中路与外围']]
function settings(opts){
 const seed=opts.seed>>>0,r=randomStream(seed,'top-level')
 const k=pick(r,[0,-1,-2,-3,2,2,2,2,3,4,0,2]),kind=opts.kind??k
 const geo=geometry(kind),n=geo.count
 const relief=randomStream(seed,'relief-mode')(),channel=randomStream(seed,'channel-mode')()
 const land=opts.land??(relief<1/4?8:pick(randomStream(seed,'mountains'),[0,1,1,2,2,3,3,4,4,5,5,6,6,7]))
 const wet=opts.wet??(channel<.1?8:channel<.18?9:pick(randomStream(seed,'water'),land?[0,0,1,1,2,2,3,4,5,6,7]:[1,2,3,5,6,7]))
 const roadDraw=pick(randomStream(seed,'roads'),wet===2?[1,2,2,2,3]:[0,0,0,1,1,2,3,4])
 const roads=opts.roads??(roadDraw&&wet!==2?pick(randomStream(seed,'network'),[roadDraw,roadDraw,5,6]):roadDraw)
 const seats=Math.min(Math.floor(8/n),opts.seats??pick(randomStream(seed,'party'),wet>=11?[2,2,3,4]:[1,1,2,2,3,4]))
 const orient=pick(r,[0,PI/4,PI/2,-PI/4,PI/4,PI*r()])
 const axis=geo.mirror?geo.angle-PI/2:orient
 const growth=land?(opts.growth??pick(randomStream(seed,'branching'),[0,0,1,2,3,4,4])):0
 const hydro=wet?(opts.hydro??pick(randomStream(seed,'tributaries'),wet>=10?[0,0,1,4]:[0,0,0,1,1,2,2,3,3,4])):0
 const economy=opts.economy??pick(randomStream(seed,'economy'),[3,3,2,1,2,3,0,1])
 return {seed,kind,geo,n,land,wet,roads,seats,axis,growth,hydro,economy}
}
// Build the coast from overlapping lobes. Lobes in the same ownership
// group grow together. Only competing groups require a navigable strait.
function archipelago(m,river,strokes,broad,bump,waterNoise){
 const {geo,seed,n,seats,axis,wet}=m,r=randomStream(seed,'island partition')
 const single=wet===10,split=wet===11,parties=single?1:split?n*seats:n
 const hosts=range(parties).map(()=>field()),sites=[]
 const arc=T/n,spin=axis+(geo.mirror?0:(r()-.5)*arc*.55)
 const spread=arc*(.65+.22*r()),inlet=.061+.031*r()
 const root=geo.mirror?frame(axis,0,(r()-.5)*.26):[0,0]
 const hub=!single&&(parties<4||r()<.62),inner=hub?.28+.08*r():.08
 const seas=harmonics(randomStream(seed,'tides'),geo,3,10,true)
 const add=(id,points,width,repeats=true)=>{
  for(let k=0;k<(repeats?n:1);k++){
   const pts=points.map(p=>geo.transform(p,k)),owner=id(k)
   band(owner,pts,width,.5)
   strokes.push({layer:'isles',pts,width})
  }
 }
 const orbit=(j,k)=>single?0:split?k*seats+j:k
 const angles=range(seats).map(j=>spin+((j+.5)/seats-.5)*spread+(r()-.5)*spread*.25/seats)
 const anchor=angles.map(a=>polar(a,split?.65+.16*r():.54+.19*r()))
 // A single island needs an uninterrupted interior. On separate islands
 // the same interior can form a neutral landfall or be left as open sea.
 if(single||hub){
  const centre=single?hosts[0]:field()
  if(!single)hosts.push(centre)
  const d=single?.54+.1*r():inner
  add(()=>centre,[root],d,false)
  const heading=spin+PI*(r()-.5)
  add(()=>centre,[root,plus(root,polar(heading,d*.94))],d*.55)
 }
 for(let j=0;j<seats;j++){
  const a=angles[j],at=anchor[j],host=k=>hosts[orbit(j,k)]
  const radius=single?.32+.1*r():split?.36+.07*r():.40+.09*r()
  const bend=(r()-.5)*.25
  const from=single?root:polar(a,hub?.48:split?.51:.28)
  add(host,[from,plus(mix(from,at,.62),polar(a+PI/2,bend)),at],[radius*.71,radius*.86,radius])
  const tip=plus(at,polar(a+PI*(r()-.5),radius*.69))
  add(host,[at,tip],[radius*.67,radius*.51])
  if(j&&!split)add(host,[anchor[j-1],polar((angles[j-1]+a)/2,.58+bend),at],radius*.8)
  sites.push(at)
 }
 if(split&&!hub){
  // A chain of neutral landings can also follow the seam between
  // neighbouring teams, keeping the waters in the middle open.
  const count=geo.mirror?2:n
  const base=geo.mirror?axis+PI/2:spin+arc/2
  const offset=.23+.09*r(),size=.29+.07*r()
  for(let k=0;k<count;k++){
   const seam=field(),a=base+k*T/count
   hosts.push(seam)
   add(()=>seam,[polar(a,offset),polar(a,offset+.14)],[size,size*.81],false)
  }
 }
 // Satellite islands can be clipped by the edge of the map. Keep them
 // distinct from the main field even when the two shores grow close.
 const count=single?1+Math.floor(2*r()):r()<.52?1:0
 for(let j=0;j<count;j++){
  const a=spin+arc*(j?.46:-.41)+(r()-.5)*.32
  const dir=polar(a,1),reach=(.89+.16*r())/Math.max(...dir.map(abs))
  const at=times(dir,reach),sat=range(n).map(()=>field()),radius=.13+.12*r()
  hosts.push(...sat)
  add(k=>sat[k],[at,plus(at,polar(a+PI/2,radius*.92))],[radius,radius*.66])
 }
 for(const i of cells){
  let first=-Infinity,second=-Infinity
  for(const host of hosts){
   const v=host[i]
   if(v>first){second=first;first=v}else if(v>second)second=v
  }
  const rim=.047*broad[i]+.046*seas[i]+.018*bump[i]
  const coast=first+rim,strait=(first-second)*.5-inlet+.012*waterNoise[i]
  river[i]=-Math.min(coast,strait)
 }
 m.islandSites=sites
}
function compose(opts){
 const m=settings(opts),{seed,geo,n,axis,land,wet}=m
 const stream=s=>randomStream(seed,s)
 const p=(u,v)=>frame(axis,u,v)
 const ridge=field(),peaks=field(),valley=field(),river=field(),isles=field()
 const broad=harmonics(stream('broad'),geo,4,15,true),bump=harmonics(stream('grain'),geo,13,15,false)
 const waterNoise=harmonics(stream('waterNoise'),geo,6,15,true)
 const stones=harmonics(stream('rockNoise'),geo,8,15,true)
 const strokes=[],spines=[]
 // Union first, then derive levels on the whole continuous envelope. No symmetry-axis seam.
 function stroke(layer,curve,width,repeat=true){
  const out=({ridge,peaks,valley,river,isles})[layer]
  if(layer==='ridge')spines.push(curve)
  const copies=(layer==='river'||layer==='isles')?(opts.waterOrder||n):n
  for(let k=0;k<(repeat?copies:1);k++){
   const pts=curve.map(a=>geo.transform(a,k*(n/copies)))
   band(out,pts,width,.4)
   strokes.push({layer,pts,width})
  }
 }
 const curve=(f,w,layer='ridge',repeat=true)=>stroke(layer,along(38,f),typeof w==='function'?along(38,w):w,repeat)
 const r=stream('relief-strokes'),phase=T*r(),sign=r()>.5?1:-1
 const side=geo.mirror?sign:1
 const height=.11+.2*r(),freq=PI*(1.1+1.3*r()),delta=.16+.25*r(),spread=.25+.22*r()
 const alongEdge=(t)=>p(1.62*t,side*(1.01+height*S(freq*t)+.09*S(phase+5*t)))
 if(land===1){
  // Each arm runs along an outer edge. The arms overlap at their common root.
  curve(alongEdge,t=>.58+.135*C(t*PI)+.09*S(phase+t*6))
  const lip=.38+r()*.24
  curve(t=>p(.08*t,side*(.86-lip*t)),t=>.18+.07*C(t*4),'peaks')
 }
 if(land===2||land===4){
  const length=.6+.85*r(),origin=.13+.49*r()
  const anchor=r()>.5
  const main=t=>p(origin+.24*C(phase+3.8*t)+(1-t)*.2,(t-.44)*length*1.64)
  curve(main,t=>.14+delta*.5+.115*C(t*5+1))
  if(land===4){
   curve(t=>p((geo.mirror?0:.12)*S(6*t),3*t-1.5),t=>.125+.076*C(t*8+phase),'valley')
  }else if(anchor){
   const a=main(.3)
   curve(t=>mix(a,p(-.14,-.63),t),t=>.195+.04*S(t*5))
  }
 }
 if(land===3||land===7){
  const span=land===3?.26:.65
  const a=span*(.36+r()),b=(r()-.5)*(land===3?.6:1.34),phi=T*r()
  const count=land===3?1:2+Math.floor(r()*3)
  for(let j=0;j<count;j++){
   const at=j?p(r()*.98,r()*1.75-.87):p(a,b),len=(.19+.26*r())*(land===3?1.28:.8),turn=phi+j*1.83
   const size=(land===3?.29:.146)+.09*r()
   curve(t=>plus(at,frame(turn,(2*t-1)*len,.125*S(4*t))),t=>size*(1+.24*C(7*t)))
  }
  if(land===3&&r()<.65)curve(t=>p(.27*t-.04,.16*S(t*4)),.14,'valley')
 }
 if(land===5){
  const beta=.1+r()*.63
  const stem=t=>p(1.54-1.45*t,side*(beta-.95*t+height*S(t*6)))
  curve(stem,t=>.19+.105*C(t*5)+.13*(1-t))
  const a=stem(.45)
  curve(t=>mix(a,p(.38,side*1.3),t),t=>.18+.055*S(t*5))
 }
 if(land===6){
  // Terraces with several different hosts. A shelf can span multiple fronts.
  const rot=axis+(r()>.5?PI/2:0)
  for(let j=0;j<2;j++){
   const v=j?.67:.08,w=j?.26:.235
   curve(t=>frame(rot,t*3-1.5,v+height*S(freq*t*2+phase+j)),t=>w+.073*C(6*t+j))
  }
 }
 if(land===8){
  // Start with one upland. Valleys share a floor but may end inside
  // the massif or cut through its rim. No partition along the mirror.
  const at=geo.mirror?p(0,(r()-.5)*.48):[0,0]
  const radius=.83+.36*r(),depth=.15+.17*r()
  curve(t=>plus(at,p((t-.5)*.65,.08*S(PI*t))),t=>radius-.12*S(t*PI))
  stroke('valley',[at],depth,false)
  const branches=1+Math.floor(r()*Math.min(3,1+m.seats))
  for(let j=0;j<branches;j++){
   const theta=axis+((j+.28+.44*r())/branches-.5)*T/n
   const reach=radius*(.64+.74*r()),bend=(r()-.5)*.52
   const lip=.07+.09*r(),tip=.04+r()*.125
   curve(t=>plus(at,frame(theta,reach*t,bend*S(PI*t))),t=>lip+(tip-lip)*t,'valley')
  }
 }
 if(land&&land!==1&&r()<.55){
  const tip=p(.16+r()*.62,(r()-.5)*1.12)
  curve(t=>mix(tip,p(.93,side*.87),t),t=>.093+.075*t,'peaks')
 }
 // Derive an attachment from an existing spine, including spines born in earlier operations.
 // Endpoints may belong to different copies of the same feature. The union has no team boundary.
 const branch=stream('branches')
 function grow(action){
  const host=pick(branch,spines),j=1+Math.floor(branch()*(host.length-2)),a=host[j]
  const tangent=Math.atan2(host[j+1][1]-host[j-1][1],host[j+1][0]-host[j-1][0])
  const dir=tangent+(branch()<.5?-1:1)*(1.01+branch())
  const w=.115+.15*branch(),bend=(branch()-.5)*.44
  const point=plus(a,polar(dir,.34+.53*branch()))
  if(action===2){
   // Notch the side of a mountain, keeping its main spine continuous where possible.
   const lip=mix(a,point,.12+branch()*.28)
   curve(t=>plus(mix(lip,point,t),polar(dir+PI/2,bend*S(t*PI))),t=>w*(.23+t*.67),'valley')
  }else{
   const b=action===3?geo.transform(pick(branch,pick(branch,spines)),1):point
   const normal=Math.atan2(b[1]-a[1],b[0]-a[0])+PI/2
   curve(t=>plus(mix(a,b,t),polar(normal,bend*S(t*PI))),t=>w*(action===3?1-.42*S(PI*t):1.28-.65*t))
  }
 }
 if(m.growth===4){
  const count=2+Math.floor(branch()*3)
  for(let i=0;i<count;i++)grow(pick(branch,i?[1,2,2,3]:[1,3]))
 }else if(m.growth)grow(m.growth)
 const w=stream('hydro-strokes'),sway=.08+.26*w(),shift=w()*T,lean=w()-.5
 const turn=pick(w,[0,0,PI/2,PI/4,-PI/4])
 const flow=(u,v)=>frame(axis+turn,u,v)
 const riverWidth=.045+w()*.055
 if(wet===1||wet===5){
  const angle=wet===1?axis:axis+turn
  const start=wet===1?(geo.mirror?.04:.29)+w()*(geo.mirror?.58:.35):.63+w()*.22
  const coast=land===1&&wet===1?-side:side
  const bay=t=>frame(angle,lean*t+.12*S(4*t+shift),coast*(start+(1.5-start)*t))
  curve(bay,t=>(.125+.09*wider(t)+t*.42)*Math.sqrt(2/n),'river')
  if(wet===1&&w()<.7)curve(t=>mix(bay(.23),p(.71,coast*.42),t),t=>.15-.1*t,'river')
 }
 function wider(t){return C(5*t+shift)*.65+.5}
 if(wet===2&&(opts.waterOrder||n)===2&&(opts.scale??100)>=45){
  const mouths=Math.floor(stream('reach-endings')()*3)
  const heading=geo.mirror?axis+PI/2:axis,gap=.22+.04*w(),radius=.09
  const pad=radius+12/(opts.scale??100),origin=frame(heading,0,gap)
  function extent(sign,open){
   const dir=polar(heading,sign)
   let edge=2
   for(let i=0;i<2;i++)if(abs(dir[i])>1e-8)
    edge=Math.min(edge,(Math.sign(dir[i])-origin[i])/dir[i])
   return open?edge+pad:Math.max(.18,edge-pad-.15*w())
  }
  const left=extent(-1,mouths===2),right=extent(1,mouths>=1)
  curve(t=>plus(origin,frame(heading,(left+right)*t-left,.18*sway*S(t*PI)*S(2*PI*t+shift))),
   t=>radius*(1+.26*S(7*t+shift)),'river')
 }else if(wet===2||wet===4){
  const offset=.23+.27*w(),limit=wet===2?1:2+Math.floor(w()*2)
  const scale=wet===4?Math.sqrt(4/(limit*n)):Math.sqrt(2/n)
  const reach=geo.mirror?axis:pick(w,[-PI/4,PI/4,axis])
  for(let j=0;j<limit;j++){
   const v=j?w()*1.7-.85:offset,u=j?.15+.75*w():wet===2?.37+.22*w():lean*.64
   const len=scale*(wet===2?.45+w()*.23:.12+.16*w())
   const width=scale*(wet===2?.084+.058*w():.105+w()*.122)
   const angle=wet===2?reach:axis+T*w()
   const at=frame(wet===2?reach:axis,u,v)
   curve(t=>plus(at,frame(angle,(2*t-1)*len,.1*S(t*5+shift))),t=>width*(1+.37*S(t*7+shift)),'river')
  }
 }
 if(wet===3||wet===7){
  const trunk=t=>flow(1.64*t-1.45,lean*.5+sway*S(t*7+shift))
  curve(trunk,t=>riverWidth*(1+.29*C(shift+t*9)),'river')
  if(wet===7){
   const root=trunk(.48+w()*.24),to=flow(-.5+lean,side*1.53)
   curve(t=>plus(mix(root,to,t),flow(sway*S(PI*t),0)),t=>riverWidth*(.95-.45*t),'river')
  }
 }
 if(wet===6){
  const rx=.45+.2*w(),ry=.28+.2*w()
  curve(t=>p(rx*C(T*t),ry*S(T*t)+.09*C(T*t*3)),t=>.074+.04*C(T*t*3+shift),'river')
 }
 if(wet===8){
  // Share a curved centreline between the floodplain and the bar.
  // The bar ends before the water narrows again. Its ends need not
  // coincide with road crossings or with a change in elevation.
  const length=.36+.32*w(),width=(.12+.08*w())*Math.sqrt(2/n)
  const offset=geo.mirror?(w()-.5)*.48:0
  const centreline=u=>p(u,offset+sway*(geo.mirror?C(4*u):S(4*u))*.55)
  const reach=n>2?1.55:1.6
  const arm=t=>n>2?t*reach:(2*t-1)*reach
  const half=u=>width*(1+.23*C(6*u+shift))
  curve(t=>centreline(arm(t)),t=>half(arm(t))+.115-.16*Math.min(1,Math.max(0,(abs(arm(t))-length)/.43)),'river')
  curve(t=>centreline(arm(t)*length/reach),t=>half(arm(t)*length/reach),'isles')
 }
 if(wet===9){
  // Interrupted water belt. The spaces between successive arcs are
  // land approaches to the interior, independent of any new bridges.
  const count=1+Math.floor(w()*Math.min(3,m.seats+1)),span=T/(count*n)
  const radius=.42+.21*w(),phase=geo.mirror?axis-PI/2:axis+shift
  for(let j=0;j<count;j++){
   const aperture=.48+.3*w(),depth=.055+.046*w(),slope=(w()-.5)*.18
   const angle=t=>phase+span*(j+.5+(t-.5)*aperture)
   curve(t=>polar(angle(t),radius+slope*(2*t-1)+.054*S(t*PI)),t=>depth*(1-.33*C(T*t)),'river')
  }
 }
 if(wet>=10)archipelago(m,river,strokes,broad,bump,waterNoise)
 // Water extensions and hollows choose their hosts from the already combined fields.
 if(m.hydro){
  const q=stream('water-relations'),aim=p(q()*.9,q()*1.8-.9)
  const pool=cells.filter(i=>Math.max(...XY[i].map(abs))<.87)
  const locate=score=>XY[choose(pool,i=>score(i)+gap(XY[i],aim)*.17)]
  const raised=i=>Math.min(Math.max(ridge[i],peaks[i]),-valley[i])
  if(m.hydro===1){
   const at=locate(i=>Math.max(-.24,river[i])*2-Math.min(.31,Math.max(-.3,raised(i))))
   const az=PI*q(),len=.065+q()*.1
   curve(t=>plus(at,frame(az,len*(2*t-1),.064*S(t*5))),t=>.072+.029*S(PI*t),'river')
  }else if(m.hydro===2){
   const head=locate(i=>abs(river[i]+.38)+Math.max(0,raised(i)))
   const mouth=locate(i=>abs(river[i]-.04)*3+gap(head,XY[i]))
   const mid=mix(head,mouth,.5),normal=polar(Math.atan2(head[1]-mid[1],head[0]-mid[0])+PI/2,(q()-.5)*.37)
   curve(t=>plus(mix(head,mouth,t),times(normal,S(PI*t))),t=>.04+.046*t,'river')
  }else if(m.hydro===3){
   const at=locate(i=>-Math.min(.235,river[i])*3)
   const width=Math.min(.125,Math.max(.045,river[ix(at)]*.59))
   stroke('isles',[at],width)
  }else{
   // Follow the actual channel to form a lower shelf before computing any contour.
   const width=.06+.12*q()
   for(const i of cells)valley[i]=Math.max(valley[i],river[i]+width+.022*stones[i])
  }
 }
 const z=new Int8Array(SIZE).fill(-1),sideId=new Int8Array(SIZE)
 const levels=land===1?3:land===0?0:land===8?pick(r,[2,3]):pick(r,[1,2,2,3])
 const lo=land===1?.176:.119+spread*.12
 for(const i of cells){
  let [x,y]=XY[i],a=Math.atan2(y,x)-axis
  sideId[i]=(Math.round(a*n/T)+n*2)%n
  const grain=.032*broad[i]+.015*bump[i]
  const bank=river[i]+(wet>=10?.011*waterNoise[i]+.01*bump[i]:.029*waterNoise[i]+.011*bump[i])
  const sea=wet===5?Math.hypot(x,y)-.96+.087*waterNoise[i]+.012*bump[i]:-4
  if(Math.max(bank,sea)>0&&isles[i]+grain<0)continue
  const uplift=land===1?Math.max(0,peaks[i]+grain):0
  const h=Math.min(Math.max(ridge[i],peaks[i]*1.32)+uplift,-valley[i])+grain
  let step=h>0?1:0
  if(step&&levels>1&&h+.023*stones[i]>lo)step++
  if(step===2&&levels>2&&h+.028*stones[i]>2*lo)step++
  z[i]=step
 }
 // Keep a landing on each shore and scale the terrace count by the
 // amount of room left for a court, its ore and the surrounding shelf.
 if(m.islandSites){
  const depth=clearance(Int8Array.from(z,v=>Math.min(v,0)))
  for(const g of flood(cells,i=>z[i]>=0).groups){
   const tiers=Math.floor(Math.sqrt(g.length/(baseSize+nearSize)))
   for(const i of g)z[i]=Math.min(z[i],Math.max(0,tiers-1),Math.floor(depth[i]/2))
  }
 }
 // Remove small edge crumbs. This is a planning diagram only, no tile output.
 for(const f of flood(cells,(i,j)=>j===undefined||z[i]===z[j]).groups){
  if(f.length>=34)continue
  const hist=[0,0,0,0,0]
  for(const i of f)for(const j of adj[i])if(z[i]!==z[j])hist[z[j]+1]++
  const to=hist.indexOf(Math.max(...hist))-1
  for(const i of f)z[i]=to
 }
 // A terrace is supported by the interior of the terrace immediately below.
 // Include corner contacts. Narrow ledges are allowed, skipping a level is not.
 const waterLevel=new Int8Array(SIZE).fill(-1)
 for(const basin of flood(cells,i=>z[i]<0).groups){
  let level=3
  for(const i of basin){
   if(adj[i].length<4)level=0
   for(const j of touching[i])if(z[j]>=0)level=Math.min(level,z[j])
  }
  for(const i of basin)waterLevel[i]=level
 }
 for(let level=2;level<=3;level++)for(const i of cells)if(z[i]>=level){
  for(const j of touching[i])if((z[j]<0?waterLevel[j]:z[j])<level-1){z[i]=level-1;break}
 }
 // Re-evaluate caps after nesting. Do not erase a thin shelf supporting
 // a larger summit or merge it into the lower terrace.
 for(let level=3;level>=2;level--){
  for(const g of flood(cells,i=>z[i]>=level).groups)if(g.length<34)
   for(const i of g)z[i]=level-1
 }
 if(m.islandSites){
  m.islands=flood(cells,i=>z[i]>=0)
  m.islands.main=choose(range(m.islands.groups.length),k=>-m.islands.groups[k].length)
 }
 return Object.assign(m,{z,waterLevel,side:sideId,strokes,clear:clearance(z),opts})
}

const touching=adj.map((list,i)=>{
 const around=list.slice()
 for(const d of [-2,2,-2*N,2*N])if(XY[i+d]&&dist(i,i+d)<2.01)around.push(i+d)
 return around
})
const snap=p=>{const i=ix(p);return i%2===0?i:i%N===N-1?i-1:i+1}

function highways(m){
 const {roads,seed,z,geo,n}=m,rand=randomStream(seed,'roads-corridor')
 if(!roads)return {lines:[],links:[],road:new Uint8Array(SIZE)}
 const base=rand()<.5?1:-1,span=22+Math.floor(rand()*19)
 const elbow=roads===5?34+Math.floor(rand()*32):L
 const folds=roads===5?[elbow,N-1-elbow]:roads===4?[L]:[]
 const lateral=7+Math.floor(rand()*12)
 function lane(slope,off,turns=[],lo=0,hi=N-1){
  const paths=[]
  for(let x=Math.max(0,lo);x<=Math.min(hi,N-1);x++){
   let projection=x-L
   for(const [j,k] of turns.entries())projection+=(j%2?2:-2)*(Math.max(0,x-k)-Math.max(0,L-k))
   const y=L+slope*projection+2*off
   if(y<0||y>=N)continue
   if(!paths.length||paths.at(-1).at(-1)%N!==x-1)paths.push([])
   paths.at(-1).push(x+y*N)
  }
  return paths
 }
 // 120 degrees does not preserve the two buildable axes. Rotate junctions and
 // then connect each pair by orthogonal legs in native coordinates.
 function legs(a,b,reverse){
  const pieces=Math.ceil(dist(a,b)/50),path=[a]
  for(let part=1;part<=pieces;part++){
   const end=part===pieces?b:snap(mix(XY[a],XY[b],part/pieces))
   const leg=corner(path.at(-1),end,part%2?reverse:!reverse)
   if(!leg.length)return []
   path.push(...leg.slice(1))
  }
  return path
 }
 function corner(a,b,reverse){
  const x=b%N-a%N,y=(b/N|0)-(a/N|0),u=(x+y)/2,v=(y-x)/2
  const steps=[[u,N+1],[v,N-1]]
  if(reverse)steps.reverse()
  const path=[a]
  for(const [len,d] of steps)for(let i=0;i<abs(len);i++){
   const next=path.at(-1)+Math.sign(len)*d
   if(!adj[path.at(-1)].includes(next))return []
   path.push(next)
  }
  return path
 }
 function evaluate(sign,a){
  const paths=[],seen=new Set(),extent=span-a,slope=base*sign
  const add=pathsIn=>{
   for(const p of pathsIn){
    if(p.length<7)continue
    const orbit=range(n).map(k=>p.map(i=>snap(geo.transform(XY[i],k))))
    const key=q=>[Math.min(q[0],q.at(-1)),Math.max(q[0],q.at(-1)),q[q.length>>1]].join(',')
    if(seen.has(key(p)))continue
    for(const q of orbit)seen.add(key(q))
    paths.push(orbit)
   }
  }
  if(n===3){
   const ring=roads===2||roads===6,arms=roads!==2,inner=ring?extent/100:.0
   const angle=m.axis+a*PI/90
   const nodes=r=>range(n).map(k=>snap(geo.transform(polar(angle,r),k)))
   const hub=nodes(inner),rim=nodes(.92)
   if(arms)paths.push(hub.map((i,k)=>legs(i,rim[k],sign<0)))
   if(ring){
    const mid=nodes(roads===2?.61:inner)
    paths.push(mid.map((i,k)=>legs(i,mid[(k+1)%n],sign>0)))
   }
   if(roads===3)paths.push(hub.map((i,k)=>legs(i,nodes(-.87)[k],sign>0)))
  }else{
   if(roads===2||roads===6){
    for(const d of [-extent,extent])add(lane(slope,d))
    if(roads===6)for(const off of [-lateral,lateral]){
     const mid=L+slope*off
     add(lane(-slope,off,[],mid-extent,mid+extent))
    }
   }else{
    const off=roads===3||roads===1&&geo.count===2&&!geo.mirror?0:a
    add(lane(slope,off,folds))
    if(roads===3)add(lane(-slope,0))
   }
  }
  const lines=[],links=[],road=new Uint8Array(SIZE),decks=new Set(),known=new Set()
  let penalty=0,crossings=0
  function section(p,lo,hi){
   const run=[p[lo]],gates=[]
   let last=lo
   for(let i=lo+1;i<=hi;i++)if(z[p[i]]>=0){
    const a=run.at(-1),b=p[i],cost=i-last,d=abs(b-a)/cost
    if(cost>1&&(cost>=30||z[a]!==z[b]||d!==N-1&&d!==N+1))return null
    if(cost>1||z[a]!==z[b])gates.push({a,b,water:cost>1,cost,road:true})
    run.push(b);last=i
   }
   return {run,gates}
  }
  function commit(path){
   const part=section(path,0,path.length-1)
   if(!part||part.run.length<7)return
   let fresh=false
   for(let i=1;i<path.length;i++)if(!known.has(Math.min(path[i-1],path[i])*SIZE+Math.max(path[i-1],path[i])))fresh=true
   if(!fresh)return
   for(let i=1;i<path.length;i++)known.add(Math.min(path[i-1],path[i])*SIZE+Math.max(path[i-1],path[i]))
   lines.push(part.run)
   for(const i of part.run)road[i]=1
   if(part.gates.some(e=>e.water))crossings++
   for(const e of part.gates){
    const key=Math.min(e.a,e.b)*SIZE+Math.max(e.a,e.b)
    if(decks.has(key))continue
    decks.add(key);links.push(e);penalty+=e.water?.37*(e.cost-1):.5
   }
  }
  // A crossing needs solid ground. Find conflicts between simultaneous
  // copies as well as earlier roads, then split the whole orbit at those
  // water spans. A duplicate traversal of the same deck is harmless.
  const deckCells=new Map()
  function corridor(sections){
   if(sections.some(p=>p.filter(i=>z[i]>=0).length<7))return
   const blocked=new Set(),local=new Map()
   for(const p of sections){
    let a=0
    for(let b=1;b<p.length;b++)if(z[p[b]]>=0){
     if(b>a+1){
      const key=Math.min(p[a],p[b])*SIZE+Math.max(p[a],p[b])
      for(let t=a+1;t<b;t++){
       const existing=deckCells.get(p[t]),other=local.get(p[t])
       if(existing!=null&&existing!==key)blocked.add(key)
       if(other!=null&&other!==key){blocked.add(key);blocked.add(other)}
       local.set(p[t],key)
      }
     }
     a=b
    }
   }
   function accept(paths){
    if(paths.some(p=>p.filter(i=>z[i]>=0).length<7))return
    for(const path of paths){
     commit(path)
     for(const i of path)if(z[i]<0)deckCells.set(i,local.get(i))
    }
   }
   if(!blocked.size){accept(sections);return}
   penalty+=30*blocked.size
   // The rotated three-arm paths can have different numbers of cells.
   // Keep only complete copies in that case.
   const len=sections[0].length
   if(sections.some(p=>p.length!==len))return
   let left=0,last=0
   for(let j=1;j<len;j++){
    if(sections.some(p=>z[p[j]]<0))continue
    let split=false
    for(const p of sections)for(let t=last+1;t<j;t++)
     if(z[p[t]]<0&&blocked.has(local.get(p[t])))split=true
    if(split){
     accept(sections.map(p=>p.slice(left,last+1)))
     left=j
    }
    last=j
   }
   accept(sections.map(p=>p.slice(left)))
  }
  // On a lattice symmetry, break every copy at the same place if any copy
  // cannot span its water. Different shoreline details can move the abutments.
  for(const group of paths){
   const len=Math.min(...group.map(p=>p.length))-1
   const at=(p,j)=>Math.round((p.length-1)*j/len)
   if(len<6){penalty+=60;continue}
   let start=-1,prev=-1
   const finish=()=>{
    if(start<0||prev-start<6)return
    const sections=group.map(p=>p.slice(at(p,start),at(p,prev)+1))
    corridor(sections)
   }
   for(let j=0;j<=len;j++){
    if(!group.every(p=>z[p[at(p,j)]]>=0))continue
    if(prev>=0&&(j>prev+1||n===3)&&group.some(p=>!section(p,at(p,prev),at(p,j)))){
     finish();start=-1;penalty+=30+j-prev
    }
    if(start<0)start=j
    prev=j
   }
   finish()
  }
  // Prefer continuous copies whose actual crossings have a matching role.
  for(const e of links)for(let k=1;k<n;k++){
   const middle=m.geo.transform(mix(XY[e.a],XY[e.b],.5),k)
   if(!links.some(f=>f.water===e.water&&gap(middle,mix(XY[f.a],XY[f.b],.5))<.1))penalty+=e.water?5:1
  }
  return {lines,links,road,cost:penalty-.1*known.size+abs(a)*.23-(m.wet===2?21*Math.min(crossings,2):0)}
 }
 const choices=[]
 for(const sign of [1,-1])for(const a of [0,-3,3,-6,6,-9,9]){
  if(a&&n!==3&&(roads===3||roads===1&&!geo.mirror&&n===2))continue
  choices.push(evaluate(sign,a))
 }
 const plan=choose(choices,v=>v.lines.length?v.cost:Infinity)||choices[0]
 return {lines:plan.lines,road:plan.road,links:plan.links}
}
function passages(m){
 const {z,clear}=m,{road,lines,links}=highways(m)
 const {label,groups}=flood(cells,(i,j)=>z[i]>=0&&(j==null||z[i]===z[j]))
 const cuts=new Map(),parents=range(groups.length)
 function root(i){while(i!==parents[i]){parents[i]=parents[parents[i]];i=parents[i]}return i}
 const join=(a,b)=>{parents[root(label[a])]=root(label[b])}
 for(const e of links)join(e.a,e.b)
 for(const a of cells)if(z[a]>=0)for(const b of adj[a])if(b>a){
  const d=b-a
  let j=b,n=1
  while(z[j]<0&&n<29&&adj[j].includes(j+d)){j+=d;n++}
  if(z[j]<0||label[a]===label[j]&&n===1)continue
  if(n===1?abs(z[a]-z[j])!==1:z[a]!==z[j])continue
  if(!adj[a].includes(a-d)||!adj[j].includes(j+d)||label[a-d]!==label[a]||label[j+d]!==label[j])continue
  if(n>1&&label[a]===label[j]&&n<5)continue
  const x=label[a],y=label[j],key=Math.min(x,y)*SIZE+Math.max(x,y)
  if(!cuts.has(key))cuts.set(key,[])
  const width=clear[a-d]+clear[j+d]
  cuts.get(key).push({a,b:j,cost:n,water:n>1,score:n-width*1.4})
 }
 const rooms=Array.from(cuts.values())
 const byType=new Map()
 const signature=e=>(e.water?16:0)+4*Math.min(z[e.a],z[e.b])+Math.max(z[e.a],z[e.b])
 for(const list of rooms)for(const e of list){
  const id=signature(e)
  if(!byType.has(id))byType.set(id,[])
  byType.get(id).push(e)
 }
 const size=e=>Math.min(groups[label[e.a]].length,groups[label[e.b]].length)
 const intersects=e=>links.some(f=>{
  if(Math.min(dist(e.a,f.a),dist(e.a,f.b),dist(e.b,f.a),dist(e.b,f.b))<7)return true
  if(!e.water||!f.water)return false
  if(gap(mix(XY[e.a],XY[e.b],.5),mix(XY[f.a],XY[f.b],.5))*L<14)return true
  const cross=(a,b,p)=>(XY[b][0]-XY[a][0])*(XY[p][1]-XY[a][1])-(XY[b][1]-XY[a][1])*(XY[p][0]-XY[a][0])
  return cross(e.a,e.b,f.a)*cross(e.a,e.b,f.b)<0&&cross(f.a,f.b,e.a)*cross(f.a,f.b,e.b)<0
 })
 // Keep approaches on corresponding sides of the same escarpment. Road
 // crossings can be matched by ordinary entrances on a different shoreline.
 function echo(e){
  const type=signature(e)
  for(let k=1;k<m.n;k++){
   const a=m.geo.transform(XY[e.a],k),b=m.geo.transform(XY[e.b],k)
   // A wider channel can move both abutments along the same crossing.
   // Preserve its direction and midpoint, with no extra lateral slack.
   const drift=f=>{
    const p=XY[f.a],q=XY[f.b]
    const ends=Math.min(Math.max(gap(p,a),gap(q,b)),Math.max(gap(p,b),gap(q,a)))
    if(!e.water||Math.abs((p[0]-q[0])*(a[1]-b[1])-(p[1]-q[1])*(a[0]-b[0]))>1e-8)return L*ends
    return L*gap(mix(p,q,.5),mix(a,b,.5))
   }
   if(links.some(f=>signature(f)===type&&(drift(f)<=9||e.water&&
    gap(mix(XY[f.a],XY[f.b],.5),mix(a,b,.5))*L<14)))continue
   const mate=choose(byType.get(type)||[],f=>{
    const d=drift(f)
    return d>9||intersects(f)?Infinity:d+.1*f.score
   })
   if(mate){links.push(mate);join(mate.a,mate.b)}
  }
 }
 for(const e of links.slice())echo(e)
 // Neighbouring heights nominate an interval. First join components, then allow long alternative approaches.
 rooms.sort((a,b)=>Math.min(...a.map(e=>e.cost))-Math.min(...b.map(e=>e.cost))||size(b[0])-size(a[0]))
 for(const group of rooms){
  const e=group[0]
  if(root(label[e.a])===root(label[e.b])||size(e)<36)continue
  const use=choose(group,f=>{
   if(intersects(f))return Infinity
   const approach=z[f.a]<=z[f.b]?f.a:f.b
   const offset=L*gap(XY[approach],m.geo.transform(XY[approach],1))
   // A single opening serving both sides should be approached on the axis.
   const axisCost=offset<9?offset/9:0
   return f.score+.02*dist(f.a,e.a)+axisCost
  })
  if(use){links.push(use);join(use.a,use.b);echo(use)}
 }
 const more=randomStream(m.seed,'approaches')
 // A bridge to the same connected shore has to cut a real detour.
 const seen=new Int32Array(SIZE),depth=new Int16Array(SIZE)
 let visit=0
 function minorDetour({a,b,cost}){
  const q=[a];seen[a]=++visit;depth[a]=0
  for(let j=0;j<q.length;j++){
   const v=q[j]
   if(depth[v]>=cost*1.5+8)break
   for(const u of adj[v])if(label[u]===label[a]&&seen[u]!==visit){
    if(u===b)return true
    seen[u]=visit;depth[u]=depth[v]+1;q.push(u)
   }
  }
  return false
 }
 for(const list of rooms){
  if(size(list[0])<200)continue
  const pair=list[0],a=label[pair.a],b=label[pair.b]
  const old=links.filter(e=>label[e.a]===a&&label[e.b]===b||label[e.a]===b&&label[e.b]===a)
  const desired=1+Math.floor(list.length/115+more()*.81)
  // Two adjacent openings feeding the same saddle give just one approach.
  // Count separated access points, so a long ridge can have a usable flank.
  const approaches=[]
  const separate=(e,f)=>Math.min(dist(e.a,f.a),dist(e.a,f.b))>=32
  for(const e of old)if(e.road||e.water||approaches.every(f=>separate(e,f)))approaches.push(e)
  for(let k=approaches.length;k<Math.min(desired,4);k++){
   const sep=e=>Math.min(120,...old.map(f=>Math.min(dist(e.a,f.a),dist(e.a,f.b))))
   const e=choose(list,o=>(sep(o)<32||intersects(o)||a===b&&minorDetour(o))?Infinity:o.score-.25*sep(o))
   if(!e)break
   const before=links.length
   links.push(e);join(e.a,e.b);echo(e)
   for(const f of links.slice(before))if(label[f.a]===a&&label[f.b]===b||label[f.a]===b&&label[f.b]===a){
    if(f!==e&&old.every(u=>separate(f,u))&&separate(f,e))k++
    old.push(f)
   }
  }
 }
 const sizeBy=new Map()
 for(let j=0;j<groups.length;j++){const id=root(j);sizeBy.set(id,(sizeBy.get(id)||0)+groups[j].length)}
 const main=choose(Array.from(sizeBy.keys()),i=>-sizeBy.get(i))
 const land=cells.filter(i=>z[i]>=0&&root(label[i])===main)
 return Object.assign(m,{road,lines,links,label,groups,main,landCells:land,cuts})
}
// Half of the sketch's build allowance is a clear disk in native X,Y.
const coreRadius=5,coreOffsets=[]
for(let u=-coreRadius;u<=coreRadius;u++)for(let v=-coreRadius;v<=coreRadius;v++)
 if(u*u+v*v<=coreRadius*coreRadius)coreOffsets.push(u*(N+1)+v*(N-1))
const baseSize=2*coreOffsets.length,nearSize=64
// MapGenOre::SmoothData and ScenarioRules::MineralFrame count the full
// native 3x3, including the centre and deposits of the other mineral type.
const frames=[0,0,1,3,4,6,7,8,10,11]
function appraise(fields){
 const ore=new Uint8Array(SIZE)
 for(const r of fields)for(const i of r.draw)ore[i]=1
 for(const r of fields){
  let value=0
  for(const i of r.draw){
   let count=1
   for(const j of touching[i])count+=ore[j]
   value+=frames[count]*(r.kind?50:25)
  }
  r.value=value
 }
}
// Fields proposed for simultaneous allocation have a one-cell separation.
// Adding a tile changes its own value and the frames of its neighbours.
function prices(order,unit){
 const count=new Map(),prefix=[0]
 for(const i of order){
  let value=prefix.at(-1),total=1
  for(const j of touching[i])if(count.has(j)){
   const old=count.get(j)
   value+=unit*(frames[old+1]-frames[old]);count.set(j,old+1);total++
  }
  count.set(i,total);prefix.push(value+unit*frames[total])
 }
 return prefix
}
function allotValue(parts,limit){
 const supply=parts.map(p=>p.values.at(-1))
 let lo=0,hi=Math.floor(limit)+1
 while(hi-lo>1){
  const cap=(lo+hi)>>1
  if(supply.reduce((s,v)=>s+Math.min(v,cap),0)>limit)hi=cap
  else lo=cap
 }
 return parts.map(({order,values})=>{
  let n=order.length
  while(n&&values[n]>lo)n--
  return {draw:order.slice(0,n),value:values[n]}
 })
}
function allot(m){
 const {seed,z,clear,landCells:land,n,seats,geo,axis,links}=m
 const rnd=randomStream(seed,'seating'),angle=axis+(geo.mirror?0:(rnd()-.5)*1.05)
 const order=pick(rnd,[0,1,1,2,3])
 const home=[],all=[],anchors=[],resources=[]
 const blocked=new Uint8Array(SIZE)
 for(const {a,b} of links)blocked[a]=blocked[b]=1
 // Reserve enough same-platform capacity before choosing an orbit. The
 // court and its mine compete for space, but only ore excludes flat roads.
 const radius=Math.ceil(Math.sqrt((baseSize+nearSize)*2/PI))+2
 const capacity=land.filter(i=>clear[i]>=coreRadius+1&&coreOffsets.every(d=>!blocked[i+d]&&z[i+d]===z[i]&&
  abs((i+d)%N-i%N)<=coreRadius*2))
 const slots=[]
 for(let x=-radius;x<=radius;x++)for(let y=-radius;y<=radius;y++)
  if((x+y)%2===0&&x*x+y*y<=radius*radius)slots.push(x+y*N)
 const pad=capacity.filter(i=>{
  let free=0
  for(const d of slots)if(m.label[i+d]===m.label[i]&&!blocked[i+d]&&!m.road[i+d]&&abs((i+d)%N-i%N)<=radius)free++
  return free>=baseSize+nearSize
 })
 // A nearest-site map per elevation lets us evaluate the whole orbit together, including 120° turns.
 const sites=range(4).map(level=>{
  const nearest=new Int32Array(SIZE).fill(-1),queue=pad.filter(i=>z[i]===level)
  for(const i of queue)nearest[i]=i
  for(let j=0;j<queue.length;j++){
   const a=queue[j]
   for(const b of adj[a])if(nearest[b]===-1){nearest[b]=nearest[a];queue.push(b)}
  }
  return nearest
 })
 const hand=pick(rnd,[-1,1]),origin=(rnd()-.5)*.6
 const spacing=n>2?.25:.36
 const line=seats===1?[0]:seats===3?[-1,1,0]:seats===4?[-1.5,1.5,-.5,.5]:[-.68,.68]
 const stagger=.53+rnd()*.23
 // Locate a group of courts against real terrain. No face is assigned to one team in advance.
 for(let j=0;j<seats;j++){
  const t=line[j],across=order===2?.47+.28*(j%2):stagger+(j===2?hand*.19:0)
  const along=t*spacing+(geo.mirror?origin:0)
  const target=m.islandSites?.[j]??(order===3?polar(angle+along*1.22,.69):frame(angle,across,along))
  const preferHigh=order===0&&j===0
  let best=Infinity,group=null
  for(const i of pad){
   let cost=gap(XY[i],target)-(preferHigh?.09*z[i]:0)
   if(cost>=best)continue
   const candidates=[]
   for(let k=0;k<n;k++){
    const reflected=geo.transform(XY[i],k),a=k?sites[z[i]][snap(reflected)]:i
    if(m.islands){
     const id=m.islands.label[a]
     const shared=m.wet===10||m.wet===12&&j>0
     if(shared){
      const main=m.wet===10?m.islands.main:m.islands.label[anchors[0][k]]
      if(id!==main){cost=Infinity;break}
     }else if([...all,...candidates].some(b=>m.islands.label[b]===id)){cost=Infinity;break}
    }
    const sep=Math.min(30,...all.map(b=>dist(a,b)),...candidates.map(b=>dist(a,b)))
    if(sep<radius*2){cost=Infinity;break}
    cost+=(30-sep)*.08+gap(XY[a],reflected)*3+.035*Math.max(0,10-clear[a])/n
    if(cost>=best)break
    candidates.push(a)
   }
   if(cost<best){best=cost;group=candidates}
  }
  if(!group)throw Error('可用场地不足，无法分配全部出生点')
  all.push(...group)
  anchors.push(group)
 }
 for(let k=0;k<n;k++)home.push(anchors.map(a=>a[k]))
 const g=graph(z,links),starts=home.flat()
 let routes=starts.map(i=>walk(g,i))
 const claimed=new Int16Array(SIZE).fill(-1),occupied=blocked.slice(),courts=[]
 const nearOwner=new Int16Array(SIZE).fill(-1)
 for(const i of land){
  let best=INF
  for(let j=0;j<starts.length;j++)if(routes[j][i]<best){
   best=routes[j][i];nearOwner[i]=j
  }
 }
 // Grow a connected allotment around the disk, preferring the side away from
 // the mine. A flat road is buildable; a ramp, abutment or mineral is not.
 for(const [j,a] of starts.entries()){
  const core=coreOffsets.map(d=>a+d),court=core.slice(),edge=new Set()
  function expose(i){
   for(const k of adj[i])if(!occupied[k]&&claimed[k]<0&&z[k]===z[a]&&nearOwner[k]===j)edge.add(k)
  }
  for(const i of core)claimed[i]=j
  for(const i of core)expose(i)
  const aim=times(XY[a],1.19)
  while(court.length<baseSize&&edge.size){
   const i=choose(edge,k=>dist(k,a)-.4*L*gap(XY[k],aim))
   court.push(i);edge.delete(i);claimed[i]=j;expose(i)
  }
  if(court.length!==baseSize)throw Error('出生平台不足 '+(j+1)+' 号 '+court.length)
  for(const i of court)occupied[i]=1
  courts.push(court)
 }
 const field=land.filter(i=>!occupied[i]&&!m.road[i])
 const available=i=>!occupied[i]&&!m.road[i]
 function cluster(at,budget,allow){
  if(at==null||!available(at))return []
  const local=randomStream(seed,'deposit'+at),pool=[at],seen=new Set(pool),draw=[]
  while(pool.length&&draw.length<budget){
   const i=pool.splice(Math.floor(local()*pool.length),1)[0]
   draw.push(i)
   for(const k of adj[i])if(!seen.has(k)&&z[i]===z[k]&&available(k)&&allow(k)){seen.add(k);pool.push(k)}
  }
  return draw
 }
 function put(draw,kind,role,owner=null,extra={}){
  if(!draw.length)return
  for(const i of draw)occupied[i]=1
  resources.push({at:draw[0],kind,draw,role,owner,...extra})
 }
 // All players receive the same number and type of near cells. Prefer a
 // single field; if a road splits it, grow on both sides of the road.
 for(const [j,a] of starts.entries()){
  const aim=times(XY[a],1.19),d=routes[j]
  const local=field.filter(i=>nearOwner[i]===j&&m.label[i]===m.label[a]&&d[i]<=20)
  const draw=[]
  while(draw.length<nearSize){
   const at=choose(local,i=>!available(i)?Infinity:d[i]+.12*gap(XY[i],aim)*L-.25*Math.min(6,clear[i]))
   if(at==null)break
   const patch=cluster(at,nearSize-draw.length,k=>nearOwner[k]===j&&d[k]<=20)
   for(const i of patch)occupied[i]=1
   draw.push(...patch)
  }
  if(draw.length<nearSize)throw Error('近矿空间不足 '+(j+1)+' 号 '+draw.length)
  put(draw,0,'近矿',j)
 }
 const eligible=field.filter(i=>available(i)&&clear[i]>=2&&starts.every(a=>dist(i,a)>=17))
 const vacant=new Uint8Array(SIZE)
 for(const i of eligible)vacant[i]=1
 // Consider upper shelves independently, even when the foot of the
 // mountain already hosts a player. A summit also serves its parent ridge.
 const zones=[]
 const through=new Uint8Array(SIZE)
 for(const i of land)for(let a=0;a<starts.length;a++)for(let b=a+1;b<starts.length;b++){
  if(routes[a][i]+routes[b][i]===routes[a][starts[b]])through[i]=1
 }
 for(let level=3;level>0;level--){
  const {groups,label}=flood(land,i=>z[i]>=level&&routes[0][i]<INF)
  for(const [id,f] of groups.entries()){
   if(f.length<baseSize*2||starts.some(i=>label[i]===id)||!f.some(i=>vacant[i]))continue
   if(f.some(i=>through[i]&&clear[i]>=2))continue
   zones.push({label,id,cells:f,level})
  }
 }
 // Every member of a resource family has the same type. Compare
 // actual approach costs from corresponding players before choosing it.
 const candidateOffsets=[]
 for(let x=-5;x<=5;x++)for(let y=-5;y<=5;y++)if((x+y)%2===0&&x*x+y*y<=25)candidateOffsets.push(x+y*N)
 candidateOffsets.sort((a,b)=>dist(ix([0,0]),ix([0,0])+a)-dist(ix([0,0]),ix([0,0])+b))
 const tooClose=new Uint8Array(SIZE)
 function mask(at){
  const x=at%N,y=at/N|0
  for(let u=-14;u<=14;u++)for(let v=-14;v<=14;v++)if(u*u+v*v<=196&&x+u>=0&&x+u<N)tooClose[at+v*N+u]=1
 }
 for(const r of resources)mask(r.at)
 const open=i=>vacant[i]&&!tooClose[i]&&!occupied[i]
 function family(i){
  const targets=[i]
  let drift=0,lag=0
  for(let k=1;k<n;k++){
   const p=geo.transform(XY[i],k),base=snap(p)
   let mate
   for(const v of candidateOffsets){
    const j=base+v
    if(open(j)&&z[j]===z[i]&&gap(XY[j],p)<.06){mate=j;break}
   }
   if(mate==null)return null
   const same=targets.find(j=>dist(j,mate)<15)
   const b=same??mate
   if(same==null)targets.push(mate)
   drift+=gap(XY[b],p)*L
   for(let t=0;t<starts.length;t++)lag=Math.max(lag,abs(routes[t][i]-routes[(t+k*seats)%starts.length][b]))
  }
  if(targets.length!==1&&targets.length!==n)return null
  return {targets,drift,lag}
 }
 // A team reaches a site when its closest player gets there. Turn these
 // distances into catchments before choosing any non-home deposits.
 const arrivals=home.map((team,k)=>{
  const d=routes[k*seats].slice()
  for(let t=1;t<team.length;t++)for(const i of land)d[i]=Math.min(d[i],routes[k*seats+t][i])
  return d
 })
 const first=new Int32Array(SIZE),second=new Int32Array(SIZE),leader=new Int8Array(SIZE)
 const centre=L*N+L,homeRadius=starts.reduce((s,a)=>s+dist(a,centre),0)/starts.length
 const radiusOfOre=Math.ceil(Math.sqrt(nearSize/PI))
 for(const i of land){
  first[i]=second[i]=INF
  for(let k=0;k<n;k++){
   const d=arrivals[k][i]
   if(d<first[i]){second[i]=first[i];first[i]=d;leader[i]=k}
   else second[i]=Math.min(second[i],d)
  }
 }
 const margin=i=>second[i]-first[i]
 // On a ring or around a lake, a meeting point can lie well outside
 // the centre. Admit a seam if both contenders can reach it before
 // reaching one another's base. Compare the entire orbit below.
 const balanced=i=>{
  if(margin(i)>2*radiusOfOre)return false
  if(dist(i,centre)<=homeRadius*.8)return true
  const d=routes[nearOwner[i]]
  return home.some((team,k)=>k!==leader[i]&&arrivals[k][i]===second[i]&&
   team.some((a,j)=>routes[k*seats+j][i]===second[i]&&second[i]<=d[a]))
 }
 // A pillar blocks a real cell. Require a complete same-level neighbourhood
 // so the remaining ring gives walkers a bypass even beside a narrow pass.
 const flank=i=>margin(i)>=Math.max(2*radiusOfOre,first[i]/4)&&first[i]>=4*radiusOfOre&&dist(i,centre)>=homeRadius*.78
 const inset=i=>L-Math.max(abs(i%N-L),abs((i/N|0)-L))
 const newSite=i=>flank(i)&&inset(i)>=radiusOfOre&&touching[i].every(j=>available(j)&&z[j]===z[i])
 const pillars=new Uint8Array(SIZE)
 const high=new Uint8Array(SIZE)
 for(const zone of zones)for(const i of zone.cells)high[i]=Math.max(high[i],zone.level)
 // A reachable satellite with no settlement or through route benefits
 // from a destination. Compare it to mainland sites over a home radius.
 const terminal=new Uint8Array(SIZE)
 if(m.islands){
  const settled=new Set(starts.map(i=>m.islands.label[i]))
  for(const i of land)if(!settled.has(m.islands.label[i])&&!through[i])terminal[i]=1
 }
 const belt=homeRadius+randomStream(seed,'belt')()*(L-homeRadius)
 const sharedFront=n>2&&randomStream(seed,'fronts')()<.55
 function proposals(outer){
  const choices=[]
  const score=i=>{
   const radius=dist(i,centre)
   if(!outer)return abs(radius-(sharedFront?homeRadius*.56:0))+2*margin(i)+.28*second[i]-.8*Math.min(10,clear[i])
   const advantage=margin(i)/Math.max(1,second[i])
   return abs(first[i]-homeRadius)-homeRadius*advantage+.46*abs(radius-belt)+2*Math.max(0,3*radiusOfOre-inset(i))
    -Math.min(10,clear[i])*2-(high[i]*.8+terminal[i])*homeRadius
  }
  for(const i of eligible){
   if(!open(i)||(outer?leader[i]!==0||!newSite(i):!balanced(i)))continue
   const orbit=family(i)
   if(!orbit)continue
   const sites=orbit.targets
   if(outer?(sites.length!==n||sites.some((j,k)=>leader[j]!==k||!newSite(j))):!sites.every(balanced))continue
   // Keep the poorest member's approach and the spread in travel times
   // visible in the objective. Mirrored coordinates alone do not imply parity.
   const times=arrivals.map(d=>Math.min(...sites.map(j=>d[j])))
   if(!outer&&Math.max(...times)-Math.min(...times)>2*radiusOfOre)continue
   const value=Math.max(...sites.map(score))+orbit.drift+2*(Math.max(...times)-Math.min(...times))
    +.12*orbit.lag+homeRadius*Math.max(0,1-Math.min(...sites.map(j=>clear[j]))/radiusOfOre)
   choices.push({sites,value})
  }
  return choices.sort((a,b)=>a.value-b.value)
 }
 // Allocate value across complete orbits. Different shapes can have different
 // densities, even with the same number of cells. Leave a one-cell halo so
 // each marginal price remains exact when another field is added later.
 appraise(resources)
 const sum=items=>items.reduce((a,b)=>a+b,0)
 const homes=resources.map(r=>r.value),total=sum(homes),avg=total/starts.length
 const bySide=home.map((_,k)=>sum(homes.slice(k*seats,(k+1)*seats)))
 const budgetRoll=randomStream(seed,'richness')
 const target=Math.min((1.45+.5*budgetRoll())*total,2*Math.min(...homes)*starts.length)
 const halo=new Uint8Array(SIZE)
 function reserve(i){
  halo[i]=1
  for(const j of touching[i])halo[j]=1
 }
 for(const r of resources)for(const i of r.draw)reserve(i)
 function allocate(outer,limit){
  const lots=[],unit=outer?25:50
  let supply=0
  // Larger parties can share several deposits instead of a single solid slab.
  const portion=outer?Math.ceil(limit/Math.ceil(seats/2)):limit
  const cap=Math.ceil(portion/(unit*frames[5]))
  for(const {sites} of proposals(outer)){
   if(supply>=limit)break
   if(sites.some(i=>halo[i]||tooClose[i]))continue
   const parts=sites.map((site,k)=>{
    const permit=j=>!halo[j]&&clear[j]>0&&(outer?
      inset(j)>1&&leader[j]===k&&first[j]>=4*radiusOfOre&&margin(j)>=Math.max(radiusOfOre,first[j]/5)+2:
      margin(j)<=4*radiusOfOre&&sites.every(a=>a===site||dist(j,site)+2<dist(j,a)))
    const order=cluster(site,cap+Number(outer),permit).slice(Number(outer))
    return {site,order,values:prices(order,unit)}
   })
   // Clip all counterparts to the capacity of the smallest one.
   const common=Math.min(portion+unit*frames[9]*2,...parts.map(p=>p.values.at(-1)))
   if(common<avg/4)continue
   for(const p of parts){
    while(p.values.at(-1)>common){p.order.pop();p.values.pop()}
    mask(p.site);reserve(p.site)
    for(const i of p.order)reserve(i)
   }
   lots.push(parts)
   supply+=Math.min(...parts.map(p=>p.values.at(-1)))*(outer?1:parts.length)
  }
  const result=[]
  for(let k=0;k<(outer?n:1);k++){
   const parts=outer?lots.map(a=>a[k]):lots.flat()
   const patches=allotValue(parts,limit)
   patches.forEach((patch,j)=>result.push({...patch,team:k,site:parts[j].site}))
  }
  return result
 }
 let civic=null,realized=0,middle=0
 // Price the more constrained gold first. A missing peripheral orbit
 // leaves the whole budget available to public deposits if requested.
 const publicReserve=m.economy===3?Math.max(avg*1.12,total*(.31+.18*budgetRoll())):0
 if(m.economy&2){
  const patches=allocate(true,(target-publicReserve)/n)
  const enough=home.every((_,k)=>sum(patches.filter(p=>p.team===k).map(p=>p.value))>=.6*Math.max(...homes)*seats)
  if(enough){
   for(const p of patches)pillars[p.site]=1
   const finalGraph=graph(z,links,pillars),actual=starts.map(i=>walk(finalGraph,i))
   const byTeam=(k,at)=>Math.min(...home[k].map((_,t)=>actual[k*seats+t][at]))
   const safe=patches.every(({draw,team:k})=>draw.every(i=>home.every((_,other)=>
     k===other||byTeam(k,i)+Math.max(radiusOfOre,byTeam(k,i)/5)<=byTeam(other,i))))
   if(safe){
    routes=actual
    for(const {draw,team,site} of patches){
     put(draw,0,'外围金矿',null,{team,pillar:site})
     occupied[site]=1
    }
    realized|=2
    civic=patches[0].draw[0]
   }else pillars.fill(0)
  }
 }
 appraise(resources)
 const outer=home.map((_,k)=>sum(resources.filter(r=>r.team===k).map(r=>r.value)))
 if(m.economy&1){
  // Only the final footprints constrain the second allocation.
  halo.fill(0);tooClose.fill(0)
  for(const r of resources){
   mask(r.pillar??r.at)
   if(r.pillar!=null)reserve(r.pillar)
   for(const i of r.draw)reserve(i)
  }
  const patches=allocate(false,realized?publicReserve:target)
  const value=sum(patches.map(p=>p.value))
  if(value>=(realized?avg:Math.max(avg,.6*Math.max(...homes)*starts.length))){
   for(const patch of patches)put(patch.draw,1,dist(patch.site,centre)>homeRadius*.8?'交锋区富矿':'中路富矿')
   realized|=1;civic=patches[0].site;middle=value
  }
 }
 appraise(resources)
 const outside=sum(outer)+middle
 const shares=homes.map((h,j)=>(outer[Math.floor(j/seats)]/seats+middle/starts.length)/h)
 const budget={homes,bySide,total,outer,middle,outside,shares,target:m.economy?Math.round(target):0}
 // Keep intentionally unmined land visible for review. Do not reintroduce
 // a contested mine just to meet a coverage diagnostic.
 for(const r of resources)r.steps=home.map((team,k)=>
  Math.min(...team.map((_,j)=>Math.min(...r.draw.map(i=>routes[k*seats+j][i])))))
 const served=zone=>resources.some(r=>r.draw.some(i=>zone.label[i]===zone.id))
 return Object.assign(m,{home,starts,resources,budget,civic:civic??resources[0].at,realized,pillars,routes,courts,baseSize,coreRadius,unused:zones.filter(zone=>!served(zone)).map(zone=>zone.cells)})
}
function generate(opts){return allot(passages(compose(opts)))}
function test(m,a=0,b=m.seats,off=[],target=m.civic){
 const active=m.links.filter((_,i)=>!off.includes(i))
 const g=graph(m.z,active,m.pillars),s=m.starts[a],t=m.starts[b],p=walk(g,s,true),q=walk(g,t,true)
 const route=p.to(t),via=target==null?[]:p.to(target).concat(q.to(target).reverse().slice(1))
 const change=[]
 if(off.length)for(let j=0;j<m.starts.length;j++){
  const i=m.starts[j],now=walk(g,i)
  for(let k=j+1;k<m.starts.length;k++){
   const v=m.starts[k]
   if(m.routes[j][v]!==now[v])change.push([j+1,k+1,m.routes[j][v],now[v]])
  }
 }
 const da=target==null?INF:p.d[target],db=target==null?INF:q.d[target],length=p.d[t]
 return {route,via:da>=INF||db>=INF?[]:via,change,da,db,length,extra:da>=INF||db>=INF?INF:da+db-length,
  ok:m.starts.every(j=>p.d[j]<INF)}
}
return {generate,compose,test,names,settings,forBoard:makeLab,appraise,prices}
})()
if(typeof module!=='undefined')module.exports=TerrainLab
