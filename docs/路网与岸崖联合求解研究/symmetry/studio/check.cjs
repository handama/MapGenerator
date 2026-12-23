// Run with node check.cjs [number of consecutive seeds]. No file output.
const assert=require('node:assert/strict')
const {generate,test}=require('./terrain.js')
const {cells,flood,XY,L,N,INF,gap,adj,ix,dist}=require('./engine.js')
// Reprice the finished diagram independently. Offsets are native X,Y,
// including diagonal contact and mixed ore, never the pillar itself.
function checkValue(m){
 const ore=new Set(m.resources.flatMap(r=>r.draw)),frames=[0,0,1,3,4,6,7,8,10,11]
 const homes=[],outer=m.home.map(()=>0)
 let middle=0
 for(const r of m.resources){
  let price=0
  for(const i of r.draw){
   let n=0
   for(let x=-1;x<=1;x++)for(let y=-1;y<=1;y++){
    const j=i+x*(N+1)+y*(N-1)
    if(ore.has(j)&&dist(i,j)<=2.01)n++
   }
   price+=frames[n]*(r.kind?50:25)
  }
  assert.ok(price>0)
  assert.equal(price,r.value)
  if(r.owner!=null)homes[r.owner]=price
  else if(r.kind)middle+=price
  else outer[r.team]+=price
 }
 assert.deepEqual(m.budget.homes,homes)
 assert.deepEqual(m.budget.outer,outer)
 assert.equal(m.budget.middle,middle)
 assert.equal(m.budget.outside,outer.reduce((s,v)=>s+v,middle))
 if(middle)assert.ok(middle>=homes.reduce((s,v)=>s+v,0)/homes.length)
 for(const [i,v] of homes.entries()){
  const gold=outer[Math.floor(i/m.seats)]/m.seats
  const share=(gold+middle/homes.length)/v
  assert.equal(m.budget.shares[i],share)
  if(m.realized&2)assert.ok(gold>=.6*v,'外围不足 '+i)
  if(m.realized)assert.ok(share>=.6&&share<=2,'家外比例 '+i+' '+share)
 }
}
const ridge={seed:13,kind:0,land:1,wet:1,roads:0,seats:1}
const twin={seed:45,kind:2,land:6,wet:2,roads:2,seats:3}
const lake={seed:39,kind:4,land:1,wet:4,roads:0,seats:2}
const opts=Array.from({length:Number(process.argv[2]??12)},(_,i)=>({seed:i+1}))
opts.push({seed:2897459987,kind:3},ridge,twin,{seed:10,roads:6},lake)
if(process.argv.includes('--atlas'))for(let seed=1;seed<=27;seed++)
 opts.push({seed,...(seed<=9?{wet:8}:seed<=18?{land:8}:{wet:9}),economy:3})
if(process.argv.includes('--islands')){
 for(const wet of [10,11,12])for(let seed=1;seed<=18;seed++)
  opts.push({seed,wet,economy:3})
 opts.push({wet:10,seed:11,economy:1},{wet:10,seed:10,economy:2})
}
for(let seed=3054707716;seed<=3054707724;seed++)opts.push({seed})
const plans=[0,0,0,0],outcomes=[0,0,0,0]
let maxSpan=0,maxError=0,maxMineGap=0,exact=0,tri=0,minLead=Infinity
let comparison=null
for(const economy of [0,1,2,3])opts.push({seed:3054707723,economy})
for(const opt of opts){
 try{
  const m=generate(opt)
  assert.equal(m.starts.length,m.n*m.seats)
  assert.equal(new Set(m.starts).size,m.starts.length)
  assert.ok(test(m).ok)
  if(m.islands){
   const {label}=flood(cells,i=>m.z[i]>=0)
   const off=m.links.flatMap((e,k)=>e.water?[k]:[])
   const changed=test(m,0,m.seats,off).change
   for(let a=0;a<m.starts.length;a++)for(let b=a+1;b<m.starts.length;b++){
    const together=m.wet===10||m.wet===12&&Math.floor(a/m.seats)===Math.floor(b/m.seats)
    assert.equal(label[m.starts[a]]===label[m.starts[b]],together,'出生岛归属')
    assert.equal(!changed.some(([i,j,,d])=>i===a+1&&j===b+1&&d===INF),together,'去桥后通行')
   }
  }
  // A highland may deliberately have no mine. Never create contested ore
  // there to fulfil an unrelated coverage metric.
  plans[m.economy]++;outcomes[m.realized]++
  assert.equal(m.realized,m.economy,'请求的矿区分布未兑现')
  const extra=m.resources.filter(r=>r.owner==null),outer=extra.filter(r=>r.team!=null)
  const middle=extra.filter(r=>r.kind)
  assert.equal(m.realized&~m.economy,0)
  assert.equal(m.realized,(outer.length?2:0)|(middle.length?1:0))
  assert.equal(extra.length,outer.length+middle.length)
  assert.equal(m.pillars.reduce((a,b)=>a+b,0),outer.length)
  assert.equal(outer.length%m.n,0)
  assert.ok(middle.every(r=>r.pillar==null&&r.team==null))
  for(let k=0;k<m.n;k++)assert.equal(outer.filter(r=>r.kind===0&&r.team===k).length,outer.length/m.n)
  checkValue(m)
  for(const i of cells)if(m.z[i]>=0){
   for(const j of [...adj[i],i-2,i+2,i-2*N,i+2*N]){
    if(!XY[j]||dist(i,j)>2.01)continue
    const h=m.z[j]>=0?m.z[j]:m.waterLevel[j]
    assert.ok(Math.abs(m.z[i]-h)<=1,'跨级 '+i+' '+j)
   }
  }
  const used=new Set(m.links.flatMap(e=>[e.a,e.b]))
  for(const r of outer){
   assert.ok(m.pillars[r.pillar]&&!used.has(r.pillar)&&!m.road[r.pillar])
   assert.ok(r.draw.some(i=>adj[i].includes(r.pillar)))
   assert.ok(m.routes.every(d=>d[r.pillar]===INF))
   used.add(r.pillar)
   const lead=Math.min(...r.steps.filter((_,k)=>k!==r.team))-r.steps[r.team]
   minLead=Math.min(lead,minLead)
   assert.ok(lead>=5)
   for(const i of r.draw){
    const time=m.home.map((team,k)=>Math.min(...team.map((_,j)=>m.routes[k*m.seats+j][i])))
    assert.ok(time.every((v,k)=>k===r.team||v>=time[r.team]+Math.max(5,time[r.team]/5)))
   }
  }
  for(const [k,court] of m.courts.entries()){
   const a=m.starts[k]
   assert.equal(court.length,m.baseSize)
   for(const i of court){
    assert.ok(!used.has(i)&&m.z[i]===m.z[a]&&m.label[i]===m.label[a])
    used.add(i)
   }
   for(let x=-5;x<=5;x++)for(let y=-5;y<=5;y++)if(x*x+y*y<=25){
    const i=a+x*(N+1)+y*(N-1)
    assert.ok(court.includes(i)&&dist(i,a)<=Math.sqrt(50)+1e-6)
   }
  }
  const near=[]
  for(const r of m.resources){
   for(const i of r.draw){
    assert.ok(m.routes[0][i]<INF&&!m.road[i]&&!used.has(i))
    used.add(i)
   }
   if(r.owner!=null){
    assert.equal(r.draw.length,64)
    assert.equal(r.kind,0)
    assert.ok(r.draw.every(i=>m.label[i]===m.label[m.starts[r.owner]]))
    near[r.owner]=Math.min(...r.draw.map(i=>m.routes[r.owner][i]))
   }
  }
  assert.equal(near.length,m.starts.length)
  maxMineGap=Math.max(maxMineGap,Math.max(...near)-Math.min(...near))
  assert.ok(Math.max(...near)-Math.min(...near)<=2,'近矿步差 '+near)
  if(m.roads){
   assert.ok(m.lines.length,'缺少公路')
   if(m.n===3){
    tri++
    assert.equal(m.lines.length%3,0,'三方通道没有成组')
   }else{
    exact++
    const network=new Set(m.lines.flat())
    for(const e of m.links)if(e.road)for(let j=1;j<e.cost;j++)network.add(e.a+j*(e.b-e.a)/e.cost)
    for(const i of network)for(let k=1;k<m.n;k++)assert.ok(network.has(ix(m.geo.transform(XY[i],k))),'公路缺少对应 '+i)
   }
  }
  if(m.seed===3054707723&&opt.economy!=null){
   assert.equal(m.realized,opt.economy)
   const data=[m.z,m.lines,m.starts,m.courts,m.links,m.resources.slice(0,m.starts.length).map(r=>r.draw)]
   if(comparison)assert.deepEqual(data,comparison)
   comparison=data
   if(opt.economy&2){
    assert.ok(outer.every(r=>m.z[r.at]===3))
    assert.equal(m.unused.length,0)
   }
  }
  for(let k=1;k<m.n;k++)m.home[0].forEach((i,j)=>{
   const mate=m.home[k][j]
   assert.equal(m.z[i],m.z[mate])
   maxError=Math.max(maxError,L*gap(XY[mate],m.geo.transform(XY[i],k)))
  })
  const deckCells=new Set()
  for(const {a,b,cost,water} of m.links){
   const step=Math.abs((b-a)/cost)
   assert.ok(step===N-1||step===N+1)
   if(water){
    assert.ok(cost<30&&m.z[a]===m.z[b])
    maxSpan=Math.max(maxSpan,cost)
    for(let j=1;j<cost;j++){
     const i=a+(b-a)*j/cost
     assert.ok(m.z[i]<0&&!deckCells.has(i),'桥面冲突 '+i)
     deckCells.add(i)
    }
   }else assert.equal(Math.abs(m.z[a]-m.z[b]),1)
  }
  if(opt===ridge){
   const areas=flood(cells,i=>m.z[i]>0).groups
   assert.ok(areas.some(g=>g.some(i=>XY[i][0]<-.75)&&g.some(i=>XY[i][0]>.75)))
  }
  if(opt===lake){
   // All four sectors must reach the interior by a crossing, even
   // when the channel varies in width. A single pair is insufficient.
   const bridges=m.links.filter(e=>e.water&&[e.a,e.b].some(i=>gap(XY[i],[0,0])<.35))
   const sectors=new Set(bridges.map(({a,b})=>Math.round(Math.atan2(XY[a][1]+XY[b][1],XY[a][0]+XY[b][0])*2/Math.PI+.5)))
   assert.equal(sectors.size,4)
   assert.equal(middle.length,4)
   for(let t=0;t<4;t++)assert.equal(middle.filter(r=>r.steps[t]<=Math.min(...r.steps)+10).length,2)
  }
  if(opt===twin){
   const bridges=m.links.flatMap((e,k)=>e.road&&e.water?[k]:[])
   assert.equal(bridges.length,2)
   assert.ok(m.lines.every(line=>bridges.some(k=>line.includes(m.links[k].a))))
   const closed=test(m,0,m.seats,bridges)
   assert.ok(closed.change.length>0&&closed.change.length<m.starts.length*(m.starts.length-1)/2)
   console.log('关闭公路桥，变化的玩家对及前后步数',closed.change)
  }
 }catch(e){console.error(opt);throw e}
}
console.log({cases:opts.length,maxSpan,maxError,maxMineGap,exact,tri,plans,outcomes,minLead})
