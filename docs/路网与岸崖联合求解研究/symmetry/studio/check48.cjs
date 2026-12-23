// Fixed design checks. One plan per input. No native paving or seed substitution.
const assert=require('node:assert/strict')
const {board:{cells,adj,walk,graph,INF,N},make,sq,coords}=require('./structure48.js')
const variants=[[{},{tiers:1},{order:3}],[{},{seats:2}],[{},{seats:2},{loops:1}],[{},{order:3},{lake:false}]]
function check(mode,seed,options){
 const {Z,starts,courts,links,paths,resources,routes,label,groups,disk,cfg}=make(mode,seed,options)
 const held=new Set()
 assert.equal(starts.length,cfg.order*cfg.seats)
 assert.equal(disk,127)
 for(const i of cells)for(const j of adj[i])assert.ok(Z[i]-Math.max(0,Z[j])<=1)
 for(const [h,p] of starts.entries()){
  const court=new Set(courts[h])
  assert.equal(court.size,800)
  const q=[p],seen=new Set(q)
  for(const i of q)for(const j of adj[i])if(court.has(j)&&!seen.has(j)){seen.add(j);q.push(j)}
  assert.equal(seen.size,800)
  assert.ok(starts.every(j=>routes[h][j]<INF))
  for(const i of court){assert.ok(!held.has(i)&&label[p]===label[i]);held.add(i)}
  for(const i of cells)if(sq(i,p)<=disk)assert.ok(court.has(i))
 }
 for(const part of groups)if(part.length>=96)assert.ok(routes[0][part[0]]<INF,'isolated '+coords(part[0]))
 const mines=new Set()
 for(const r of resources)for(const i of r.draw){
  assert.ok(!held.has(i)&&!mines.has(i)&&routes[0][i]<INF)
  mines.add(i)
 }
 for(const f of resources){
  let price=0
  for(const i of f.draw){
   const around=[...adj[i],i-2,i+2,i-2*N,i+2*N].filter(j=>mines.has(j)&&sq(i,j)<=2)
   price+=[0,1,3,4,6,7,8,10,11][around.length]*(f.kind?50:25)
  }
  assert.equal(price,f.value)
 }
 assert.equal(new Set(resources.filter(f=>f.owner!=null).map(f=>f.value)).size,1)
 for(const path of paths)for(let j=1;j<path.length;j++)assert.ok(adj[path[j-1]].includes(path[j]))
 if(mode===0){
  const n=starts.length,shared=resources.filter(f=>f.role==='邻接富矿')
  assert.equal(shared.length,n)
  for(const [j,f] of shared.entries()){
   const rank=routes.map((d,k)=>[Math.min(...f.draw.map(i=>d[i])),k]).sort((a,b)=>a[0]-b[0])
   assert.deepEqual(new Set(rank.slice(0,2).map(p=>p[1])),new Set([j,(j+n-1)%n]))
  }
 }
 if(mode===1&&starts.length===6){
  assert.equal(links.filter(e=>e.water).length,2)
  const g=graph(Z,links.filter(e=>!e.road)),d=walk(g,starts[0])
  assert.ok(d[starts[5]]<INF&&d[starts[5]]>routes[0][starts[5]])
  assert.equal(d[starts[3]],routes[0][starts[3]])
 }
 if(mode===2){
  assert.equal(paths.length,cfg.loops)
  for(const path of paths){assert.equal(path[0],path.at(-1));assert.ok(path.every(i=>Z[i]===Z[path[0]]))}
  if(cfg.loops===2)assert.notEqual(Z[paths[0][0]],Z[paths[1][0]])
 }
 if(mode===3){
  assert.equal(new Set(starts.filter(i=>!Z[i]).map(i=>label[i])).size,cfg.order)
  assert.equal(starts.filter(i=>Z[i]===1).length,cfg.order)
  if(cfg.lake)for(const level of [0,1])assert.ok(cells.some(i=>Z[i]===level&&adj[i].some(j=>Z[j]<0)))
 }
 console.log(mode,seed,JSON.stringify(options),starts.length,held.size,resources[0].value)
}
for(const [i,list] of variants.entries())for(const opts of list)check(i,48,opts)
if(process.argv.includes('--sample'))for(let seed=1;seed<=6;seed++)for(let i=0;i<4;i++)check(i,seed,{})
