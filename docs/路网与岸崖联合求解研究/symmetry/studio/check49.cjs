// node check49.cjs 24. Fixed inputs, one construction per sample.
'use strict'
const {generate}=require('./hydro49.js')
const {at,coords,board:{N,L,walk,graph,flood,cells,adj,INF}}=require('./structure48.js')
const assert=require('node:assert/strict')
function check(seed,options){
 const m=generate(seed,options)
 const {Z,plan:p,starts,resources,courts,links,cfg,bridges,distOff,routes}=m
 const {W}=p
 assert.equal(p.wet.groups.length,1,'multiple water bodies')
 assert.equal(p.flow.filter(g=>g.length).length,cfg.order)
 const high=flood(cells,i=>W[i]===1)
 for(const g of high.groups)assert.ok(g.some(i=>adj[i].some(t=>W[t]===0)),'upstream has no drop')
 assert.equal(high.groups.length,cfg.order,'merged or split headwaters')
 assert.equal(flood(cells,i=>W[i]===0).groups.length,1,'multiple sinks')
 const level=i=>Z[i]<0?W[i]:Z[i]
 for(const i of cells){
  assert.notEqual(Z[i]<0,W[i]<0)
  for(const j of adj[i])assert.ok(level(i)-level(j)<=1,'vertical skip')
 }
 const taken=new Set()
 for(const [k,a] of starts.entries()){
  const court=new Set(courts[k]),[x,y]=coords(a)
  assert.equal(court.size,800)
  const q=[a],seen=new Set(q)
  for(const i of q)for(const j of adj[i])if(!seen.has(j)&&court.has(j)){seen.add(j);q.push(j)}
  assert.equal(seen.size,800)
  for(const i of court){
   assert.ok(Z[a]===Z[i]&&!taken.has(i))
   const u=i%N+1,v=Math.floor(i/N)+1-4*Z[i]
   assert.ok(u>6&&u<2*(L-2)&&v>10&&v<2*(L-5)+3)
   taken.add(i)
  }
  for(let dx=-11;dx<=11;dx++)for(let dy=-11;dy<=11;dy++)
   if(dx*dx+dy*dy<=127)assert.ok(court.has(at(x+dx,y+dy)))
  assert.ok(starts.every(j=>routes[k][j]<INF))
 }
 const road=new Set()
 for(const path of m.paths)for(let j=1;j<path.length;j++){
  const i=path[j],d=Math.abs(i-path[j-1]),s=d===N+1?N-1:N+1
  assert.ok(d===N+1||d===N-1)
  for(const u of [i,path[j-1]])for(const v of [-s,0,s])road.add(u+v)
 }
 for(const r of resources){
  assert.ok(r.draw.length)
  for(const i of r.draw){
   assert.ok(!taken.has(i)&&!road.has(i)&&m.routes[0][i]<INF,'bad mineral cell')
   taken.add(i)
  }
 }
 assert.equal(new Set(resources.filter(e=>e.owner!=null).map(r=>r.value)).size,1)
 for(const e of [...links,...p.broken]){
  const d=(e.b-e.a)/e.cost
  assert.ok(Math.abs(d)===N+1||Math.abs(d)===N-1)
  if(!e.water){assert.equal(Math.abs(Z[e.a]-Z[e.b]),1);continue}
  assert.equal(Z[e.a],Z[e.b])
  assert.ok(e.road?e.cost<=32:e.cost<=28)
  if(e.ford)assert.ok(e.cost===3||e.cost===4)
  for(let i=1;i<e.cost;i++)assert.ok(W[e.a+i*d]>=0)
 }
 assert.ok(p.broken.every(e=>!links.includes(e)))
 const det=m.groups.filter(g=>g.length>=96&&routes[0][g[0]]===INF)
 if(options){
  assert.equal(bridges.length,2)
  assert.equal(p.broken.length,2)
  assert.ok(p.shallow.some(e=>e.w===0)&&p.shallow.some(e=>e.w===1))
  assert.ok(m.flips.some(([a,b,c])=>a===1&&b===6&&c===4))
  assert.equal(routes[0][starts[3]],distOff[0][starts[3]])
  const cut=walk(graph(Z,links.filter(e=>!bridges.includes(e)&&!e.ford)),starts[0])
  assert.ok(cut[starts[3]]>distOff[0][starts[3]])
  assert.ok(m.changed.length<15&&m.changed.length>0)
  assert.ok(starts.every(i=>distOff[0][i]<INF))
 }
 const sites=bridges.map(e=>[e.a,e.b].map(i=>coords(i).map(v=>v+L+1).join(':')).join('-')).join('/')
 return [seed,cfg.order,cfg.seats,cfg.turn,cfg.hub,cfg.source,cfg.roads,cfg.secondary,bridges.length,p.broken.length,p.shallow.length,m.changed.length,m.flips.length,det.map(g=>g.length).join('/'),sites].join(',')
}
console.log('seed,arms,seats,bend,hub,upstream,roads,secondary,bridges,broken,fords,changedPairs,changedNeighbours,unreached96,bridgePositions')
const example={order:2,seats:3,hub:'braid',turn:'hook',source:'fork',roads:'road',secondary:'cut'}
for(const [seed,opt] of [[48,example],...Array.from({length:+process.argv[2]||24},(_,i)=>[i+1])]){
 try{console.log(check(seed,opt))}catch(e){console.log(seed+',ERROR,'+e.message.split('\n')[0]+','+e.stack.split('\n').find(t=>t.includes('check49.cjs:')));process.exitCode=1}
}
