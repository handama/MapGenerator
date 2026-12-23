// Run from MapGenerator. These tests exercise only the independent HTML diagram.
const fs=require('node:fs'),assert=require('node:assert/strict')
const html=fs.readFileSync('docs/路网与岸崖联合求解研究/symmetry/choices/shapes.html','utf8')
const src=html.slice(html.indexOf('<script>')+8,html.indexOf('let selected='))
const {makeDesign,N,L,ix,geometry,mix,gap}=Function(src+';return {makeDesign,N,L,ix,geometry,mix,gap}')()
function reachesSea(cells){
  const start=ix([0,0])
  if(cells[start])return false
  const seen=new Uint8Array(N*N),pending=[start]
  seen[start]=1
  while(pending.length){
    const i=pending.pop(),x=i%N
    if(!x||x===N-1||i<N||i>=N*N-N)return true
    for(const j of [i-1,i+1,i-N,i+N]){
      if(!seen[j]&&!cells[j]){seen[j]=1;pending.push(j)}
    }
  }
  return false
}
let cases=0,changes=0,drift=0,points=0,sa=0,segments=0,empty=0,inlets=0

for(const seed of [41,17,31])for(const family of [0,1,2])for(const n of [0,-1,-2,-3,2,3,4,5,6,7,8]){
 for(const center of seed!==41?['auto']:['river','road','ridge','mixed','lagoon','sound','split','none']){
  const d=makeDesign(seed,n,family,center,3)
  const zero=d.elaborate(0),detail=d.elaborate(seed===41?.92:.64)
  const a=zero.final,b=detail.final
  assert.deepEqual(a,d.base)
  const {transform}=geometry(n)
  if(!d.roads.length){empty++;console.log({seed,n,family,center})}
  if(d.center==='sound'){
    assert(reachesSea(a)&&reachesSea(b),[seed,family,n,center].join('/'))
    inlets++
  }
  if(d.center==='road')assert(d.roads.some(p=>p.some(q=>gap([0,0],q)<1e-8)),[family,n,center].join('/'))
  for(const p of d.roads)for(let j=1;j<p.length;j++){
    const [x,y]=p[j-1],[u,v]=p[j]
    const desc=JSON.stringify({seed,n,center,family,p,j})
    assert(Math.abs(Math.abs(x-u)-Math.abs(y-v))<1e-9 && Math.abs(x-u)>1e-8,desc)
    assert(a[ix(p[j-1])]&&a[ix(p[j])],desc)
    segments++
    for(let k=0;k<=800;k++){
      const q=mix(p[j-1],p[j],k/800)
      if(q.some(x=>Math.abs(x)>.999))continue
      assert.equal(a[ix(q)],b[ix(q)]);points++
    }
  }
  for(let i=0;i<N*N;i++){
    if(a[i]!==b[i])changes++
    assert.equal(a[i]===0,zero.depth[i]<0)
    assert.equal(b[i]===0,detail.depth[i]<0)
    assert.equal(b[i]||1,detail.land[i])
    if(n<=2||n===4){
      sa++
      const q=transform([i%N/L-1,Math.floor(i/N)/L-1],1)
      if(a[i]!==a[ix(q)] && ++drift<6)console.log({n,family,center,i,q})
    }
  }
  cases++
 }
}
assert.equal(drift,0)
assert.equal(empty,0)
assert(changes>0)
console.log({cases,changes,drift,points,sa,segments,empty,inlets})
// On the published four-way example distinguish a crossing between different
// land masses from a minor detour over one bank. Ignore cliff passability here.
const sound=makeDesign(17,4,2,'auto',3),surface=sound.elaborate(.64).final
assert.equal(sound.center,'sound')
const land=new Int32Array(N*N)
let label=0
for(let i=0;i<land.length;i++){
  if(!surface[i]||land[i])continue
  const pending=[i]
  land[i]=++label
  while(pending.length){
    const v=pending.pop()
    for(const w of [v-N,v+N,v-1,v+1]){
      if(!surface[w]||land[w]||Math.abs(v%N-w%N)>1)continue
      land[w]=label;pending.push(w)
    }
  }
}
const links=[],nodes=new Set()
for(const path of sound.roads){
  let last=null
  for(let j=1;j<path.length;j++)for(let k=0;k<=800;k++){
    const i=ix(mix(path[j-1],path[j],k/800))
    if(!land[i])continue
    if(last!==null&&land[last]!==land[i]){
      links.push([land[last],land[i],[last%N,Math.floor(last/N)],[i%N,Math.floor(i/N)]])
      nodes.add(land[last]);nodes.add(land[i])
    }
    last=i
  }
}
console.log('Seed 17, diagram sample indices, land components and crossings',JSON.stringify(links))
assert.equal(nodes.size,4)
assert.equal(links.length,4)
for(const id of nodes)assert.equal(links.filter(([a,b])=>a===id||b===id).length,2)
