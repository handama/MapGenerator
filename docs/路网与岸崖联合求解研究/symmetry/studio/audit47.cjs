// Read-only comparison of the published Studio plans with selected native dimensions.
// Run node audit47.cjs [--json]. Coordinates are Studio X,Y, NOT a generated YRM.
'use strict'
const {generate,test}=require('./terrain.js')
const {N,L,adj,cells,flood}=require('./engine.js')
const assert=require('node:assert/strict')
assert.equal(N,201)
const cases=[
 {seed:32},
 ...[[493,10],[493,0],[445,6],[79,6],[28,10],[113,0]].map(([seed,wet])=>({seed,wet,land:3,economy:3})),
 ...[[10,11,1],[10,10,2],[10,16,3],[11,1,3],[11,14,3],[11,5,3],[12,17,3],[12,6,3],[12,5,3]].map(([wet,seed,economy])=>({seed,wet,economy}))
]
const pos=i=>{const x=i%N,y=Math.floor(i/N);return [(x+y)/2,L+(y-x)/2]}
const side=d=>Math.abs(d)===N+1?N-1:N+1
function move(i,d,n){
 if(n<0)return move(i,-d,-n)
 while(n--){if(!adj[i]?.includes(i+d))return -1;i+=d}
 return i
}
function inspect(opts){
 const m=generate(opts),z=m.z
 assert.ok(test(m).ok)
 const {label:land,groups}=flood(cells,i=>z[i]>=0)
 const sea=flood(cells,i=>z[i]<0).groups.map(g=>{
  const inside=g.find(i=>local(i,m.waterLevel[i]))
  return {size:g.length,local:inside==null?null:pos(inside),edge:g.some(i=>adj[i].length<4)}
 }).sort((a,b)=>b.size-a.size)
 const islands=[...new Set(m.starts.map(i=>land[i]))].map(id=>({
  area:groups[id].length,players:m.starts.filter(i=>land[i]===id).length
 }))
 const plots=[]
 for(let i=m.seats;i<m.starts.length;i++){
  const [x,y]=pos(m.starts[i%m.seats]),at=pos(m.starts[i])
  const [u,v]=m.geo.transform([(x-y)/L,(x+y+1-2*L)/L],Math.floor(i/m.seats))
  const expected=[u+v,v-u].map(w=>Math.round(L-.5+w*L/2))
  if(expected.some((n,k)=>at[k]!==n))plots.push({player:i+1,at,expected})
 }
 const ores=new Set(m.resources.flatMap(r=>r.draw))
 // Illustrative 101 x 101 map only. Translate the Studio origin by (+1,+1).
 function local(i,level=z[i]){
  const [x,y]=pos(i),u=101+x-y,v=x+y-99-4*level
  return u>6&&u<196&&v>10&&v<193
 }
 const outOre=[...ores].filter(i=>!local(i)).map(pos)
 const outCourt=m.courts.flat().filter(i=>!local(i)).map(pos)
 const homes=m.starts.map(i=>{
  const [X,Y]=pos(i)
  function disk(area){
   const bad=[],mines=[],outside=[]
   for(let x=-8;x<=8;x++)for(let y=-8;y<=8;y++){
    if(x*x+y*y>Math.floor(area/(2*Math.PI)))continue
    const j=move(move(i,N+1,x),N-1,y)
    if(j<0||z[j]!==z[i])bad.push([X+x,Y+y])
    if(ores.has(j))mines.push(pos(j))
    if(j<0||!local(j))outside.push([X+x,Y+y])
   }
   return {bad,mines,outside}
  }
  return {at:pos(i),studio:disk(m.baseSize),native:disk(400)}
 })
 const oreLane=new Set(),short=[],close=[],windows=[]
 let legs=0
 for(const line of m.lines){
  let first=0
  while(first+1<line.length){
   const d=line[first+1]-line[first]
   if(!adj[line[first]].includes(line[first+1])){first++;continue}
   let last=first+1
   while(last+1<line.length&&line[last+1]-line[last]===d)last++
   const cuts=[]
   for(let j=first;j<last;j++){
    if(z[line[j]]!==z[line[j+1]])cuts.push(j)
    else if(j>first&&z[line[j-1]]===z[line[j]]){
     for(const sign of [-1,1]){
      const t=move(line[j],side(d),sign)
      if(z[t]===z[line[j]]&&ores.has(t))oreLane.add(t)
     }
    }
   }
   // Each crossing consumes five steps, even if adjacent landings can be shared.
   if(cuts.length){
    legs++
    const leg={from:pos(line[first]),to:pos(line[last]),steps:last-first,need:5*cuts.length,cuts:cuts.map(j=>pos(line[j]))}
    if(leg.need>leg.steps)short.push(leg)
    // Ordered five-step intervals must contain their original edge. Earliest end dominates.
    let end=first
    for(const j of cuts){
     const start=Math.max(end,j-4)
     if(start>j||start+5>last){windows.push(leg);break}
     end=start+5
    }
    for(let k=1;k<cuts.length;k++){
     const i=cuts[k-1],j=cuts[k]
     if(j-i<=2)close.push(line.slice(i,j+2).map(t=>[...pos(t),4*z[t]]))
    }
   }
   first=last
  }
 }
 const bridges=[],ramps=[],decks=new Map(),overlap=new Set()
 for(const [index,e] of m.links.entries()){
  const {a,b,cost}=e,d=(b-a)/cost
  assert.equal(move(a,d,cost),b)
  const item={index,from:pos(a),to:pos(b),road:!!e.road}
  function closeOne(){
   const {ok,change}=test(m,0,m.seats,[index])
   return {ok,change}
  }
  if(!e.water){
   assert.equal(Math.abs(z[a]-z[b]),1)
   // Count intervals that stay on the two intended dry levels and keep the two landings.
   let fits=0
   for(let shift=0;shift<=4;shift++){
    const strip=Array.from({length:6},(_,k)=>z[move(a,d,k-shift)])
    if(strip[0]===z[a]&&strip[5]===z[b]&&strip.every(v=>v===z[a]||v===z[b]))fits++
   }
   ramps.push({...item,fits,...(!fits?{off:closeOne()}:{})})
   continue
  }
  const shore=[],drops=new Set()
  // Island survey at the original anchors, before recentering or pulling back either bank.
  const apron=[]
  if(m.islands&&land[a]!==land[b]){
   for(const [origin,step] of [[a,-d],[b,d]])for(let j=2;j<=6;j++)for(const lane of [-1,0,1]){
    const t=move(move(origin,step,j),side(d),lane)
    if(t<0||land[t]!==land[origin])apron.push(t<0?null:pos(t))
   }
  }
  for(let j=1;j<cost;j++){
   const t=move(a,d,j)
   assert.ok(z[t]<0)
   drops.add(4*(z[a]-m.waterLevel[t]))
   for(const s of [-1,0,1]){
    const u=move(t,side(d),s)
    if(u<0||z[u]>=0){shore.push(u<0?null:pos(u));continue}
    if(decks.has(u))overlap.add(u)
    decks.set(u,bridges.length)
   }
  }
  const height=[...drops]
  bridges.push({...item,steps:cost,drops:height,shore,apron,between:!!m.islands&&land[a]!==land[b],
   ...((cost===29||height[0]===4&&cost<4)?{off:closeOne()}:{})})
 }
 const count=(list,fn)=>list.filter(fn).length
 const {homes:values,outer,middle}=m.budget
 const economy={values,outer,middle,realized:m.realized}
 const summary={
  seed:opts.seed,wet:opts.wet??'auto',players:homes.length,legs,short:short.length,windows:windows.length,
  close:close.length,ramps:ramps.length,noStrip:count(ramps,r=>!r.fits),noStripRoad:count(ramps,r=>!r.fits&&r.road),
  bridges:bridges.length,sideDry:count(bridges,b=>b.shore.length),overlap:overlap.size,
  nonRoad29:count(bridges,b=>!b.road&&b.steps===29),mixed:count(bridges,b=>b.drops.length!==1||![0,4].includes(b.drops[0])),
  oreLane:oreLane.size,ore162:count(homes,h=>h.studio.mines.length),ore400:count(homes,h=>h.native.mines.length),
  relief400:count(homes,h=>h.native.bad.length),outOre:outOre.length,outCourt:outCourt.length,
  plotShift:plots.length,between:count(bridges,b=>b.between),badApron:count(bridges,b=>b.apron.length),
  shortHigh:count(bridges,b=>b.drops[0]===4&&b.steps<4),
  longWood200:count(bridges,b=>!b.road&&Math.round(b.steps*1.99)>=29),
  longPaved200:count(bridges,b=>b.road&&Math.round(b.steps*1.99)>(b.drops[0]===4?32:31)),
  unequalHome:+(new Set(values).size>1),onlyPublic:+(m.realized===1),
  lowPublic:+(middle>0&&middle<Math.max(...values)),
  seaParts:m.islands?count(sea,g=>g.local):0
 }
 return {opts,summary,kind:m.kind,sea,islands,economy,plots,short,windows,close,ramps,bridges,overlap:[...overlap].map(pos),oreLane:[...oreLane].map(pos),homes,outOre,outCourt}
}
const data=cases.map(inspect)
if(process.argv.includes('--json'))console.log('[\n'+data.map(d=>JSON.stringify(d)).join(',\n')+'\n]')
else {
 const keys=Object.keys(data[0].summary)
 console.log(keys.join(','))
 for(const {summary} of data)console.log(keys.map(k=>summary[k]).join(','))
}
