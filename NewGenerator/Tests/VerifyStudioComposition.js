// Compare native planning strokes with terrain.js before native clearances,
// quotas, supported cross-sections or original tile ports move the contours.
// node NewGenerator/Tests/VerifyStudioComposition.js <stages> ...
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict')
const studio=require('../../docs/路网与岸崖联合求解研究/symmetry/studio/terrain.js')
const choices={
 land:'open edge ridges massif valleys capes terraces ranges incised',
 water:'dry bay reaches through lakes sea loop fork split arcs',
 growth:'plain spur notch join compound',hydro:'original pool branch bar cutback'
}
const kinds={'mirror-xy':0,'mirror-sum':-1,'mirror-y':-2,'mirror-x':-3,center:2}
assert(process.argv.length>2,'supply one or more native stages directories')
for(const dir of process.argv.slice(2)){
 const rows=name=>{
   const [head,...lines]=fs.readFileSync(path.join(dir,name+'.tsv'),'utf8').trim().split(/\r?\n/)
   return lines.map(line=>Object.fromEntries(line.split('\t').map((v,i)=>[head.split('\t')[i],v])))
 }
 const [s]=rows('symmetry'),[c]=rows('composition')
 const opt={seed:+s.seed,kind:kinds[s.transform]??+s.order,seats:Math.floor(s.players/s.order)}
 for(const [key,labels] of Object.entries(choices))opt[key==='water'?'wet':key]=labels.split(' ').indexOf(c[key])
 if(opt.wet===-1)opt.wet=+c.coast||0
 if(c.coast>0)opt.seats=Math.max(1,opt.seats)
 const sketch=studio.compose({...opt,scale:+c.scale,waterOrder:+c['water-order']||+s.order})
 const original=studio.settings({seed:opt.seed})
 const same=original.kind===opt.kind && original.seats===opt.seats &&
   ['land','wet','growth','hydro'].every(key=>original[key]===opt[key])
 const points=rows('composition-strokes')
 const mid=+s.center2x/2,scale=+c.scale
 assert(scale>0)
 const strokes=[...sketch.strokes]
 const angle=s.transform.startsWith('mirror')?Math.PI:Math.PI/s.order
 for(const line of sketch.strokes){
   const water=['river','isles'].includes(line.layer)
   if(+c[water?'water-copies':'relief-copies']!==2)continue
   const op=c[water?'water-repeat':'relief-repeat']
   // Studio axes are turned 45 degrees relative to the native X/Y axes.
   strokes.push({...line,pts:line.pts.map(([u,v])=>{
     // u follows native x-y, v follows x+y.
     if(op==='mirror-xy')return [-u,v]
     if(op==='mirror-sum')return [u,-v]
     if(op==='mirror-x')return [-v,-u]
     if(op==='mirror-y')return [v,u]
     assert(!op||op==='rotate')
     return [u*Math.cos(angle)-v*Math.sin(angle),u*Math.sin(angle)+v*Math.cos(angle)]
   })})
 }
 // Independent channels replace the studio's generic water strokes.
 // Compare each native line with its surveyed river, in station order.
 const parallel=c.topology==='parallel' && ['independent-rivers','joined-rivers'].includes(rows('layout')[0].arrangement)
 if(parallel){
   for(let i=strokes.length-1;i>=0;--i)
     if(['river','isles'].includes(strokes[i].layer))strokes.splice(i,1)
 }
 let j=0,worst=0
 for(const [i,line] of strokes.entries()){
   for(const [k,[u,v]] of line.pts.entries()){
     const row=points[j++]
     assert.equal(+row.stroke,i)
     assert.equal(row.layer,({river:'stream',isles:c.coast>0?'isles':'bar',peaks:'peak'})[line.layer]??line.layer)
     const r=typeof line.width==='number'?line.width:line.width[k]
     const dx=s.order==2?+c.width/2:scale/Math.SQRT2,dy=s.order==2?+c.height/2:scale/Math.SQRT2
     const error=Math.max(Math.abs(+row.x-mid-u*dx-v*dy),
       Math.abs(+row.y-mid-v*dy+u*dx),Math.abs(+row.radius-scale*r))
     assert(error<1e-5,dir+' stroke='+i+' point='+k+' error='+error)
     worst=Math.max(worst,error)
   }
 }
 if(parallel){
   const rivers=rows('water-regions')
   const joins=rows('river-joins')
   assert(rivers.every(r=>r.kind==='river') && new Set(rivers.map(r=>r.system)).size===rivers.length)
   const paths=rivers.flatMap(r=>[r,...joins.filter(j=>j.region===r.region)])
   assert(paths.length>=2 && paths.length===rivers.length+joins.length)
   for(const [i,r] of paths.entries()){
     for(const xy of r.centreline.trim().split(/\s+/)){
       const [x,y]=xy.split(',').map(Number),row=points[j++]
       assert.equal(+row.stroke,strokes.length+i)
       assert.equal(row.layer,'stream')
       assert(+row.radius>0 && +row.x===x+.5 && +row.y===y+.5)
     }
   }
 }
 assert.equal(j,points.length)
 console.log('PASS',dir,same?'studio-default':'CLI-options',strokes.length,'strokes',j,'knots, max error',worst)
}
