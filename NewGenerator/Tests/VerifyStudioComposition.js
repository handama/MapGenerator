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
 const sketch=studio.compose(opt)
 const original=studio.settings({seed:opt.seed})
 const same=original.kind===opt.kind && original.seats===opt.seats &&
   ['land','wet','growth','hydro'].every(key=>original[key]===opt[key])
 const points=rows('composition-strokes')
 const mid=+s.center2x/2,scale=+c.scale
 assert(scale>0)
 let j=0,worst=0
 for(const [i,line] of sketch.strokes.entries()){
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
 assert.equal(j,points.length)
 console.log('PASS',dir,same?'studio-default':'CLI-options',sketch.strokes.length,'strokes',j,'knots, max error',worst)
}
