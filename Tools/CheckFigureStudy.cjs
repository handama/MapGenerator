// Independent abstract diagrams only. Run from the MapGenerator directory.
const fs=require('node:fs'),assert=require('node:assert/strict')
const html=fs.readFileSync('docs/路网与岸崖联合求解研究/symmetry/choices/shapes.html','utf8')
const src=html.slice(html.indexOf('<script>')+8,html.indexOf('let selected='))
const {makeFigure,geometry,N,L,ix,refineOutline}=Function(src+';return {makeFigure,geometry,N,L,ix,refineOutline}')()
const point=i=>[i%N/L-1,Math.floor(i/N)/L-1]
const labels=cells=>{
 const label=new Uint32Array(cells.length)
 let parts=0
 for(let i=0;i<cells.length;i++)if(!label[i]){
  const queue=[i];label[i]=++parts
  for(const p of queue)for(const q of [p-1,p+1,p-N,p+N]){
   if(cells[q]===cells[i]&&!label[q]&&Math.abs(q%N-p%N)<=1){
    label[q]=parts;queue.push(q)
   }
  }
 }
 return {label,parts}
}
const coarse=c=>Uint8Array.from(c,x=>x>=2?2:1)
function equivalent(a,b){
 const first=labels(a),last=labels(b),to=new Map(),back=new Map()
 if(first.parts!==last.parts)return false
 for(let i=0;i<a.length;i++)if(a[i]===b[i]){
  const m=first.label[i],n=last.label[i]
  if((to.has(m)&&to.get(m)!==n)||(back.has(n)&&back.get(n)!==m))return false
  to.set(m,n);back.set(n,m)
 }
 return to.size===first.parts&&back.size===last.parts
}
function difference(cells,n,k=1){
 const {transform}=geometry(n)
 let mismatches=0
 for(let i=0;i<cells.length;i++)mismatches+=cells[i]!==cells[ix(transform(point(i),k))]
 return mismatches
}
// A full cut and a one-cell false bridge must be rejected, but an
// unrelated protrusion is allowed even when both occur in one proposal.
const a=new Uint8Array(N*N).fill(1),mid=ix([0,0])
for(let i=-9;i<=9;i++)for(let k=-2;k<=2;k++)a[mid+i+k*N]=2
const b=a.slice()
for(let k=-2;k<=2;k++)b[mid+k*N]=1
b[mid+7+3*N]=2
assert(!equivalent(a,b))
const edit=refineOutline(a,b)
assert.equal(edit.moved,1)
assert.equal(edit.out[mid+7+3*N],2)
assert(equivalent(a,edit.out))
assert(equivalent(b,refineOutline(b,a).out))
let count=0,strict=0,pairs=0,naive=0,changed=0,moved=0
for(const seed of [17,26,41])for(const n of [0,-1,-2,-3,2,3,4,5,6,7,8])for(const family of [0,1,2]){
 const d=makeFigure(seed,n,family,3),fixed=d.assemble(0),loose=d.assemble(1)
 const context=[seed,n,family].join('/')
 assert.deepEqual(coarse(fixed.out),fixed.skeleton)
 assert.deepEqual(fixed.skeleton,d.assemble(1,'none').out)
 if([0,-1,-2,-3,2,4].includes(n)){
  assert.equal(difference(fixed.out,n),0,context)
  strict++
 }
 if(n===4||n===8){
  const pair=d.assemble(1,'pair')
  assert.equal(difference(pair.out,n,2),0,context+' subgroup')
  assert.deepEqual(coarse(pair.out),fixed.skeleton)
  pairs++
 }
 const after=coarse(loose.out)
 assert(equivalent(fixed.skeleton,after),context+' component correspondence')
 const before=equivalent(fixed.skeleton,loose.desired)
 if(!before)naive++
 assert.equal(after.reduce((s,x,i)=>s+(x!==fixed.skeleton[i]),0),loose.moved)
 moved+=loose.moved
 changed+=loose.out.some((v,i)=>v!==fixed.out[i])
 count++
 if(seed===41&&n===4&&family===0){
  const pair=d.assemble(1,'pair')
  const orange=cells=>{
   const {label}=labels(cells),regions=new Map()
   for(let i=0;i<cells.length;i++)if(cells[i]===3){
    const r=regions.get(label[i])||{size:0,x:0,y:0}
    r.size++;r.x+=i%N;r.y+=Math.floor(i/N);regions.set(label[i],r)
   }
   return Array.from(regions.values()).sort((a,b)=>b.size-a.size).slice(0,8)
     .map(r=>[r.size,Math.round(r.x/r.size),Math.round(r.y/r.size)])
  }
  assert(difference(pair.out,n)>0)
  console.log(context,'quarter mismatch',difference(pair.out,n),'half mismatch',difference(pair.out,n,2),
    'largest orange components [area,x,y]',orange(fixed.out),orange(pair.out))
 }
}
console.log({count,strict,pairs,changed,moved,naive})
