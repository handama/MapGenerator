// Run with Node 22.7 or later. No browser or third-party packages required.
import assert from 'node:assert/strict';
import {test} from 'node:test';
import {cellCenter, mapCell, snapEdge, separate, simplify, outlines, parsePath, pathData, paletteOf,
        vectorize, fillOf, layer, serialize, example} from './geometry.js';

const area=ring=>ring.reduce((sum,[x,y],i)=>{
  const [u,v]=ring[(i+1)%ring.length];
  return sum+x*v-y*u;
},0)/2;

test('diagonals, islands, holes and every 3 × 3 pixel mask',()=>{
  for(let n=0;n<512;n++) {
    const mask=Uint8Array.from({length:9},(_,i)=>(n>>i)&1);
    const rings=outlines(mask,3,3);
    const sum=rings.reduce((s,r)=>s+area(r),0);
    assert.equal(sum,4*mask.reduce((a,b)=>a+b,0));
    if(n) assert.deepEqual(parsePath(pathData(rings)),rings);
  }
  const lake=outlines([1,1,1,1,0,1,1,1,1],3,3);
  assert.deepEqual(lake.map(area),[36,-4]);
  assert.equal(separate(lake).length,1);
  assert.equal(outlines([1,0,0,1],2,2).length,2);
  assert.equal(separate(outlines([1,0,1],3,1)).length,2);
});

test('projected coordinates and map markers invert on non-square domains',()=>{
  for(const w of [12,83,150,256]) for(const p of [[1,w],[w,1],[w+2,50],[w+90,90+1]])
    assert.deepEqual(mapCell(cellCenter(p,w),w),p);
  const doc=example();
  doc.shapes.push({...layer(0,[[[0,0],[5,1],[4,4]]]),level:2});
  const xml=serialize(doc);
  assert.match(xml,/viewBox="0 0 320 248"/);
  assert.match(xml,/data-type="water" data-level="2"/);
  assert.notEqual(fillOf(doc.shapes.at(-1)),fillOf(doc.shapes[0]));
  assert(!xml.includes('image'));
});

test('constraining polygon edges preserves a map axis at all four borders',()=>{
  assert.deepEqual(snapEdge([40,51],[50,39],80,60),[51,40]);
  for(const p of [[150,100],[140,8],[10,1],[5,111],[150,50]]) {
    const [u,v]=snapEdge([40,51],p,80,60);
    assert.equal(Math.abs(u-40),Math.abs(v-51));
    assert.ok(0<=u&&u<=160&&0<=v&&v<=120);
  }
});

test('linear paths preserve subpaths and reject partial or unsupported commands',()=>{
  assert.deepEqual(parsePath(' M0,0 12 2 L 1.5 3z'),[[[0,0],[12,2],[1.5,3]]]);
  for(const d of ['', 'M0 0 L1 2', 'M0 0L1 2Z', 'M0 0Q1 2 3 4Z', 'M0 0LNaN 5L1 2Z', 'M0 0L4 5L2 6Ztext'])
    assert.throws(()=>parsePath(d));
  assert.equal(simplify([[0,0],[1,0],[3,0],[3,2],[0,2]],.1).length,4);
});

const params={mode:'height',thresholds:[55,125,188,235,256],smooth:0,minimum:0,gap:0};
const pixels=colors=>new Uint8ClampedArray(colors.flatMap(c=>c.length===4?c:[...c,255]));
const gray=values=>pixels(values.map(v=>[v,v,v]));
test('grayscale thresholds include the boundary and allow an unused upper tier',()=>{
  const {shapes}=vectorize(gray([54,55,124,125,187,188,234,235,255]),9,1,params);
  assert.deepEqual(shapes.map(s=>area(s.rings[0])/4),[1,6,4,2]);
  assert.deepEqual(shapes.map(s=>s.level),[0,1,2,3]);
  assert.throws(()=>vectorize(gray([100]),1,1,{...params,thresholds:[120,100]}));
  const disabled=vectorize(gray([255]),1,1,{...params,thresholds:[50,125,188,256,256]});
  assert.equal(disabled.shapes.at(-1).level,2);
});

test('edited colour labels match equivalent grayscale and ignore transparent samples',()=>{
  const rgba=pixels([[31,101,148],[0,0,255,0],[221,205,142],[213,146,71]]);
  const palette=paletteOf(rgba);
  assert.equal(palette.length,3);
  const byColor=()=>vectorize(rgba,4,1,{...params,mode:'color',palette});
  assert.deepEqual(byColor(),vectorize(gray([30,85,158,215]),4,1,params));
  palette.find(p=>p.kind===0).kind=1;
  assert(!byColor().shapes.some(s=>s.water));
  assert.deepEqual(paletteOf(pixels([[0,0,0,0]])),[]);
});

test('many sea shades leave room for a rare ridge colour',()=>{
  const colors=[];
  for(let i=0;i<48;i++) for(let k=0;k<200;k++) colors.push([35+3*i,79+2*i,220]);
  for(let i=0;i<25;i++) colors.push([220,206,124],[56,130,60],[140,52,20]);
  const palette=paletteOf(pixels(colors));
  assert(palette.length<=10);
  assert(palette.filter(p=>p.kind===0).length>=2);
  for(const kind of [0,1,2,4]) assert(palette.some(p=>p.kind===kind));
  assert.deepEqual(palette,paletteOf(pixels(colors)));
});

test('remove only small fragments and keep a tier setback at the shore',()=>{
  const values=Array(400).fill(80);
  for(let y=0;y<20;y++) for(let x=0;x<20;x++)
    if(x<5) values[y*20+x]=0;
    else if(x>=6&&x<15&&y>=4&&y<17) values[y*20+x]=215;
  values[19]=0;
  const {shapes,removed,trimmed}=vectorize(gray(values),20,20,{...params,minimum:4,gap:2});
  assert(removed>0 && trimmed>0);
  assert.deepEqual(shapes.map(s=>s.level),[0,1,2]);
  assert.equal(Math.min(...shapes[1].rings[0].map(p=>p[0])),14);
  assert.equal(Math.min(...shapes[2].rings[0].map(p=>p[0])),18);
});
