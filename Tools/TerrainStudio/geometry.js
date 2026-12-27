// Projected SVG units, viewBox = 0 0 2w 2h. Only geometry and start hints
// cross the generator boundary. All palette processing stays in the browser.
export const colors=['#25678e','#a6c99a','#ded6a7','#dcae78','#bf805e'];
const waterColors=[colors[0],'#2887ae','#38a4bc','#52bece'];
export const fillOf=shape=>shape.water ? waterColors[shape.level] : colors[1+shape.level];
export const materials=['水域','平原','一级高地','二级高地','三级高地'];
export const maxLevel=materials.length-2;
export const clamp=(n,a,b)=>Math.min(b,Math.max(a,n));
// Keep the edited side in whole map cells. Its partner is always derived
// from the bitmap, never from an earlier rounded pair.
export function linkedImageSize(image,axis,value) {
  const a=image[axis],b=image[axis==='width'?'height':'width'];
  if(12*Math.max(a,b)>499*Math.min(a,b)) return null;
  // 12 <= round(n*b/a) and n + round(n*b/a) <= 511.
  const min=Math.max(12,Math.ceil(11.5*a/b));
  const max=Math.min(499,Math.ceil(511.5*a/(a+b))-1);
  const n=clamp(value,min,max),other=Math.round(n*b/a);
  return axis==='width'?{width:n,height:other}:{width:other,height:n};
}

export const distance2=([x,y],[u,v])=>(x-u)**2+(y-v)**2;
export const cellCenter=([x,y],w)=>[x-y+w,x+y-w-.5];
export const mapCell=([u,v],w)=>[Math.round((u+v+.5)/2),Math.round((v+.5-u)/2+w)];
// Each native map axis projects to a 45-degree diagonal, even off the map.
export function snapEdge([u,v],[x,y]) {
  const dx=x-u,dy=y-v,sign=dx*dy<0?-1:1;
  const d=Math.round((dx+sign*dy)*5000)/10000;
  return [u+d,v+sign*d];
}
const svgNumber=n=>+n.toFixed(4);
export const pathData=rings=>rings.map(r=>'M'+r.map(([x,y])=>
  svgNumber(x)+' '+svgNumber(y)).join('L')+'Z').join('');
export const layer=(kind,rings)=>({water:kind===0,level:Math.max(0,kind-1),rings});
export const kindOf=shape=>shape.water ? 0 : shape.level+1;

// Match SVG painter order and even-odd holes, including in the margin.
export function surfaceAt(shapes,[x,y]) {
  for(let k=shapes.length-1;k>=0;k--) {
    const shape=shapes[k];
    let inside=false;
    for(const ring of shape.rings) {
      let a=ring.at(-1);
      for(const b of ring) {
        if((a[1]>y)!==(b[1]>y)&&x<a[0]+(b[0]-a[0])*(y-a[1])/(b[1]-a[1])) inside=!inside;
        a=b;
      }
    }
    if(inside) return shape;
  }
  return {water:false,level:0};
}

// Walk a stroke through the visible SVG regions. A lip must have one
// continuous upper reach and one lower reach. Ignore buried edges and holes
// which do not change the visible elevation.
function strokeSteps(shapes,start,end) {
  const [x,y]=start,dx=end[0]-x,dy=end[1]-y;
  const cuts=[0,1];
  for(const {rings} of shapes) for(const ring of rings) {
    let a=ring.at(-1);
    for(const b of ring) {
      const u=b[0]-a[0],v=b[1]-a[1],det=dx*v-dy*u;
      if(det) {
        const t=((a[0]-x)*v-(a[1]-y)*u)/det,s=((a[0]-x)*dy-(a[1]-y)*dx)/det;
        if(t>0&&t<1&&s>=0&&s<=1) cuts.push(t);
      }
      a=b;
    }
  }
  cuts.sort((a,b)=>a-b);
  const steps=[];
  for(let i=1;i<cuts.length;i++) {
    if(cuts[i]-cuts[i-1]<1e-7) continue;
    const t=(cuts[i]+cuts[i-1])*.5;
    const level=surfaceAt(shapes,[x+dx*t,y+dy*t]).level;
    if(level!==steps.at(-1)?.level) steps.push({level,start:cuts[i-1]});
    if(steps.length>2) break;
  }
  return steps;
}

// A river segment is drawn away from the shared edge. Both sides keep a
// straight throat before widening into a pool centred on the dragged end.
function reachRing(project,side,offset,length,half,padding=0) {
  const radius=half+7+padding,neck=half+padding;
  const point=(x,y)=>project(x,side*y);
  const wall=sign=>[0,.24,.42,.58,.75,.9,1].map(t=>{
    const bend=clamp((t-.24)/.76,0,1),flare=clamp((t-.42)/.58,0,1);
    const smooth=k=>k*k*(3-2*k);
    return point(offset*smooth(bend)+sign*(neck+(radius-neck)*smooth(flare)),t*length);
  });
  const cap=Array.from({length:7},(_,i)=>{
    const a=Math.PI*(i+1)/8;
    return point(offset-radius*Math.cos(a),length+radius*Math.sin(a));
  });
  return [...wall(-1),...cap,...wall(1).reverse()];
}

// Only editable land and water contours cross the SVG boundary. The native
// planner still owns all waterfall ends, approaches, clearances and pieces.
export function waterfallStroke({shapes,w,h},from,to,width=9) {
  // Ignore screen transform roundoff at integer and half-cell boundaries.
  from=from.map(svgNumber);to=to.map(svgNumber);
  if(distance2(from,to)<16*16) return {error:'拖远一些，让水流两端都有空间。'};
  if(!Number.isInteger(width)||width<2||width>20) return {error:'瀑布宽度应为 2 至 20 格。'};
  const steps=strokeSteps(shapes,from,to);
  if(steps.length>2||Math.abs(steps[0].level-steps.at(-1).level)>1)
    return {error:'一笔只能跨一级台地。请在中间台地停下，再画下一段。'};
  const create=steps.length===1;
  const low=Math.min(steps[0].level,steps.at(-1).level),high=low+1;
  if(high>maxLevel) return {error:'已在最高台地，请拖向相邻的二级台地。'};
  const t=create ? .5 : steps[1].start;
  const center=from.map((v,i)=>v+(to[i]-v)*t);
  if(steps[0].level<steps.at(-1).level) [from,to]=[to,from];
  if(create&&surfaceAt(shapes,from).water) return {error:'平地起笔会新增上游台地，请从陆地起笔或跨过一级台地。'};
  // In projected SVG space a unit step on either native axis is (±1, ±1).
  // Snap the lip between rows, with an integer number of wet cell centres.
  const dx=Math.sign(to[0]-from[0])||1,dy=Math.sign(to[1]-from[1])||1;
  const across=([x,y])=>(-dy*x+dx*(y+.5))/2;
  const along=([x,y])=>(dx*x+dy*(y+.5))/2;
  const half=width/2,u=Math.round(across(center)-half+.5)+half-.5,v=Math.floor(along(center))+.5;
  const project=(a,b)=>[dx*(v+b)-dy*(u+a),dy*(v+b)+dx*(u+a)-.5];
  const lip=[project(-half,0),project(half,0)];
  const land=[],water=[];
  for(const [side,target,level] of [[-1,from,high],[1,to,low]]) {
    const length=Math.max(22+half,side*(along(target)-v));
    const offset=across(target)-u;
    const ring=reachRing(project,side,offset,length,half);
    const reach={water:true,level,rings:[ring]};
    water.push(reach);
    // Give both dry shoulders the height of their reach, including when
    // the existing cliff crosses the stroke obliquely. Do not paint over
    // an established pool at the far end of the stroke.
    const probes=reachRing(project,side,offset,length,half,6);
    probes[0]=project(-half-6,.5*side);probes[probes.length-1]=project(half+6,.5*side);
    const needsBank=(create&&side<0)||probes.some(p=>surfaceAt(shapes,p).level!==level);
    if(needsBank) {
      const wetEnd=surfaceAt(shapes,target).water;
      const bank=wetEnd?reachRing(project,side,0,10,half,8):reachRing(project,side,offset,length,half,13);
      land.push(layer(level+1,[bank]));
    }
  }
  const inset=([x,y])=>x>=8&&y>=8&&x<=w*2-8&&y<=h*2-8;
  if(!lip.every(inset)||!water.every(s=>s.rings[0].every(inset)))
    return {error:'瀑布离地图边缘太近。请向内移动，给两侧水岸留出空间。'};
  return {shapes:[...land,...water],lip,from,to,high,low,create};
}

export function serialize({w,h,players,shapes,starts}) {
  const lines=['<svg xmlns="http://www.w3.org/2000/svg" data-terrain-version="1" data-width="'+w+
    '" data-height="'+h+'" data-players="'+players+'" viewBox="0 0 '+2*w+' '+2*h+'">',
    '<rect data-type="background" width="100%" height="100%" fill="'+colors[1]+'"/>'];
  for(const s of shapes) lines.push('<path data-type="'+(s.water?'water':'land')+'" data-level="'+s.level+
    '" fill="'+fillOf(s)+'" fill-rule="evenodd" d="'+pathData(s.rings)+'"/>');
  for(const p of starts) {
    const [u,v]=cellCenter(p,w);
    lines.push('<circle data-type="start" data-x="'+p[0]+'" data-y="'+p[1]+'" cx="'+u+'" cy="'+v+
      '" r="2" fill="white" stroke="#142739"/>');
  }
  return lines.join('\n')+'\n</svg>\n';
}

export function parsePath(d) {
  const rings=[],token=/[\s,]*([MLZz]|-?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)/y;
  let offset=0,ring=null,x=null,need=false;
  while(offset<d.length) {
    token.lastIndex=offset;
    const match=token.exec(d);
    if(!match && !d.slice(offset).trim()) break;
    if(!match) throw Error('只支持闭合的 M、L、Z 路径，请先将曲线转成折线。');
    offset=token.lastIndex;
    const t=match[1];
    if(t==='M'&&!ring) {ring=[]; need=true;}
    else if(t==='L'&&ring&&!need&&x===null) need=true;
    else if((t==='Z'||t==='z')&&ring&&!need&&x===null&&ring.length>=3) {
      rings.push(ring); ring=null;
    } else if(ring&&Number.isFinite(+t)&&Math.abs(+t)<=100000) {
      if(x===null) x=+t;
      else {ring.push([x,+t]);x=null;need=false;}
    } else throw Error('区域路径格式有误，请检查节点和闭合点。');
  }
  if(ring||!rings.length) throw Error('区域未闭合或没有有效节点。');
  return rings;
}

// Split only disjoint groups. Overlapping boxes stay in the same
// even-odd path, so holes, nested islands and intersections keep parity.
export function separate(rings) {
  if(rings.length<2||rings.length>512) return [rings];
  const groups=[];
  for(const ring of rings) {
    const group={minX:Infinity,maxX:-Infinity,minY:Infinity,maxY:-Infinity,rings:[ring]};
    for(const [x,y] of ring) {
      group.minX=Math.min(group.minX,x);group.maxX=Math.max(group.maxX,x);
      group.minY=Math.min(group.minY,y);group.maxY=Math.max(group.maxY,y);
    }
    for(let i=groups.length-1;i>=0;i--) {
      const peer=groups[i];
      if(group.minX>peer.maxX||group.maxX<peer.minX||group.minY>peer.maxY||group.maxY<peer.minY) continue;
      group.minX=Math.min(group.minX,peer.minX);group.maxX=Math.max(group.maxX,peer.maxX);
      group.minY=Math.min(group.minY,peer.minY);group.maxY=Math.max(group.maxY,peer.maxY);
      group.rings.push(...peer.rings);groups.splice(i,1);
    }
    groups.push(group);
  }
  return groups.map(g=>g.rings);
}

export function parseDesign(text) {
  // Never mount user-provided XML. Reconstruct known elements only.
  if(/<!DOCTYPE/i.test(text)) throw Error('不支持带 DTD 的 SVG。');
  const xml=new DOMParser().parseFromString(text,'image/svg+xml'),root=xml.documentElement;
  if(root.localName!=='svg'||xml.querySelector('parsererror')) throw Error('无法读取 SVG 文件。');
  if(!root.hasAttribute('data-terrain-version')) return null;
  if(root.dataset.terrainVersion!=='1'||root.hasAttribute('transform')) throw Error('不支持该版本或坐标变换。');
  const w=+root.dataset.width,h=+root.dataset.height,players=+root.dataset.players;
  const doc={w,h,players,shapes:[],starts:[]};
  if(![w,h,players].every(Number.isInteger)||w<12||h<12||w+h>511||players<0||players>8||
     root.getAttribute('viewBox')?.trim().split(/[\s,]+/).map(Number).join()!==[0,0,2*w,2*h].join())
    throw Error('地图尺寸、人数或 viewBox 无效。');
  for(const el of root.children) {
    if(el.hasAttribute('transform')||el.children.length) throw Error('请先展开分组和变换。');
    const {type,level,x,y}=el.dataset;
    if(el.localName==='path'&&['land','water'].includes(type)&&/^[0-4]$/.test(level)) {
      // Older SVGs may include a level above the workbench palette.
      if(+level>maxLevel) doc.limitedLevels=true;
      for(const rings of separate(parsePath(el.getAttribute('d')||'')))
        doc.shapes.push({water:type==='water',level:Math.min(+level,maxLevel),rings});
      if(doc.shapes.length>4096) throw Error('区域数量超过 4096。');
    } else if(el.localName==='circle'&&type==='start') {
      if(![+x,+y].every(Number.isInteger)||Math.abs(x-y)>=w||+x + +y<=w||+x + +y>w+2*h)
        throw Error('出生位置超出地图。');
      doc.starts.push([+x,+y]);
    } else if(el.localName!=='rect'||type!=='background') throw Error('发现无法识别的地形元素。');
  }
  if(doc.starts.length&&doc.starts.length!==players) throw Error('出生位置和玩家人数不一致。');
  return doc;
}

export function segmentDistance2(p,a,b) {
  const dx=b[0]-a[0],dy=b[1]-a[1];
  const t=clamp(((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy||1),0,1);
  return distance2(p,[a[0]+t*dx,a[1]+t*dy]);
}

// Iterative Douglas-Peucker on two chains of a closed ring.
export function simplify(ring,tolerance) {
  if(ring.length<4||!tolerance) return ring;
  let pivot=1;
  for(let i=2;i<ring.length;i++) if(distance2(ring[0],ring[i])>distance2(ring[0],ring[pivot])) pivot=i;
  const pts=[...ring,ring[0]],keep=new Set([0,pivot]),stack=[[0,pivot],[pivot,ring.length]];
  while(stack.length) {
    const [a,b]=stack.pop();
    let cut=-1,max=tolerance*tolerance;
    for(let i=a+1;i<b;i++) {
      const d=segmentDistance2(pts[i],pts[a],pts[b]);
      if(d>max) {max=d;cut=i;}
    }
    if(cut!==-1) {keep.add(cut);stack.push([a,cut],[cut,b]);}
  }
  return keep.size>=3 ? ring.filter((_,i)=>keep.has(i)) : ring;
}

const colorDistance=(a,b)=>2*(a[0]-b[0])**2+4*(a[1]-b[1])**2+3*(a[2]-b[2])**2;
function guess([r,g,b]) {
  if (b>g+8 && b>r+15) return 0;
  if (g>r || Math.max(r,g,b)-Math.min(r,g,b)<12) return 1;
  if (r-g<42 && g>b+20) return 2;
  return g>128 ? 3 : 4;
}
export function paletteOf(rgba) {
  const bins=new Map();
  for(let i=0;i<rgba.length;i+=4) {
    if(rgba[i+3]<128) continue;
    const id=(rgba[i]>>3)*1024+(rgba[i+1]>>3)*32+(rgba[i+2]>>3);
    if(!bins.has(id)) bins.set(id,{rgb:[0,0,0],count:0});
    const bin=bins.get(id);
    for(let c=0;c<3;c++) bin.rgb[c]+=rgba[i+c];
    bin.count++;
  }
  // Reserve entries for distinct colours, not just the most common
  // shades of one large sea. Stay deterministic for an identical image.
  const samples=[...bins.values()].sort((a,b)=>b.count-a.count);
  for(const s of samples) s.rgb=s.rgb.map(v=>v/s.count);
  if(!samples.length) return [];
  const centers=[samples[0].rgb];
  while(centers.length<10) {
    let best=null,weight=0;
    for(const s of samples) {
      s.d=Math.min(s.d??Infinity,colorDistance(s.rgb,centers.at(-1)));
      if(s.d<1200) continue;
      const priority=s.d*Math.sqrt(s.count);
      if(priority>weight) {best=s.rgb;weight=priority;}
    }
    if(!best) break;
    centers.push(best);
  }
  // Centroids use the original frequencies, so an isolated noisy pixel
  // cannot drag the representative colour away from a broad plateau.
  for(let pass=0;pass<6;pass++) {
    const sums=centers.map(()=>[0,0,0,0]);
    for(const {rgb,count} of samples) {
      let group=0,d=Infinity;
      for(let i=0;i<centers.length;i++) {
        const distance=colorDistance(rgb,centers[i]);
        if(distance<d) {group=i;d=distance;}
      }
      for(let c=0;c<3;c++) sums[group][c]+=rgb[c]*count;
      sums[group][3]+=count;
    }
    sums.forEach((sum,i)=>{if(sum[3]) centers[i]=sum.slice(0,3).map(v=>v/sum[3]);});
  }
  return centers.map(c=>c.map(Math.round)).map(rgb=>({rgb,kind:guess(rgb)}));
}

// Circular clearance between tiers. Rows are clipped at the map edge
// so uplands reaching the perimeter never acquire a false coastal rim.
function inset(src,w,h,r) {
  if(!r) return src;
  const stride=w+1,rows=new Int32Array(stride*h),mask=new Uint8Array(w*h);
  for(let y=0;y<h;y++) for(let x=0;x<w;x++)
    rows[y*stride+x+1]=rows[y*stride+x]+1-src[y*w+x];
  const spans=Array.from({length:r+1},(_,dy)=>Math.floor(Math.sqrt(r*r-dy*dy)));
  for(let y=0;y<h;y++) for(let x=0;x<w;x++) {
    if(!src[y*w+x]) continue;
    let open=true;
    for(let j=Math.max(y-r,0);j<=Math.min(h-1,y+r);j++) {
      const reach=spans[Math.abs(j-y)],at=j*stride;
      if(rows[at+Math.min(w,x+reach+1)]!==rows[at+Math.max(0,x-reach)]) {open=false;break;}
    }
    mask[y*w+x]=+open;
  }
  return mask;
}

// Integral-image majority smoothing, ignoring out-of-frame samples.
function filter(src,w,h,r) {
  if(!r) return src;
  const step=w+1,sum=new Int32Array(step*(h+1)),dst=new Uint8Array(w*h);
  for(let y=0;y<h;y++) {
    let row=0;
    for(let x=0;x<w;x++) {
      row+=src[y*w+x];
      sum[(y+1)*step+x+1]=sum[y*step+x+1]+row;
    }
  }
  for(let y=0;y<h;y++) for(let x=0;x<w;x++) {
    const x0=Math.max(0,x-r),x1=Math.min(w,x+r+1),y0=Math.max(0,y-r)*step,y1=Math.min(h,y+r+1)*step;
    const count=sum[y1+x1]-sum[y0+x1]-sum[y1+x0]+sum[y0+x0],size=(x1-x0)*((y1-y0)/step);
    dst[y*w+x]=count*2>size;
  }
  return dst;
}

function removeSmall(mask,w,minimum,value) {
  const seen=new Uint8Array(mask.length),queue=new Int32Array(mask.length);
  let removed=0;
  for(let start=0;start<mask.length;start++) {
    if(seen[start]||mask[start]!==value) continue;
    let n=1;
    seen[start]=1; queue[0]=start;
    for(let i=0;i<n;i++) {
      const at=queue[i];
      for(const j of [at-w,at+w,at-1,at+1]) {
        if(j<0||j>=mask.length||seen[j]||mask[j]!==value||
           (Math.abs(j-at)===1 && Math.floor(j/w)!==Math.floor(at/w))) continue;
        queue[n++]=j;seen[j]=1;
      }
    }
    if(n<minimum) {
      for(let i=0;i<n;i++) mask[queue[i]]=1-value;
      removed++;
    }
  }
  return removed;
}

// Directed pixel perimeter, right turns at diagonal contacts. Interior
// holes wind in the opposite direction and share one even-odd path.
export function outlines(mask,w,h,tolerance=0) {
  const stride=w+1,step=[1,stride,-1,-stride],edges=new Uint8Array(stride*(h+1));
  for(let y=0;y<h;y++) for(let x=0;x<w;x++) {
    const i=y*w+x,j=y*stride+x;
    if(!mask[i]) continue;
    if(!y || !mask[i-w]) edges[j]|=1;
    if(x===w-1 || !mask[i+1]) edges[j+1]|=2;
    if(y===h-1 || !mask[i+w]) edges[j+stride+1]|=4;
    if(!x || !mask[i-1]) edges[j+stride]|=8;
  }
  const rings=[];
  for(let start=0;start<edges.length;start++) while(edges[start]) {
    let at=start,dir=Math.log2(edges[at]&-edges[at]);
    const ring=[];
    do {
      ring.push([2*(at%stride),2*Math.floor(at/stride)]);
      edges[at]&=~(1<<dir);
      do {
        at+=step[dir];
        if(at===start) break;
        const next=[(dir+1)%4,dir,(dir+3)%4].find(d=>edges[at]&(1<<d));
        if(next===undefined) throw Error('轮廓未闭合。');
        if(next!==dir) {dir=next;break;}
        edges[at]&=~(1<<dir);
      } while(true);
    } while(at!==start);
    rings.push(simplify(ring,tolerance));
  }
  return rings;
}

export function vectorize(rgba,w,h,{mode,palette,thresholds,smooth,minimum,gap}) {
  if(rgba.length!==4*w*h) throw Error('底图尺寸不匹配。');
  if(mode==='height'&&(!thresholds?.length||thresholds.length>maxLevel+1||thresholds.some((v,i)=>
    !Number.isFinite(v)||v<0||v>256||(i&&v<=thresholds[i-1]&&v!==256)))) throw Error('请使各级阈值依次升高。');
  if(mode!=='height'&&!palette?.length) throw Error('缺少可识别的颜色。');
  const classes=new Uint8Array(w*h);
  for(let i=0;i<classes.length;i++) {
    const c=rgba.subarray(4*i,4*i+3);
    if(rgba[4*i+3]<128) {classes[i]=1;continue;}
    if(mode==='height') {
      const gray=(2126*c[0]+7152*c[1]+722*c[2])/10000;
      classes[i]=thresholds.filter(t=>gray>=t).length;
    } else {
      let best=Infinity;
      for(const entry of palette) {
        const d=colorDistance(c,entry.rgb);
        if(d<best) {best=d;classes[i]=entry.kind;}
      }
    }
  }
  const shapes=[];
  let removed=0,previous=null,trimmed=0;
  for(let kind=0;kind<materials.length;kind++) {
    if(kind===1) continue; // Plains are the background.
    let mask=classes.map(v=>Number(kind===0 ? v===0 : v>=kind));
    if(kind && !mask.includes(1)) break;
    for(let i=0;i<smooth;i++) mask=filter(mask,w,h,2);
    removed+=removeSmall(mask,w,minimum,0);
    if(previous) {
      const allowed=inset(previous,w,h,gap);
      for(let i=0;i<mask.length;i++) if(!allowed[i]&&mask[i]) {mask[i]=0;trimmed++;}
    }
    removed+=removeSmall(mask,w,minimum,1);
    if(kind && !mask.includes(1)) break;
    previous=kind ? mask : mask.map(x=>1-x);
    const rings=outlines(mask,w,h,smooth ? 1.7 : 0);
    if(rings.length) for(const part of separate(rings)) shapes.push(layer(kind,part));
  }
  return {shapes,removed,trimmed};
}

// A small editable example, authored in the same projected coordinates
// as an imported design. No fixture positions or generated map are baked in.
export function example() {
  const coast=[[0,0],[58,0],[54,14],[41,22],[39,32],[49,43],[63,44],[69,55],
    [64,68],[47,74],[44,85],[54,91],[77,86],[95,96],[118,100],[123,112],
    [115,122],[95,126],[83,135],[72,149],[51,149],[44,161],[49,175],[68,181],
    [95,176],[112,182],[116,193],[103,202],[74,202],[61,215],[62,229],[79,248],[0,248]];
  const loop=(x,y,w,h,phase)=>Array.from({length:28},(_,i)=>{
    const t=i*Math.PI/14,r=1+.09*Math.sin(3*t+phase)+.085*Math.sin(5*t-2*phase)+.032*Math.cos(9*t);
    return [x+w*r*Math.cos(t)+.24*h*r*Math.sin(t),y+h*r*Math.sin(t)].map(v=>+v.toFixed(1));
  });
  return {name:'西湾丘陵',w:160,h:124,players:4,starts:[],shapes:[
    layer(0,[coast]),layer(1,[loop(24,120,14,18,1)]),
    layer(2,[loop(151,51,53,32,1)]),layer(3,[loop(152,48,23,14,3)]),
    layer(2,[loop(269,86,31,47,2.7)]),
    layer(0,[loop(183,142,35,27,1.2)]),layer(2,[loop(239,204,46,27,2.5)])
  ]};
}
