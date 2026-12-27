// Projected SVG units, viewBox = 0 0 2w 2h. Only vector geometry and
// gameplay settings cross the generator boundary. Palette processing stays local.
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
export const kindOf=shape=>shape.type??(shape.water ? 0 : shape.level+1);

// Match SVG painter order and even-odd holes, including in the margin.
export function surfaceAt(shapes,[x,y]) {
  for(let k=shapes.length-1;k>=0;k--) {
    const shape=shapes[k];
    if(shape.type) continue;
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

export const roadType=k=>k==='highway'||k==='trail';
const numberList=pts=>pts.map(p=>p.map(svgNumber).join(',')).join(' ');
const rounded=pts=>pts.map(p=>p.map(svgNumber));
const maxRoadPoints=8192;
export const roadPoints=s=>s.type==='trail'&&!s.linear?roadCurve(s.rings[0]):s.rings[0];

// Interpolating cubic segments keep the clicked nodes on the road. Use
// the shorter adjacent chord for each tangent to avoid overshooting a
// short leg. Save the sampled path as well as its editable control points.
export function roadCurve(points) {
  if(points.length<3) return points;
  const curve=[points[0]];
  const tangent=(prev,p,next)=>{
    const a=Math.sqrt(distance2(p,prev)),b=Math.sqrt(distance2(p,next));
    const scale=Math.min(a,b)/(a+b||1);
    return next.map((v,j)=>(v-prev[j])*scale);
  };
  const slopes=points.map((p,i)=>i===0?p.map((v,j)=>points[1][j]-v):
    i===points.length-1?p.map((v,j)=>v-points[i-1][j]):tangent(points[i-1],p,points[i+1]));
  // Keep each anchor verbatim, distributing the remaining sample budget
  // by chord length. The exported points must fit the native reader too.
  const extras=points.slice(1).map((p,i)=>clamp(Math.ceil(Math.sqrt(distance2(points[i],p))/2)-1,1,1023));
  const total=extras.reduce((sum,n)=>sum+n,0);
  const scale=clamp((maxRoadPoints-points.length)/total,0,1);
  for(let i=1;i<points.length;i++) {
    const a=points[i-1],b=points[i],steps=1+Math.floor(extras[i-1]*scale);
    for(let s=1;s<steps;s++) {
      const t=s/steps,r=1-t,u=t*t*(1+2*r);
      curve.push(a.map((v,j)=>v+(b[j]-v)*u+t*r*(r*slopes[i-1][j]-t*slopes[i][j])));
    }
    curve.push(b);
  }
  return curve;
}

export function projectPoint(p,a,b) {
  const dx=b[0]-a[0],dy=b[1]-a[1];
  const t=clamp(((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy||1),0,1);
  return [a[0]+t*dx,a[1]+t*dy];
}

// Highways follow the two map axes. Work in cells so that a shared
// endpoint stays on the same station after SVG export and import.
export const minHighwayLeg=6;
export const spacedHighway=pts=>pts.length>=2&&pts.every(([x,y],i)=>{
  if(!i) return true;
  const [u,v]=pts[i-1];
  return Math.abs(x-u)===Math.abs(y-v)&&Math.abs(x-u)>=minHighwayLeg;
});
const axisOf=(a,b)=>Math.abs(b[0]-a[0])>=Math.abs(b[1]-a[1])?0:1;
const onAxis=(a,b,axis)=>axis?[a[0],b[1]]:[b[0],a[1]];
const onMap=([x,y],{w,h})=>Math.abs(x-y)<w&&x+y>w&&x+y<=w+2*h;
function pushLeg(path,p) {
  const a=path.at(-1),b=path.at(-2);
  if(a&&distance2(p,a)===0) return;
  if(b&&axisOf(b,a)===axisOf(a,p)) path.pop();
  if(!b||distance2(b,p)>0) path.push(p);
}

// Leave room for the two mouths on the carrier. Prefer the true
// perpendicular intersection to inserting a tiny extra leg at the end.
function highwayContact(doc,p,from,ignore) {
  const cell=mapCell(p,doc.w);
  if(!onMap(cell,doc)) return null;
  let best=4**2,hit=null;
  for(const s of doc.shapes) {
    if(s===ignore||s.type!=='highway') continue;
    const ring=s.rings[0];
    for(let i=1;i<ring.length;i++) {
      const a=mapCell(ring[i-1],doc.w),b=mapCell(ring[i],doc.w),axis=axisOf(a,b);
      const lo=Math.min(a[axis],b[axis])+minHighwayLeg,hi=Math.max(a[axis],b[axis])-minHighwayLeg;
      if(lo>hi) continue;
      const q=a.slice();
      q[axis]=clamp(cell[axis],lo,hi);
      const d=distance2(p,cellCenter(q,doc.w));
      if(d>best||!onMap(q,doc)) continue;
      if(from) {
        if(Math.abs(q[1-axis]-from[1-axis])<minHighwayLeg) continue;
        if(Math.abs(q[axis]-from[axis])<minHighwayLeg) {
          if(from[axis]<lo||from[axis]>hi) continue;
          q[axis]=from[axis];
        }
      }
      if(onMap(q,doc)) {hit={q,axis};best=d;}
    }
  }
  return hit;
}

export function highwayStroke(raw,doc,brush=false) {
  const samples=brush?simplify(raw,minHighwayLeg*Math.SQRT2,true):raw;
  const path=[];
  let snap=null;
  for(const [i,p] of samples.entries()) {
    const a=path.at(-1),b=path.at(-2);
    const hit=(!i||i===samples.length-1)&&highwayContact(doc,p,a);
    const target=hit?hit.q:mapCell(p,doc.w);
    snap=hit?cellCenter(target,doc.w):null;
    if(!a) {
      path.push(target);
      continue;
    }
    if(hit) {
      const elbow=onAxis(a,target,hit.axis);
      pushLeg(path,elbow);
      pushLeg(path,target);
      continue;
    }
    const prev=brush?mapCell(samples[i-1],doc.w):a;
    const axis=axisOf(prev,target);
    const q=onAxis(a,target,axis);
    if(b&&axis!==axisOf(b,a)&&Math.abs(a[axis]-q[axis])<minHighwayLeg) continue;
    pushLeg(path,q);
  }
  return {points:path.map(p=>cellCenter(p,doc.w)),snap};
}

// A trail contact belongs on the sampled centreline used by both the
// preview and SVG export. Remember the parameter between the two
// editable anchors, not the sample number (which changes on a drag).
const tracks=new WeakMap();
function trailTrack(shape) {
  const nodes=shape.rings[0],cached=tracks.get(shape);
  // Pointer motion queries every existing trail. Keep samples outside
  // the saved document and invalidate them as soon as a node changes.
  if(cached&&cached.linear===shape.linear&&cached.nodes.length===nodes.length&&
    nodes.every((p,i)=>distance2(p,cached.nodes[i])===0)) return cached;
  const samples=roadPoints(shape),knots=[0],lengths=[0];
  for(let i=1;i<samples.length;i++) {
    lengths.push(lengths[i-1]+Math.sqrt(distance2(samples[i-1],samples[i])));
    if(samples[i]===nodes[knots.length]) knots.push(i);
  }
  const track={samples,knots,lengths,nodes:nodes.map(p=>p.slice()),linear:shape.linear};
  tracks.set(shape,track);
  return track;
}
const lerpPoint=(a,b,t)=>a.map((v,j)=>v+t*(b[j]-v));
function nearestTrail(track,p,doc,limit) {
  const {samples,knots,lengths}=track;
  let hit=null,k=1;
  const margin=minHighwayLeg*Math.SQRT2,r=Math.sqrt(limit);
  for(let i=1;i<samples.length;i++) {
    if(i>knots[k]) k++;
    const a=samples[i-1],b=samples[i],len=lengths[i]-lengths[i-1];
    if(!len||lengths[i]<margin||lengths[i-1]>lengths.at(-1)-margin) continue;
    if(p[0]<Math.min(a[0],b[0])-r||p[0]>Math.max(a[0],b[0])+r||
       p[1]<Math.min(a[1],b[1])-r||p[1]>Math.max(a[1],b[1])+r) continue;
    const q=projectPoint(p,a,b),d=distance2(q,p);
    if(d>limit||!onMap(mapCell(q,doc.w),doc)) continue;
    const dist=Math.sqrt(distance2(q,a)),at=lengths[i-1]+dist;
    if(at<margin||at>lengths.at(-1)-margin) continue;
    const t=(i-1+dist/len-knots[k-1])/(knots[k]-knots[k-1]);
    hit={point:q,type:'trail',k,t};
    limit=d;
  }
  return hit;
}
export function trailContact(doc,p,ignore) {
  if(!onMap(mapCell(p,doc.w),doc)) return null;
  const highway=highwayContact(doc,p,null,ignore);
  let hit=highway?{point:cellCenter(highway.q,doc.w),type:'highway'}:null;
  for(const shape of doc.shapes) {
    if(shape===ignore||shape.type!=='trail') continue;
    const near=nearestTrail(trailTrack(shape),p,doc,hit?distance2(p,hit.point):4**2);
    if(near) hit=near;
  }
  return hit;
}

// A pen stroke can follow all eight trail directions. A nearby junction
// takes precedence, and freehand samples never pass through this filter.
export function trailPenPoint(from,p,doc,lock=false) {
  const contact=trailContact(doc,p);
  if(!from) return contact?.point??p;
  if(contact) return p;
  const dx=p[0]-from[0],dy=p[1]-from[1],x=Math.abs(dx),y=Math.abs(dy);
  const diagonal=Math.min(x,y)>Math.max(x,y)*(Math.SQRT2-1);
  const q=diagonal?snapEdge(from,p):onAxis(from,p,x>=y?0:1);
  // A light magnetic pull within five degrees, capped at the same
  // screen-space distance as endpoint snapping on long strokes.
  return lock||distance2(q,p)<=Math.min(4**2,distance2(from,p)*Math.sin(Math.PI/36)**2)?q:p;
}

// Keep both pen and brush tangents free between the two endpoints.
export function trailStroke(raw,doc,brush=false) {
  const points=brush?simplify(raw,2.5,true).slice():raw.slice();
  const result={points,snap:null};
  for(const i of points.length>1?[0,points.length-1]:points.keys()) {
    const hit=trailContact(doc,points[i]);
    if(!hit) continue;
    points[i]=hit.point;
    if(i===points.length-1) {result.snap=hit.point;result.host=hit.type;}
    else result.startHost=hit.type;
  }
  return result;
}

function trailLinks(doc,index) {
  const track=trailTrack(doc.shapes[index]),links=[];
  doc.shapes.forEach((s,road)=>{
    if(road===index||s.type!=='trail') return;
    const points=s.rings[0];
    for(const end of [0,points.length-1]) {
      // Only existing contacts follow, never a merely nearby endpoint.
      const link=nearestTrail(track,points[end],doc,1e-6);
      if(link) links.push({road,end,k:link.k,t:link.t,original:points[end]});
    }
  });
  return links;
}
function followTrail(doc,links,shape) {
  const {samples,knots}=trailTrack(shape);
  for(const {road,end,k,t,original} of links) {
    const pos=knots[k-1]+t*(knots[k]-knots[k-1]);
    const i=Math.min(samples.length-2,Math.floor(pos));
    const next=lerpPoint(samples[i],samples[i+1],pos-i);
    doc.shapes[road].rings[0][end]=distance2(next,original)<1e-6?original:next;
  }
}

// Capture contacts before dragging. The host keeps its segment order
// during a drag. Only move a perpendicular stem along its own last leg,
// and only while it still lands on the same straight segment.
export function roadLinks(doc,index) {
  if(doc.shapes[index].type==='trail') return trailLinks(doc,index);
  const host=doc.shapes[index].rings[0].map(p=>mapCell(p,doc.w)),links=[];
  doc.shapes.forEach((s,road)=>{
    if(index===road||!roadType(s.type)) return;
    const points=s.rings[0];
    for(const end of [0,points.length-1]) {
      const tip=mapCell(points[end],doc.w),from=mapCell(points[end?end-1:1],doc.w);
      for(let i=1;i<host.length;i++) {
        const a=host[i-1],b=host[i],axis=axisOf(a,b);
        if(axisOf(tip,from)===axis||tip[1-axis]!==a[1-axis]||
          (tip[axis]-a[axis])*(tip[axis]-b[axis])>=0) continue;
        links.push({road,end,tip,from,i,axis,original:points[end]});
        break;
      }
    }
  });
  return links;
}

export function followRoad(doc,links,shape) {
  if(!links.length) return;
  if(shape.type==='trail') return followTrail(doc,links,shape);
  const path=shape.rings[0];
  for(const {road,end,tip,from,i,axis,original} of links) {
    const a=mapCell(path[i-1],doc.w),b=mapCell(path[i],doc.w),normal=1-axis;
    const next=onAxis(tip,a,normal);
    const room=tip[axis]>=Math.min(a[axis],b[axis])+minHighwayLeg&&
      tip[axis]<=Math.max(a[axis],b[axis])-minHighwayLeg;
    const length=(next[normal]-from[normal])*Math.sign(tip[normal]-from[normal]);
    doc.shapes[road].rings[0][end]=room&&length>=minHighwayLeg&&next[normal]!==tip[normal]?
      cellCenter(next,doc.w):original;
  }
}

export function moveHighwayNode(shape,index,p,doc) {
  const cells=shape.rings[0].map(q=>mapCell(q,doc.w)),old=cells[index];
  const end=index===0||index===cells.length-1;
  const adjacent=cells[index?index-1:1];
  const hit=end&&highwayContact(doc,p,adjacent,shape);
  const q=hit?hit.q:mapCell(p,doc.w);
  // A straight run can contain extra editable nodes. Move the whole
  // shared coordinate up to the next bend, preserving all its axes.
  for(const step of [-1,1]) {
    const neighbor=cells[index+step];
    if(!neighbor) continue;
    const shared=1-axisOf(old,neighbor);
    for(let n=index+step;cells[n]&&cells[n][shared]===old[shared];n+=step)
      cells[n][shared]=q[shared];
  }
  cells[index]=q;
  return cells.every((v,i)=>!i||distance2(v,cells[i-1])>=minHighwayLeg**2)?
    cells.map(v=>cellCenter(v,doc.w)):null;
}

export function moveHighway(points,from,to,doc) {
  const a=mapCell(from,doc.w),b=mapCell(to,doc.w);
  const cells=points.map(p=>mapCell(p,doc.w).map((v,k)=>v+b[k]-a[k]));
  return cells.map(v=>cellCenter(v,doc.w));
}

// Only an exposed, single-tier dry face can carry a ramp. Compare the
// two directed sides as well as the ring when joining nearby clicks.
function dryFace(shapes,q,dx,dy) {
  const length=Math.hypot(dx,dy);
  if(!length) return null;
  const side=k=>surfaceAt(shapes,[q[0]-k*dy/length,q[1]+k*dx/length]);
  const l=side(.65),r=side(-.65);
  return !l.water&&!r.water&&Math.abs(l.level-r.level)===1 ? (l.level>r.level?l.level:-r.level) : null;
}

export function cliffAt(shapes,p,limit) {
  let best=limit**2,match=null;
  for(const s of shapes) if(!s.type&&!s.water) for(const ring of s.rings) {
    let a=ring.at(-1);
    for(let i=0;i<ring.length;i++) {
      const b=ring[i],q=projectPoint(p,a,b),d=distance2(p,q);
      if(d<best) {
        const dx=b[0]-a[0],dy=b[1]-a[1],face=dryFace(shapes,q,dx,dy);
        if(face) {
          const angle=Math.atan2(dy,dx)*180/Math.PI+(face>0?180:0);
          best=d;match={point:q,angle,ring,i,face};
        }
      }
      a=b;
    }
  }
  return match;
}

// The two native shoulders each take three cells. A circuit has no shoulders.
const wings=6;
export const rampSize=lanes=>(wings+(lanes??0))*Math.SQRT2;
const rampShape=(point,lanes)=>({type:'ramp',rings:[[point]],lanes});
const endpoints=line=>[line[0],line.at(-1)];
export const rampLoop=s=>s?.arc?.length>=4&&distance2(...endpoints(s.arc))<1e-8;

// In isometric coordinates the frontage max(|dx|,|dy|) of a segment is
// (|du|+|dv|)/2. Keep the actual turns so a long arc and its short
// complement remain distinguishable after save/open.
const frontage=(a,b)=>(Math.abs(a[0]-b[0])+Math.abs(a[1]-b[1]))/2;
function rampTrack(doc,anchor) {
  const {ring,i,point,face}=anchor,parts=[];
  function follow(sign) {
    let a=point,start=0;
    for(let k=0;k<=ring.length;k++) {
      const j=(i+sign*k+ring.length)%ring.length;
      const b=k===ring.length?point:ring[(j+(sign<0?-1:0)+ring.length)%ring.length];
      const dx=(b[0]-a[0])*sign,dy=(b[1]-a[1])*sign,len=Math.hypot(dx,dy);
      if(!len) continue;
      const n=Math.ceil(len);
      let m=0;
      for(;m<n;m++) {
        const q=lerpPoint(a,b,(m+.5)/n);
        if(!onMap(mapCell(q,doc.w),doc)||dryFace(doc.shapes,q,dx,dy)!==face) break;
      }
      const end=m===n?b:lerpPoint(a,b,m/n),last=start+sign*frontage(a,end);
      if(m) parts.push({a,b:end,start,last});
      if(m<n) return null;
      a=b;start=last;
    }
    return start;
  }
  const length=follow(1);
  if(!length) follow(-1);
  const perimeter=length||ring.reduce((total,b,i)=>total+frontage(ring.at(i-1),b),0);
  const wrap=t=>length&&t<0?t+length:t;
  function at(t) {
    if(!t||length&&Math.abs(t)>=length-1e-7) return point;
    t=wrap(t);
    for(const {a,b,start,last} of parts)
      if((start-t)*(last-t)<=1e-7) return lerpPoint(a,b,clamp((t-start)/(last-start),0,1));
    return null;
  }
  function offset(p,limit=.001,previous=0) {
    let t=null,best=limit**2;
    for(const {a,b,start,last} of parts) {
      const q=projectPoint(p,a,b),d=distance2(p,q);
      if(d>best) continue;
      let u=start+Math.sign(last-start)*frontage(a,q);
      // Unwrap relative to the previous pointer event. Passing the
      // far side keeps increasing the length, returning along it shrinks.
      if(length) u+=Math.round((previous-u)/length)*length;
      else if(Math.abs(previous-u)>perimeter/2) continue;
      if(d<best||t==null||Math.abs(u-previous)<Math.abs(t-previous)) {best=d;t=u;}
    }
    return t;
  }
  function arc(t) {
    const last=at(t);
    if(!last) return null;
    const nodes=[];
    if(length&&t<0) {
      for(let k=parts.length-1;k>=0;k--) if(parts[k].start>length+t+1e-7) nodes.push(parts[k].a);
    } else for(const part of parts)
      if(part.last*t>0&&Math.abs(part.last)<Math.abs(t)-1e-7) nodes.push(part.b);
    // Pointer coordinates can land within a rounding unit of a knot.
    return [point,...nodes.filter(p=>distance2(p,point)>=1e-8&&distance2(p,last)>=1e-8),last];
  }
  return {length,offset,arc,at};
}

const arcLength=arc=>arc.slice(1).reduce((s,p,i)=>s+frontage(arc[i],p),0);
function measuredRamp(track,t) {
  const arc=track.arc(t);
  if(!arc) return null;
  const width=Math.round(Math.abs(t))-(track.length&&Math.abs(t)===track.length?0:wings);
  return {...rampShape(track.at(t/2),Math.max(0,width)),arc};
}

// Hold one end on this visible, continuous cliff. A prior arc seeds the
// winding direction when the opposite handle is resized.
export function rampDrag(doc,start,prior=[]) {
  const anchor=cliffAt(doc.shapes,start,prior.length?1.5:.01);
  if(!anchor) return null;
  const track=rampTrack(doc,anchor);
  const reopen=rampLoop({arc:prior});
  let previous=0;
  for(const p of prior.slice(1)) previous=track.offset(p,1.5,previous)??previous;
  return (p,limit=Infinity,snap=0)=>{
    let t=track.offset(p,limit,previous);
    if(t==null) return null;
    if(track.length) {
      const length=track.length;
      // The single handle of a closed loop can peel it back either way.
      if(reopen&&Math.abs(t)>length) t-=2*Math.sign(t)*length;
      if(Math.abs(t)>length||Math.abs(t)>length/2&&distance2(p,start)<=snap*snap)
        t=Math.sign(t)*length;
    }
    previous=t;
    if(Math.abs(t)<.5) return null;
    const shape=measuredRamp(track,t);
    if(!shape) return null;
    // The measured ends take precedence over older marks in the interval.
    const replace=doc.shapes.filter(s=>{
      if(s.type!=='ramp') return false;
      const u=track.offset(s.rings[0][0],.001,t/2);
      const half=s.arc?arcLength(s.arc)/2:(s.sweep??0)/2;
      return u!=null&&Math.abs(u-t/2)<=Math.abs(t)/2+half+.001;
    });
    return {shape,replace};
  };
}

// Center a typed width or a moved span on the cliff without straightening
// around bends. Keep the original direction for subsequent handle edits.
export function centeredRamp(doc,center,lanes,prior=null) {
  const anchor=cliffAt(doc.shapes,center,1.5);
  if(!anchor) return null;
  const track=rampTrack(doc,anchor);
  let half=(lanes+wings)/2;
  if(prior?.arc) half=arcLength(prior.arc)/2;
  if(track.length&&half*2>=track.length) return measuredRamp(track,track.length);
  const left=track.arc(-half),right=track.arc(half);
  if(!left||!right) return null;
  const arc=[...left.reverse(),...right.slice(1)];
  if(prior?.arc&&distance2(prior.arc[0],arc[0])>distance2(prior.arc[0],arc.at(-1))) arc.reverse();
  return {...rampShape(anchor.point,lanes),arc};
}

// Adjacent automatic single clicks in older drawings are one opening.
// Do not let a hover or a stray click move a precisely dragged endpoint.
export function rampStroke(doc,start,width=null) {
  const near=doc.shapes.filter(s=>s.type==='ramp'&&distance2(s.rings[0][0],start)<=(2*wings+(s.lanes??0))**2);
  const single=(p,lanes,replace=[])=>({shape:rampShape(p,lanes),replace});
  if(width!=null) {
    const old=near.find(s=>distance2(s.rings[0][0],start)<4);
    const center=old?old.rings[0][0]:start;
    if(old?.lanes===width) return {shape:old,replace:[old]};
    if(width>wings) {
      const shape=centeredRamp(doc,center,width);
      if(shape) return {shape,replace:old?[old]:[]};
    }
    return single(center,width,old?[old]:[]);
  }
  if(!near.length) return single(start,null);
  const anchor=cliffAt(doc.shapes,start,.01);
  if(!anchor) return single(start,null);
  const track=rampTrack(doc,anchor),replace=[];
  let left=0,right=0;
  for(const shape of near) {
    const t=track.offset(shape.rings[0][0]);
    if(t==null) continue;
    const half=(shape.sweep??shape.lanes??0)/2;
    if(Math.abs(t)>half+wings) continue;
    if(shape.arc||shape.lanes!=null&&shape.sweep==null) {
      if(Math.abs(t)<=half+wings/2) return {shape,replace:[shape]};
      continue;
    }
    left=Math.min(left,t-half);right=Math.max(right,t+half);
    replace.push(shape);
  }
  const sweep=right-left,lanes=Math.round(sweep);
  if(replace.length===1&&Math.abs(sweep-(replace[0].sweep??0))<.001)
    return {shape:replace[0],replace};
  if(!lanes) return single(start,null,replace);
  const result=single(track.at((left+right)/2),lanes,replace);
  result.shape.sweep=sweep;
  return result;
}

export function applyRamp(shapes,{shape,replace}) {
  if(!replace.length) shapes.push(shape);
  else {
    shapes[shapes.indexOf(replace[0])]=shape;
    for(const old of replace.slice(1)) shapes.splice(shapes.indexOf(old),1);
  }
}

function readPoints(data,min=2,name='道路线条',max=maxRoadPoints) {
  const words=data.trim().split(/[\s,]+/);
  if(words.length<min*2||words.length%2||words.length>2*max||
    !words.every(v=>Number.isFinite(+v)&&Math.abs(+v)<=100000)) throw Error(name+'的坐标点无效或数量超出范围。');
  const points=[];
  for(let i=0;i<words.length;i+=2) points.push([+words[i],+words[i+1]]);
  return points;
}

// Only the preview uses these intervals. Intersect the visible, even-odd
// water polygons with native scanlines and compare adjacent spans. A
// hidden edge, separate pools and equal water levels give no flow arrow.
export function waterFlows({shapes,w,h}) {
  if(new Set(shapes.filter(s=>s.water).map(s=>s.level)).size<2) return [];
  const rows=Array.from({length:w+h+1},()=>[]);
  const native=([u,v])=>[(u+v+.5)/2,(v+.5-u)/2+w];
  let budget=2000000;
  for(const [id,shape] of shapes.entries()) if(!shape.type) for(const ring of shape.rings) {
    let a=native(ring.at(-1));
    for(const pt of ring) {
      const b=native(pt),[p,q]=a[1]<b[1]?[a,b]:[b,a];
      const end=Math.min(rows.length,Math.ceil(q[1]));
      for(let y=Math.max(1,Math.ceil(p[1]));y<end;y++) {
        if(!budget--) return [];
        const x=Math.ceil(p[0]+(q[0]-p[0])*(y-p[1])/(q[1]-p[1]));
        rows[y].push([x,id]);
      }
      a=b;
    }
  }
  const pairs=new Map();
  function meet(a,b,p,q) {
    if(a===b||!shapes[a]?.water||!shapes[b]?.water||shapes[a].level===shapes[b].level) return;
    if(shapes[a].level<shapes[b].level) { [a,b]=[b,a];[p,q]=[q,p]; }
    const key=a+','+b;
    if(!pairs.has(key)) pairs.set(key,{high:shapes[a],low:shapes[b],min:[Infinity,Infinity],max:[-Infinity,-Infinity],flow:[0,0]});
    const t=pairs.get(key);
    for(let k=0;k<2;k++) {
      t.min[k]=Math.min(t.min[k],p[k],q[k]);t.max[k]=Math.max(t.max[k],p[k],q[k]);
      t.flow[k]+=q[k]-p[k];
    }
  }
  let prev=[];
  for(let y=1;y<rows.length;y++) {
    const active=new Set(),current=[],lo=Math.max(y-w+1,w+1-y),hi=Math.min(w+y,w+2*h+1-y);
    let from=lo,last=-1,k=0;
    for(const [x,id] of rows[y].sort((a,b)=>a[0]-b[0])) {
      const past=Math.min(x,hi);
      if(from<past) {
        let top=-1;
        for(const j of active) if(j>top) top=j;
        meet(last,top,[from-1,y],[from,y]);
        while(k<prev.length&&prev[k].past<=from) k++;
        if(shapes[top]?.water) {
          for(let i=k;i<prev.length&&prev[i].from<past;i++) {
            const range=prev[i];
            for(let u=Math.max(from,range.from);u<Math.min(past,range.past);u++)
              meet(range.id,top,[u,y-1],[u,y]);
          }
          current.push({from,past,id:top});
        }
        last=top;from=past;
      }
      if(active.has(id)) active.delete(id);else active.add(id);
    }
    prev=current;
  }
  const flows=[];
  for(const {high,low,min,max,flow} of pairs.values()) {
    const axis=Math.abs(flow[1])>Math.abs(flow[0])?1:0;
    if(!flow[axis]) continue;
    const d=Math.sign(flow[axis]),down=axis?[-d,d]:[d,d];
    const center=cellCenter(min.map((v,i)=>(v+max[i])/2),w);
    const width=clamp(max[1-axis]-min[1-axis]+1,2,20);
    const lip=[-.5,.5].map(k=>[center[0]-k*down[1]*width,center[1]+k*down[0]*width]);
    flows.push({high,low,down,lip,invalid:high.level-low.level!==1});
  }
  return flows;
}

// Gameplay shares the editor's vector operations. Points have one snapped
// vertex, while an area (including any holes) remains one request.
export const buildings={CAOILD:'油井',CAPOWR:'发电厂',CAAIRP:'机场',CAMACH:'机器商店',
  CAOUTP:'前哨站',CATHOSP:'医院',CASLAB:'秘密实验室'};
export const gameplay=k=>['start','ore','tech'].includes(k);
export const gameColor=s=>s.type==='start'?'#193955':s.type==='tech'?'#a74825':
  s.resource==='gems'?'#923490':'#bd8418';
export const snapSite=(p,doc)=>onMap(mapCell(p,doc.w),doc)?cellCenter(mapCell(p,doc.w),doc.w):null;
export const freePlayers=doc=>Array.from({length:doc.players},(_,i)=>i+1)
  .filter(n=>!doc.shapes.some(s=>s.type==='start'&&s.player===n));
export function nextId(doc,type) {
  const ids=new Set(doc.shapes.map(s=>s.id));
  let n=1;
  while(ids.has(type+n)) n++;
  return type+n;
}
export const baseOptions={seed:101,'start-area':800,'terrain-wave':50,connectivity:35,ore:40,
  highways:0,roads:0,slopes:50,veg:50,'surface-density':45,wetness:50,tech:0};
const limits={seed:[0,4294967295],'start-area':[36,4000],tech:[0,1]};
function parseOptions(el,doc) {
  if(doc.options) throw Error('地图参数重复。');
  doc.options={};
  for(const name of el.getAttributeNames()) {
    if(!name.startsWith('data-')||name==='data-type') continue;
    const key=name.slice(5),value=el.getAttribute(name);
    if(['start-fill','ore-fill','tech-fill'].includes(key)) {
      if(!['auto','none'].includes(value)) throw Error('无法识别补齐方式 '+key);
      doc.fill[key.slice(0,-5)]=value==='auto';
      continue;
    }
    if(!Object.hasOwn(baseOptions,key)) throw Error('无法识别地图参数 '+key);
    const [lo,hi]=limits[key]??[0,100];
    if(!/^\d+$/.test(value)||+value<lo||+value>hi) throw Error('地图参数超出范围 '+key);
    doc.options[key]=+value;
  }
}
export const maxOreValue=resource=>65535*11*(resource==='gems'?50:25);
function readGameplay(el,doc) {
  const {type,player,building,resource,placement,count,cells,value,pillars}=el.dataset,id=el.id;
  if(!/^[\w.-]{1,80}$/.test(id)||doc.shapes.some(s=>s.id===id))
    throw Error('玩法对象编号缺失、无效或重复。'+id);
  const exact=el.localName==='circle',s={type,id,exact};
  const fields=['type','placement'];
  if(exact&&(!placement||placement==='exact')) {
    const pos=['cx','cy'].map(k=>el.getAttribute(k));
    const p=pos.every(v=>v?.trim()&&Number.isFinite(+v))&&snapSite(pos.map(Number),doc);
    if(!p) throw Error(id+' 的位置无效或超出地图。');
    s.rings=[[p]];
  } else if(el.localName==='path'&&type!=='start'&&(!placement||placement==='area')) {
    s.rings=parsePath(el.getAttribute('d')||'');
  } else throw Error(id+' 的图形或定位方式无效。');
  if(type==='start') {
    if(!/^[1-8]$/.test(player)||+player>doc.players||!freePlayers(doc).includes(+player))
      throw Error(id+' 的玩家编号重复或超出范围。');
    s.player=+player;fields.push('player');
  } else if(type==='tech') {
    if(!Object.hasOwn(buildings,building)) throw Error(id+' 的科技建筑类型无效。');
    if(!/^\d+$/.test(count??1)||+count<1||+count>(exact?1:64)) throw Error(id+' 的建筑数量无效。');
    s.building=building;s.count=+(count??1);fields.push('building','count');
  } else {
    if(!['ore','gems'].includes(resource)) throw Error(id+' 的矿种无效。');
    if(cells!=null&&(!/^\d+$/.test(cells)||+cells<2||+cells>65535)) throw Error(id+' 的矿格数无效。');
    if(value!=null&&cells!=null) throw Error(id+' 的矿量只能指定价值或格数其中一项。');
    if(value!=null&&(!/^\d+$/.test(value)||+value<1||+value>maxOreValue(resource))) throw Error(id+' 的矿值无效。');
    if(pillars!=null&&(!/^\d+$/.test(pillars)||+pillars>7281||(+pillars&&resource==='gems'))) throw Error(id+' 的矿柱数量无效，矿柱只适用于普通矿。');
    if(!exact&&value!=null) doc.legacyOreValue=true;
    s.resource=resource;s.cells=cells==null?null:+cells;s.value=!exact||value==null?null:+value;
    s.pillars=+(pillars??0);
    fields.push('resource','cells','value','pillars');
  }
  if(type!=='start') {
    s.owner=el.dataset.for??'';fields.push('for');
  }
  for(const key of Object.keys(el.dataset)) if(!fields.includes(key)) throw Error(id+' 的属性不受支持 '+key);
  return s;
}
function gameElement(s) {
  let attrs='id="'+s.id+'" data-type="'+s.type+'"';
  if(s.type==='start') attrs+=' data-player="'+s.player+'"';
  if(s.type==='tech') attrs+=' data-building="'+s.building+'"'+(s.exact?'':' data-count="'+s.count+'"');
  if(s.type==='ore') {
    if(!s.exact&&s.value!=null) throw Error(s.id+' 的圈选范围不能指定价值。');
    if(s.pillars&&s.resource==='gems') throw Error(s.id+' 的宝石矿不能放矿柱。');
    if(s.value!=null&&s.cells!=null) throw Error(s.id+' 的矿量不能同时指定价值和格数。');
    attrs+=' data-resource="'+s.resource+'"'+(s.value?' data-value="'+s.value+'"':s.cells?' data-cells="'+s.cells+'"':'');
  }
  if(s.type==='ore'&&s.pillars) attrs+=' data-pillars="'+s.pillars+'"';
  if(s.owner) attrs+=' data-for="'+s.owner+'"';
  if(s.exact) {
    const [x,y]=s.rings[0][0];
    return '<circle '+attrs+' data-placement="exact" cx="'+x+'" cy="'+y+'" r="3" fill="'+gameColor(s)+'" stroke="white"/>';
  }
  return '<path '+attrs+' fill="'+gameColor(s)+'" fill-opacity=".4" fill-rule="evenodd" stroke="'+gameColor(s)+'" d="'+pathData(s.rings)+'"/>';
}
export function serialize({w,h,players,shapes,starts,fill={},options}) {
  const lines=['<svg xmlns="http://www.w3.org/2000/svg" data-terrain-version="2" data-width="'+w+
    '" data-height="'+h+'" data-players="'+players+'" viewBox="0 0 '+2*w+' '+2*h+'">',
    '<rect data-type="background" width="100%" height="100%" fill="'+colors[1]+'"/>'];
  const params=Object.entries(options??{}).map(([key,v])=>'data-'+key+'="'+v+'"');
  for(const type of ['start','ore','tech']) {
    const enabled=fill[type]??(type!=='tech'||!!options?.tech);
    params.push('data-'+type+'-fill="'+(enabled?'auto':'none')+'"');
  }
  lines.push('<metadata data-type="options" '+params.join(' ')+'/>');
  for(const s of shapes) {
    if(gameplay(s.type)) continue;
    if(s.type==='ramp') {
      const [u,v]=rounded(s.rings[0])[0],[x,y]=mapCell([u,v],w);
      const width=s.lanes==null?'':' data-lanes="'+s.lanes+'"';
      const via=s.arc?.length>2?' data-via="'+numberList(s.arc.slice(1,-1))+'"':'';
      const extent=s.arc?' data-ends="'+numberList(endpoints(s.arc))+'"'+via:
        s.sweep==null?'':' data-sweep="'+svgNumber(s.sweep)+'"';
      lines.push('<circle data-type="ramp" data-x="'+x+'" data-y="'+y+'"'+width+extent+' cx="'+u+'" cy="'+v+
        '" r="2" fill="#ffbc67" stroke="#664022"/>');
    } else if(roadType(s.type)) {
      const highway=s.type==='highway',nodes=rounded(s.rings[0]);
      if(nodes.length>maxRoadPoints) throw Error('道路节点超过 8192 个，请分段绘制。');
      const smooth=!highway&&!s.linear;
      const anchors=smooth?' data-nodes="'+numberList(nodes)+'"':'';
      lines.push('<polyline data-type="'+s.type+'"'+anchors+' points="'+numberList(smooth?roadCurve(nodes):nodes)+
        '" fill="none" stroke="'+(highway?'#545e65':'#996540')+'" stroke-width="'+(highway?4:2)+
        '" stroke-linecap="'+(highway?'butt':'round')+'" stroke-linejoin="'+(highway?'miter':'round')+'"/>');
    } else lines.push('<path data-type="'+(s.water?'water':'land')+'" data-level="'+s.level+
      '" fill="'+fillOf(s)+'" fill-rule="evenodd" d="'+pathData(s.rings)+'"/>');
  }
  for(const p of starts) {
    const [u,v]=cellCenter(p,w);
    lines.push('<circle data-type="start" data-x="'+p[0]+'" data-y="'+p[1]+'" cx="'+u+'" cy="'+v+
      '" r="2" fill="white" stroke="#142739"/>');
  }
  for(const s of shapes) if(gameplay(s.type)) lines.push(gameElement(s));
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
  const v2=root.dataset.terrainVersion==='2';
  if((!v2&&root.dataset.terrainVersion!=='1')||root.hasAttribute('transform')) throw Error('不支持该版本或坐标变换。');
  const w=+root.dataset.width,h=+root.dataset.height,players=+root.dataset.players;
  const doc={w,h,players,shapes:[],starts:[]};
  if(![w,h,players].every(Number.isInteger)||w<12||h<12||w+h>511||players<0||players>8||
     root.getAttribute('viewBox')?.trim().split(/[\s,]+/).map(Number).join()!==[0,0,2*w,2*h].join())
    throw Error('地图尺寸、人数或 viewBox 无效。');
  if(v2) doc.fill={};
  for(const el of root.children) {
    if(el.hasAttribute('transform')||el.children.length) throw Error('请先展开分组和变换。');
    const {type,level,x,y}=el.dataset;
    if(!v2&&type==='start'&&(el.hasAttribute('data-player')||el.hasAttribute('data-placement')))
      throw Error('固定出生点需要 SVG 地形版本 2。');
    if(v2&&el.localName==='metadata'&&type==='options') parseOptions(el,doc);
    else if(v2&&gameplay(type)&&(type!=='start'||el.hasAttribute('data-player')||el.hasAttribute('data-placement')))
      doc.shapes.push(readGameplay(el,doc));
    else if(el.localName==='path'&&['land','water'].includes(type)&&/^[0-4]$/.test(level)) {
      // Older SVGs may include a level above the workbench palette.
      if(+level>maxLevel) doc.limitedLevels=true;
      for(const rings of separate(parsePath(el.getAttribute('d')||'')))
        doc.shapes.push({water:type==='water',level:Math.min(+level,maxLevel),rings});
      if(doc.shapes.length>4096) throw Error('区域数量超过 4096。');
    } else if(el.localName==='circle'&&type==='ramp') {
      if(![+x,+y].every(Number.isInteger)||Math.abs(x-y)>=w||+x + +y<=w||+x + +y>w+2*h)
        throw Error('坡口超出地图。');
      const p=['cx','cy'].map(k=>+el.getAttribute(k));
      const point=mapCell(p,w).join() === [+x,+y].join()?p:cellCenter([+x,+y],w);
      const lanes=el.dataset.lanes;
      if(lanes!=null&&(!/^\d+$/.test(lanes)||!Number.isSafeInteger(+lanes))) throw Error('坡口宽度超出范围。');
      const ramp=rampShape(point,lanes==null?null:+lanes);
      const sweep=+el.dataset.sweep;
      if(sweep>0&&ramp.lanes===Math.round(sweep))
        ramp.sweep=sweep;
      if(el.hasAttribute('data-via')&&!el.hasAttribute('data-ends')) throw Error('沿崖路径缺少坡口两端。');
      if(el.hasAttribute('data-ends')) {
        const ends=readPoints(el.dataset.ends,2,'坡口两端');
        const via=el.dataset.via?readPoints(el.dataset.via,1,'沿崖路径',Infinity):[];
        if(ends.length!==2||lanes==null||![...ends,...via].every(p=>onMap(mapCell(p,w),doc)))
          throw Error('坡口两端需要在图内，并指定坡面宽度。');
        ramp.arc=[ends[0],...via,ends[1]];
      }
      doc.shapes.push(ramp);
    } else if(el.localName==='polyline'&&roadType(type)) {
      const linear=!el.dataset.nodes,points=readPoints(el.dataset.nodes||el.getAttribute('points')||'');
      if(type==='highway') {
        const cells=points.map(p=>mapCell(p,w));
        const axial=cells.every(([x,y],i)=>!i||x===cells[i-1][0]||y===cells[i-1][1]);
        const shape={type,rings:[cells.map(c=>cellCenter(c,w))]};
        if(!axial) {
          const samples=readPoints(el.getAttribute('points')||'');
          shape.legacy=samples.every(p=>onMap(mapCell(p,w),doc))?samples:points;
        }
        doc.shapes.push(shape);
      } else doc.shapes.push({type,rings:[points],linear});
    } else if(el.localName==='circle'&&type==='start') {
      if(![+x,+y].every(Number.isInteger)||Math.abs(x-y)>=w||+x + +y<=w||+x + +y>w+2*h)
        throw Error('出生位置超出地图。');
      doc.starts.push([+x,+y]);
    } else if(el.localName!=='rect'||type!=='background') throw Error('发现无法识别的地形元素。');
  }
  if(doc.shapes.filter(s=>gameplay(s.type)).length>512) throw Error('玩法对象超过 512 个。');
  for(const shape of doc.shapes) if(shape.owner&&!doc.shapes.some(s=>s.type==='start'&&s.id===shape.owner))
    throw Error(shape.id+' 引用了不存在的出生点 '+shape.owner);
  if(doc.starts.length&&doc.starts.length!==players) throw Error('出生位置和玩家人数不一致。');
  // Older studio files saved a row of overlapping automatic stamps.
  // Replay just those clicks on the finished terrain. Leave deliberately
  // sized openings, unrelated objects and the source file untouched.
  const automatic=doc.shapes.filter(s=>s.type==='ramp'&&s.lanes==null);
  if(automatic.length>1) {
    const shapes=doc.shapes.filter(s=>!s.type);
    const count=shapes.length;
    for(const old of automatic) {
      const stroke=rampStroke({w,h,shapes},old.rings[0][0]);
      if(stroke?.replace.length) applyRamp(shapes,stroke);
      else shapes.push(old);
    }
    const merged=shapes.slice(count);
    if(merged.length<automatic.length) {
      doc.shapes=doc.shapes.filter(s=>s.type!=='ramp'||s.lanes!=null).concat(merged);
      doc.joinedRamps=automatic.length-merged.length;
    }
  }
  return doc;
}

export function segmentDistance2(p,a,b) {
  return distance2(p,projectPoint(p,a,b));
}

// Iterative Douglas-Peucker on an open stroke or two chains of a closed ring.
export function simplify(ring,tolerance,open=false) {
  if(ring.length<(open?3:4)||!tolerance) return ring;
  let pivot=1;
  for(let i=2;i<ring.length;i++) if(distance2(ring[0],ring[i])>distance2(ring[0],ring[pivot])) pivot=i;
  if(open) pivot=ring.length-1;
  const pts=open?ring:[...ring,ring[0]],keep=new Set([0,pivot]),stack=[[0,pivot]];
  if(!open) stack.push([pivot,ring.length]);
  while(stack.length) {
    const [a,b]=stack.pop();
    let cut=-1,max=tolerance*tolerance;
    for(let i=a+1;i<b;i++) {
      const d=segmentDistance2(pts[i],pts[a],pts[b]);
      if(d>max) {max=d;cut=i;}
    }
    if(cut!==-1) {keep.add(cut);stack.push([a,cut],[cut,b]);}
  }
  return open||keep.size>=3 ? ring.filter((_,i)=>keep.has(i)) : ring;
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
