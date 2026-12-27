// Run with Node 22.7 or later. No browser or third-party packages required.
import assert from 'node:assert/strict';
import {test} from 'node:test';
import {
  materials, maxLevel, linkedImageSize, surfaceAt, waterFlows, roadCurve, roadPoints, highwayStroke,
  trailStroke, trailContact, trailPenPoint, roadLinks, followRoad, moveHighwayNode, moveHighway, spacedHighway, cliffAt, centeredRamp, rampLoop, rampDrag, rampStroke, applyRamp,
  distance2, cellCenter, mapCell, snapEdge, separate, simplify, outlines, parsePath, pathData, paletteOf,
  vectorize, fillOf, layer, serialize, example, freePlayers, nextId, snapSite, baseOptions
} from './geometry.js';

test('linked import dimensions use either axis of the original image',()=>{
  const source={width:606,height:390};
  assert.deepEqual(linkedImageSize(source,'width',256),{width:256,height:165});
  assert.deepEqual(linkedImageSize(source,'height',130),{width:202,height:130});
  assert.deepEqual(linkedImageSize({width:390,height:606},'width',130),{width:130,height:202});
  assert.deepEqual(linkedImageSize({width:1920,height:1080},'height',180),{width:320,height:180});
});

test('linked sizes respect integer map dimensions, including the combined limit',()=>{
  assert.deepEqual(linkedImageSize({width:1,height:1},'width',256),{width:255,height:255});
  assert.deepEqual(linkedImageSize({width:16,height:9},'width',499),{width:327,height:184});
  assert.deepEqual(linkedImageSize({width:9,height:16},'height',499),{width:184,height:327});
  assert.deepEqual(linkedImageSize({width:499,height:12},'height',100),{width:499,height:12});
  assert.equal(linkedImageSize({width:12,height:500},'width',12),null);
  for(const image of [{width:606,height:390},{width:4,height:7},{width:1,height:40}]) {
    for(const axis of ['width','height']) for(let value=1;value<=512;value++) {
      const size=linkedImageSize(image,axis,value);
      const other=axis==='width'?'height':'width';
      assert.ok(size.width>=12&&size.height>=12&&size.width+size.height<=511);
      assert.equal(size[other],Math.round(size[axis]*image[other]/image[axis]));
      if(value!==size[axis]) {
        const p=Math.round(value*image[other]/image[axis]);
        assert.ok(value<12||p<12||value+p>511);
      }
    }
  }
});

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

test('a shift-constrained edge continues across each map border',()=>{
  assert.deepEqual(snapEdge([40,51],[50,39]),[51,40]);
  for(const p of [[170,150],[170,-30],[-50,-30],[-50,150]]) {
    const [u,v]=snapEdge([60,60],p);
    assert.equal(Math.abs(u-60),Math.abs(v-60));
    assert.ok((u<0||u>120)&&(v<0||v>120));
  }
  const rings=[[[-14,-7],[48,-7],[32,34],[-14,25]]];
  assert.deepEqual(parsePath(pathData(rings)),rings);
  const xml=serialize({w:60,h:60,players:0,starts:[],shapes:[layer(0,rings)]});
  assert.match(xml,/viewBox="0 0 120 120"/);
  assert.ok(xml.includes(pathData(rings)));
});

const box=(x,y,w,h)=>[[x,y],[x+w,y],[x+w,y+h],[x,y+h]];
test('water picks the visible level at the first point, through holes and over other water',()=>{
  const shapes=[layer(2,[box(-15,0,120,100)]),layer(3,[box(10,10,80,80),box(20,20,20,20)]),
    {water:true,level:3,rings:[box(60,60,12,12)]},layer(1,[box(65,65,4,4)])];
  assert.deepEqual([[-10,10],[17,16],[23,24],[62,64],[66,66],[150,70]].map(p=>surfaceAt(shapes,p).level),
    [1,2,1,3,0,0]);
});

const water=(level,...rings)=>({water:true,level,rings});
test('flow uses visible adjacent faces regardless of order, overlap or edge angle',()=>{
  const upper=water(1,[[120,58],[165,52],[184,73],[178,113],[160,124],[142,118],[120,96]]);
  const lower=water(0,[[200,151],[175,180],[124,168],[132,127],[148,109],[162,105],[183,113]]);
  for(const shapes of [[upper,lower],[lower,upper]]) {
    const doc={w:160,h:124,players:4,starts:[],shapes};
    const before=structuredClone(doc),flows=waterFlows(doc);
    assert.equal(flows.length,1);
    const {high,low,invalid,lip,down}=flows[0];
    assert.equal(high,upper);assert.equal(low,lower);assert.equal(invalid,false);
    assert.equal(down[1],1);
    assert.equal((lip[1][0]-lip[0][0])*down[0]+(lip[1][1]-lip[0][1])*down[1],0);
    const xml=serialize(doc);
    assert.doesNotMatch(xml,/data-.*fall/);
    assert.equal(xml.match(/<path /g).length,2);
    assert.deepEqual(doc,before);
  }
});

test('a level join needs water on both sides, and a multi-tier drop is flagged',()=>{
  const hi=water(1,box(30,25,42,45)),lo=water(0,box(30,70,42,44));
  const flow=(...shapes)=>waterFlows({w:90,h:83,shapes});
  assert.equal(flow(hi,lo).length,1);
  assert.equal(flow(hi,{...lo,level:1}).length,0);
  assert.equal(flow(hi,water(0,box(30,75,42,44))).length,0);
  assert.equal(flow(hi,lo,layer(1,[box(27,64,50,11)])).length,0);
  assert.equal(flow({...hi,level:2},lo)[0].invalid,true);
  assert.equal(flow(water(1,box(-40,6,34,28)),water(0,box(-40,34,34,50))).length,0);
});

test('ramp anchors use a visible single dry step, with no interference from roads',()=>{
  const hi=layer(2,[box(20,30,90,55)]);
  const road={type:'highway',rings:[[[11,11],[70,120],[113,16]]]};
  assert.deepEqual(cliffAt([hi,road],[49,86],3).point,[49,85]);
  assert.equal(cliffAt([hi],[49,91],3),null);
  assert.equal(cliffAt([hi,water(0,box(31,85,40,12))],[49,85],3),null);
  assert.equal(cliffAt([hi,layer(1,[box(31,72,40,25)])],[49,85],3),null);
  assert.equal(cliffAt([{...hi,level:2}],[49,85],3),null);
  assert.equal(surfaceAt([hi,road],[48,46]).level,1);
});

test('road splines pass through all anchors and keep open ends through simplification and save',()=>{
  const controls=[[37,56],[81,30],[117,60],[149,51]];
  const curve=roadCurve(controls);
  assert.deepEqual(curve[0],controls[0]);assert.deepEqual(curve.at(-1),controls.at(-1));
  assert.ok(curve.length>30);
  for(const p of controls) assert.ok(curve.some(q=>distance2(p,q)<1e-9));
  assert.ok(curve.some(p=>p[1]<36&&p[0]<71));
  assert.deepEqual(simplify([[1,1],[3,3],[4,4],[7,7]],1,true),[[1,1],[7,7]]);
  const shapes=[{type:'trail',rings:[controls]},{type:'ramp',rings:[[[70,90]]]}];
  const xml=serialize({w:92,h:82,players:0,starts:[],shapes});
  assert.ok(xml.includes('<polyline data-type="trail" data-nodes="37,56 81,30 117,60 149,51"'));
  assert.ok(xml.includes('<circle data-type="ramp" data-x="80" data-y="102"'));
  assert.doesNotMatch(xml,/<path |data-divide-falls/);
});

const blank={w:160,h:124,shapes:[],players:0,starts:[]};
test('dragging along the cliff fixes both ends, follows its vertices and works in reverse',()=>{
  const land=layer(2,[[[205.6,51],[189.9,76],[176.5,75.6],[167.6,77.8],[158,80.3],[146.5,83.3],[101.7,58],[110,20]]]);
  const doc={...blank,shapes:[land]};
  const a=cliffAt(doc.shapes,[152,81.5],3).point,b=[176.5,75.6];
  const drag=rampDrag(doc,a),out=drag(b),back=rampDrag(doc,b)(a);
  assert.equal(out.shape.lanes,9);
  assert.deepEqual(out.shape.arc.slice(1,-1),[[158,80.3],[167.6,77.8]]);
  for(const [i,p] of out.shape.arc.entries())
    assert.ok(distance2(p,back.shape.arc.at(-1-i))<1e-10);
  assert.deepEqual(mapCell(out.shape.rings[0][0],160),[122,117]);
  assert.equal(drag([166,78]).shape.lanes,3);
  assert.ok(drag([187,76]).shape.lanes>9);
  assert.deepEqual(drag([187,76]).shape.arc[0],a);
  assert.equal(drag(a),null);
  assert.equal(doc.shapes.length,1);
  applyRamp(doc.shapes,out);
  const xml=serialize(doc);
  assert.match(xml,/data-lanes="9" data-ends="152.0892,81.8419 176.5,75.6"/);
  assert.equal((xml.match(/data-type="ramp"/g)??[]).length,1);
});

test('the ramp follows turns on the same dry rim and stops at water and occlusion',()=>{
  const high=layer(2,[box(40,30,90,55)]);
  const a=[55,85],b=[65,85],doc={...blank,shapes:[high]};
  const track=rampDrag(doc,a);
  assert.deepEqual(track([55,30],1).shape.arc,[[55,85],[40,85],[40,30],[55,30]]);
  assert.deepEqual(rampDrag(doc,[42,85])([40,78],1).shape.arc,[[42,85],[40,85],[40,78]]);
  assert.equal(track(b).shape.lanes,0);
  const other=layer(2,[box(50,89,25,20)]);
  for(const cover of [water(0,box(59,84,3,12)),layer(1,[box(59,71,3,20)])]) {
    const drag=rampDrag({...doc,shapes:[high,cover,other]},a);
    assert.equal(drag(b,1),null);
    assert.ok(drag([65,89]).shape.arc.at(-1)[0]<60);
  }
  const ring=[[75,85],[40,85],[40,30],[130,30],[130,85]];
  const wrap=rampDrag({...doc,shapes:[layer(2,[ring])]},[65,85])([83,85]);
  assert.deepEqual(wrap.shape.arc,[[65,85],[75,85],[83,85]]);
  assert.equal(wrap.shape.lanes,3);
});

test('a new interval replaces overlapping strokes on its own rim, including a closed loop',()=>{
  const ring=box(45,30,150,110),doc={...blank,shapes:[layer(2,[ring])]};
  const left=centeredRamp(doc,[100,30],24);
  const right=centeredRamp(doc,[170,30],8);
  doc.shapes.push(left,right);
  const mark=rampDrag(doc,[123,30])([140,30]);
  assert.deepEqual(mark.replace,[left]);
  applyRamp(doc.shapes,mark);
  const full=centeredRamp(doc,[45,70],300);
  doc.shapes=[doc.shapes[0],full];
  assert.deepEqual(rampDrag(doc,[154,30])([182,30]).replace,[full]);
});

test('dragging around a hill keeps the winding, the closure and the reverse side of the seam',()=>{
  const ring=box(45,30,150,110),doc={...blank,shapes:[layer(2,[ring])]};
  const a=[118,30];
  for(const dir of [1,-1]) {
    const drag=rampDrag(doc,a);
    const winding=dir>0?[ring[1],ring[2],ring[3],ring[0]]:[ring[0],ring[3],ring[2],ring[1]];
    let last=0;
    for(const p of winding) {
      const result=drag(p).shape;
      assert.ok(result.lanes>last);
      assert.deepEqual(result.arc[0],a);
      last=result.lanes;
    }
    const result=drag(a).shape;
    assert.ok(rampLoop(result));
    assert.deepEqual(result.arc,[a,...winding,a]);
    assert.equal(result.lanes,260);
    assert.deepEqual(result.rings,[[[122,140]]]);
    const xml=serialize({...doc,shapes:[...doc.shapes,result]});
    assert.ok(xml.includes('data-ends="118,30 118,30" data-via='));
    const back=drag(winding.at(-1)).shape;
    assert.equal(back.lanes,last);
    assert.ok(!rampLoop(back));
    assert.equal(rampDrag(doc,a,result.arc)(winding.at(-1)).shape.lanes,last);
    const opposite=rampDrag(doc,a,result.arc)(winding[0]).shape;
    assert.deepEqual(opposite.arc,[a,...winding.slice().reverse()]);
    assert.ok(!rampLoop(opposite));
  }
  const mark=centeredRamp(doc,a,45);
  assert.equal(mark.lanes,45);
  assert.deepEqual(mark.arc,[[67,30],a,[169,30]]);
  assert.equal(rampStroke({...doc,shapes:[...doc.shapes,mark]},[160,30]).shape,mark);
  assert.ok(rampLoop(centeredRamp(doc,a,300)));
});

test('a row of adjacent automatic clicks stays one opening, fixed widths stay explicit',()=>{
  const doc={...blank,shapes:[layer(2,[box(20,30,160,55)])]};
  for(const [i,x] of [50,56,62,68,74,80].entries()) {
    const stamp=rampStroke(doc,[x,85]);
    assert.equal(stamp.shape.lanes,[null,3,6,9,12,15][i]);
    applyRamp(doc.shapes,stamp);
    assert.equal(doc.shapes.length,2);
  }
  assert.deepEqual(doc.shapes[1].rings,[[[65,85]]]);
  const same=rampStroke(doc,[65,85]);
  assert.equal(same.shape,doc.shapes[1]);
  for(const n of [0,4,9]) {
    const p=[65,85],manual=rampStroke(doc,p,n);
    assert.equal(manual.shape.lanes,n);
    assert.equal(manual.replace.length,1);
  }
  const drag=rampDrag(doc,[61,85])([77,85]);
  assert.deepEqual(drag.shape.arc,[[61,85],[77,85]]);
  assert.equal(drag.shape.lanes,2);
  assert.equal(drag.replace.length,1);
  assert.equal(rampStroke(doc,[126,85]).replace.length,0);
});

const screen=cells=>cells.map(p=>cellCenter(p,blank.w));
const highway=cells=>({type:'highway',rings:[screen(cells)]});
test('snapped road corners survive jitter, brush sampling, preview and exact SVG save',()=>{
  const raw=screen([[100,175],[115,176],[121,173],[150,175],[151,172],[149,143],[150,109]]);
  const expected=screen([[100,175],[150,175],[150,109]]);
  for(const brush of [false,true]) {
    const {points}=highwayStroke(raw,blank,brush);
    assert.deepEqual(points,expected);
    assert.ok(spacedHighway(points));
    const shape={type:'highway',rings:[points]};
    assert.equal(roadPoints(shape),points);
    const svg=serialize({...blank,shapes:[shape]});
    assert.match(svg,/points="85,114.5 135,164.5 201,98.5"/);
    assert.doesNotMatch(svg,/data-nodes/);
  }
  assert.deepEqual(highwayStroke(screen([[100,175],[107,175],[100,175]]),blank).points,screen([[100,175]]));
  assert.ok(!spacedHighway(screen([[100,175],[100,178]])));
});

test('road endpoints, elbows and drags retain the part beyond the frame',()=>{
  const raw=screen([[100,350],[100,175],[150,175],[150,-20]]);
  for(const brush of [false,true]) {
    assert.deepEqual(highwayStroke(raw,blank,brush).points,raw);
    assert.deepEqual(trailStroke(raw,blank,brush).points,raw);
  }
  const road={type:'highway',rings:[raw]};
  assert.deepEqual(moveHighwayNode(road,0,cellCenter([100,360],160),blank)[0],cellCenter([100,360],160));
  assert.deepEqual(moveHighway(raw,[0,0],[8,8],blank)[0],cellCenter([108,350],160));
  const xml=serialize({...blank,shapes:[road,{type:'trail',rings:[raw]}]});
  assert.match(xml,/points="-90,289.5 85,114.5 135,164.5 330,-30.5"/);
  assert.match(xml,/data-nodes="-90,289.5 85,114.5 135,164.5 330,-30.5"/);
});

test('a branch snaps at the real carrier, either direction, and only if its end touches',()=>{
  const doc={...blank,shapes:[highway([[170,109],[115,109]])]};
  const raw=screen([[150,175],[149,108]]);
  const expected=screen([[150,175],[150,109]]);
  const stem=highwayStroke(raw,doc);
  assert.deepEqual(stem.points,expected);
  assert.deepEqual(stem.snap,expected[1]);
  assert.deepEqual(highwayStroke(expected.slice().reverse(),doc).points,expected.slice().reverse());
  assert.deepEqual(highwayStroke(screen([[100,175],[150,109]]),doc).points,screen([[100,175],[150,175],[150,109]]));
  for(const y of [114,104,85]) {
    const path=screen([[150,175],[150,y]]);
    assert.deepEqual(highwayStroke(path,doc),{points:path,snap:null});
  }
});

test('trail pen snaps close to all eight headings without quantizing arbitrary curves',()=>{
  const from=[142,120];
  for(const [x,y] of [[1,0],[1,1],[0,1],[-1,1],[-1,0],[-1,-1],[0,-1],[1,-1]]) {
    const aligned=[from[0]+35*x,from[1]+35*y];
    const raw=[aligned[0]-y,aligned[1]+x];
    assert.deepEqual(trailPenPoint(from,raw,blank),aligned);
  }
  assert.deepEqual(trailPenPoint(from,[182,133],blank),[182,133]);
  assert.deepEqual(trailPenPoint(from,[182,133],blank,true),[182,120]);
  const host={type:'trail',rings:[[[110,101],[110,190]]]};
  const doc={...blank,shapes:[host]};
  const nearby=[111,122];
  assert.deepEqual(trailPenPoint(null,nearby,doc),[110,122]);
  assert.deepEqual(trailPenPoint(from,nearby,doc,true),nearby);
  assert.deepEqual(trailStroke([from,nearby],doc).snap,[110,122]);
  assert.equal(trailStroke([nearby,from],doc).startHost,'trail');
  host.rings[0][0][0]=92;
  assert.equal(trailContact(doc,nearby),null);
});

test('trail endpoints can snap to a highway while intermediate curved anchors stay free',()=>{
  const doc={...blank,shapes:[highway([[170,109],[115,109]])]};
  const raw=screen([[143,175],[154,160],[142,135],[150,110]]);
  const {points,snap}=trailStroke(raw,doc);
  assert.deepEqual(snap,cellCenter([150,109],160));
  assert.deepEqual(points,[...raw.slice(0,-1),snap]);
  assert.equal(roadPoints({type:'trail',rings:[points]}).length>points.length,true);
  const through=raw.concat([cellCenter([150,80],160)]);
  assert.deepEqual(trailStroke(through,doc),{points:through,snap:null});
});

test('a trail snaps to the visible curve from either end and follows edits between its anchors',()=>{
  const host={type:'trail',rings:[[[20,86],[89,74],[174,118],[243,95],[293,110]]]};
  const doc={...blank,shapes:[host]};
  const raw=[[124,224],[110,182],[135,136],[140,103]];
  const {points,snap,host:kind}=trailStroke(raw,doc);
  assert.equal(kind,'trail');
  assert.ok(distance2(snap,raw.at(-1))<1&&distance2(snap,raw.at(-1))>0);
  assert.ok(distance2(trailContact(doc,snap).point,snap)<1e-12);
  assert.equal(trailContact(doc,snap,host),null);
  assert.deepEqual(points.slice(0,-1),raw.slice(0,-1));
  for(const brush of [false,true]) {
    assert.deepEqual(trailStroke(raw,doc,brush).snap,snap);
    assert.deepEqual(trailStroke(raw.slice().reverse(),doc,brush).points[0],snap);
  }
  const through=raw.concat([[142,45]]);
  assert.deepEqual(trailStroke(through,doc),{points:through,snap:null});
  assert.equal(trailContact(doc,host.rings[0][0]),null);
  doc.shapes.push({type:'trail',rings:[points]},{type:'trail',rings:[through]});
  const links=roadLinks(doc,0),original=structuredClone(host);
  assert.equal(links.length,1);
  host.rings[0][1]=[70,58];
  followRoad(doc,links,host);
  const moved=points.at(-1);
  assert.ok(distance2(moved,snap)>1);
  assert.ok(distance2(trailContact({...doc,shapes:[host]},moved).point,moved)<1e-8);
  assert.deepEqual(through.at(-1),[142,45]);
  followRoad(doc,links,original);
  assert.deepEqual(points.at(-1),snap);
});

test('snap to the closer road, leave off-map contacts and unrelated endpoints alone',()=>{
  const trail={type:'trail',linear:true,rings:[screen([[110,106],[170,106]])]};
  const doc={...blank,shapes:[trail,highway([[110,109],[170,109]])]};
  for(const [y,type] of [[107,'trail'],[108,'highway']]) {
    const hit=trailContact(doc,cellCenter([150,y],160));
    assert.equal(hit.type,type);
  }
  assert.equal(trailContact(doc,cellCenter([150,118],160)),null);
  const outside=screen([[110,320],[180,320]]);
  assert.equal(trailContact({...blank,shapes:[{type:'trail',rings:[outside]}]},cellCenter([150,320],160)),null);
});

test('dragging a highway elbow preserves grid axes and moving a road preserves corner spacing',()=>{
  const road=highway([[100,175],[150,175],[150,109]]);
  assert.deepEqual(moveHighwayNode(road,1,cellCenter([140,170],160),blank),
    screen([[100,170],[140,170],[140,109]]));
  assert.equal(moveHighwayNode(road,1,cellCenter([101,175],160),blank),null);
  assert.deepEqual(moveHighway(road.rings[0],[40,40],[44,48],blank),screen([[106,177],[156,177],[156,111]]));
  const extra=highway([[100,175],[120,175],[135,175],[150,175],[150,109]]);
  assert.deepEqual(moveHighwayNode(extra,1,cellCenter([118,170],160),blank),
    screen([[100,170],[118,170],[135,170],[150,170],[150,109]]));
  assert.ok(!spacedHighway(screen([[100,175],[110,172]])));
});

test('moving a carrier follows both stems, but leaves a through stroke and an unrelated end alone',()=>{
  const host=highway([[170,109],[115,109]]);
  const doc={...blank,shapes:[highway([[130,109],[130,142]]),host,highway([[150,175],[150,109]]),
    highway([[140,170],[140,70]]),highway([[157,150],[157,114]])]};
  const original=structuredClone(doc);
  const links=roadLinks(doc,1);
  assert.equal(links.length,2);
  followRoad(doc,links,highway([[170,103],[115,103]]));
  assert.deepEqual(doc.shapes[0].rings[0][0],cellCenter([130,103],160));
  assert.deepEqual(doc.shapes[2].rings[0][1],cellCenter([150,103],160));
  assert.deepEqual(doc.shapes.slice(3),original.shapes.slice(3));
  followRoad(doc,links,host);
  assert.deepEqual(doc,original);
});

test('ramp widths distinguish automatic from the narrowest and an explicit tread width',()=>{
  for(const lanes of [null,0,1,5,9]) {
    const xml=serialize({...blank,shapes:[{type:'ramp',rings:[screen([[130,146]])],lanes}]});
    if(lanes===null) assert.doesNotMatch(xml,/data-lanes=/);
    else assert.ok(xml.includes('data-lanes="'+lanes+'"'));
  }
});

test('dense road guides preserve each editable anchor within the native point budget',()=>{
  const anchors=Array.from({length:800},(_,i)=>[i%2?288:23,25+.2*i]);
  const curve=roadCurve(anchors);
  assert.ok(curve.length<=8192);
  assert.deepEqual(curve.filter(p=>p[0]===23||p[0]===288),anchors);
  const refs=new Set(curve);
  assert.ok(anchors.every(p=>refs.has(p)));
});

test('linear paths preserve subpaths and reject partial or unsupported commands',()=>{
  assert.deepEqual(parsePath(' M0,0 12 2 L 1.5 3z'),[[[0,0],[12,2],[1.5,3]]]);
  for(const d of ['', 'M0 0 L1 2', 'M0 0L1 2Z', 'M0 0Q1 2 3 4Z', 'M0 0LNaN 5L1 2Z', 'M0 0L4 5L2 6Ztext'])
    assert.throws(()=>parsePath(d));
  assert.equal(simplify([[0,0],[1,0],[3,0],[3,2],[0,2]],.1).length,4);
});

const params={mode:'height',thresholds:[55,125,188,235],smooth:0,minimum:0,gap:0};
const pixels=colors=>new Uint8ClampedArray(colors.flatMap(c=>c.length===4?c:[...c,255]));
const gray=values=>pixels(values.map(v=>[v,v,v]));
test('grayscale thresholds include the boundary and allow an unused upper tier',()=>{
  const {shapes}=vectorize(gray([54,55,124,125,187,188,234,235,255]),9,1,params);
  assert.deepEqual(shapes.map(s=>area(s.rings[0])/4),[1,6,4,2]);
  assert.deepEqual(shapes.map(s=>s.level),[0,1,2,3]);
  assert.throws(()=>vectorize(gray([100]),1,1,{...params,thresholds:[120,100]}));
  const disabled=vectorize(gray([255]),1,1,{...params,thresholds:[50,125,188,256]});
  assert.equal(disabled.shapes.at(-1).level,2);
});

test('the workbench caps colour and grayscale terrain at three tiers',()=>{
  assert.equal(maxLevel,3);
  assert.deepEqual(materials,['水域','平原','一级高地','二级高地','三级高地']);
  assert.throws(()=>vectorize(gray([255]),1,1,{...params,thresholds:[10,20,30,40,50]}));
  const {shapes}=vectorize(gray([255]),1,1,{...params,mode:'color',palette:[{rgb:[255,255,255],kind:4}]});
  assert.deepEqual(shapes.map(s=>s.level),[1,2,3]);
  for(const s of shapes) assert.match(fillOf(s),/^#[0-9a-f]{6}$/);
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

test('a fixed assignment shares the map with old hints but reserves only its own number',()=>{
  const doc={w:160,h:124,players:4,starts:[[105,100],[111,112],[120,90],[99,130]],shapes:[]};
  assert.deepEqual(freePlayers(doc),[1,2,3,4]);
  const p=snapSite([166.2,90.45],doc);
  assert.deepEqual(p,cellCenter(mapCell([166.2,90.45],doc.w),doc.w));
  assert.equal(snapSite([0,-5],doc),null);
  doc.shapes.push({id:'start1',type:'start',player:3,exact:true,rings:[[p]]});
  assert.deepEqual(freePlayers(doc),[1,2,4]);
  const xml=serialize(doc);
  assert.equal(xml.match(/data-type="start" data-x=/g).length,4);
  assert.match(xml,/id="start1" data-type="start" data-player="3" data-placement="exact" cx="167" cy="90\.5"/);
  assert.equal(nextId(doc,'start'),'start2');
  doc.shapes.pop();
  assert.deepEqual(freePlayers(doc),[1,2,3,4]);
});

test('v2 saves seed, independent fill choices, attributed ore and both technology placements',()=>{
  const ring=[[30,40],[62,40],[62,80],[30,80]];
  const doc={w:100,h:100,players:8,starts:[],options:{...baseOptions,seed:202,ore:0},
    fill:{start:true,ore:false,tech:false},shapes:[
      {id:'p1',type:'start',player:1,exact:true,rings:[[[100,99.5]]]},
      {id:'patch',type:'ore',resource:'gems',owner:'p1',cells:20,rings:[ring]},
      {id:'ore1',type:'ore',resource:'ore',exact:true,rings:[[[111,122.5]]]},
      {id:'tech1',type:'tech',building:'CAOILD',count:2,rings:[ring]},
      {id:'generator',type:'tech',building:'CAPOWR',exact:true,rings:[[[144,133.5]]]}
    ]};
  const priced=structuredClone(doc);
  priced.shapes[2].value=10000;
  assert.match(serialize(priced),/id="ore1" data-type="ore" data-resource="ore" data-value="10000"/);
  priced.shapes[2].pillars=3;
  assert.match(serialize(priced),/data-value="10000" data-pillars="3"/);
  priced.shapes[2].resource='gems';
  assert.match(serialize(priced),/data-resource="gems" data-value="10000" data-pillars="3"/);
  priced.shapes[2].exact=false;
  assert.throws(()=>serialize(priced),/圈选范围/);
  priced.shapes[2].exact=true;
  priced.shapes[2].cells=24;
  assert.throws(()=>serialize(priced),/不能同时/);
  assert.equal(nextId(doc,'tech'),'tech2');
  const xml=serialize(doc);
  assert.match(xml,/data-terrain-version="2"/);
  assert.match(xml,/data-seed="202".*data-ore="0".*data-start-fill="auto" data-ore-fill="none" data-tech-fill="none"/);
  assert.match(xml,/<path id="patch" data-type="ore" data-resource="gems" data-cells="20" data-for="p1"/);
  assert.match(xml,/<circle id="ore1" data-type="ore" data-resource="ore" data-placement="exact"/);
  assert.match(xml,/<path id="tech1" data-type="tech" data-building="CAOILD" data-count="2"/);
  assert.match(xml,/<circle id="generator" data-type="tech" data-building="CAPOWR" data-placement="exact"/);
  assert.deepEqual(surfaceAt(doc.shapes,[51,60]),{water:false,level:0});
  assert.equal(serialize({...doc,options:{...doc.options,seed:101}}),xml.replace('data-seed="202"','data-seed="101"'));
});
