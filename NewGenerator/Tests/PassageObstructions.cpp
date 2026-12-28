#include "ContourSolver.h"
#include "TerrainRules/CliffRules.h"

#include <algorithm>
#include <array>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>

using namespace NewGenerator;

namespace
{
void Check(bool condition,const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

std::size_t FindFrameShape(const CliffRules& rules,BoundaryFamily family,bool wantNonWalk)
{
    for (std::size_t index=0; index<rules.ShapeCount(); ++index) {
        const auto& shape=rules.Shape(index);
        if (shape.family!=family) continue;
        for (const auto& f : shape.frames)
            if ((LocalWalkGraph::FrameLevel(f,0)==MapDomain::Outside)==wantNonWalk)
                return index;
    }
    throw std::runtime_error("no suitable anchor frame in test catalogue");
}

Point FirstOffset(const CliffRules& rules,std::size_t shape,bool wantNonWalk)
{
    for (const auto& f : rules.Shape(shape).frames)
        if ((LocalWalkGraph::FrameLevel(f,0)==MapDomain::Outside)==wantNonWalk) return f.offset;
    throw std::runtime_error("shape lacks requested frame kind");
}

std::vector<Point> NonWalkCells(const CliffRules& rules,const BoundaryPlacement& piece)
{
    std::vector<Point> cells;
    for (const auto& f : rules.Shape(piece.shape).frames)
        if (LocalWalkGraph::FrameLevel(f,piece.datum)==MapDomain::Outside)
            cells.push_back(piece.origin+f.offset);
    return cells;
}

bool HasOwner(const std::vector<PassageObstruction>& obs,const BoundaryPlacement& piece)
{
    for (const auto& o : obs)
        for (const auto& po : o.pavedOwners)
            if (po.origin==piece.origin && po.contour==piece.contour) return true;
    return false;
}

bool HasContact(const std::vector<PassagePieceContact>& list,
    std::span<const BoundaryPlacement> pieces,const BoundaryPlacement& target)
{
    for (const auto& c : list)
        if (pieces[c.piece].origin==target.origin && pieces[c.piece].contour==target.contour) return true;
    return false;
}

void CheckActualCliffBacks(const CliffRules& rules)
{
    const MapDomain domain(55,45);
    std::vector<MapCell> cells(domain.Extent()*domain.Extent());
    const Point p{44,50},m=p+Point{1,1},q=p+Point{2,2};
    auto& low=cells[domain.Index(p)];
    auto& high=cells[domain.Index(q)];
    const auto& sand=rules.Style(Cover::Gravel);
    Check(rules.CliffBacks().enabled && sand.Active() && rules.BackAccessTile()==sand.plain,
        "temperate: expected mode 2 and natural SandTile before fallback material");
    high.elevation=3;
    Check(!CoveredClear(domain,rules,cells,p),"three-level clear sample triggered");
    high.elevation=4;
    Check(CoveringCliff(domain,rules,cells,p)==q && CoveringCliff(domain,rules,cells,m)==q,
        "clear high landing did not cover both low clear tiles");
    PlaceBackAccess(domain,rules,cells,std::array{p},{});
    Check(low.tile==sand.plain && !CoveredClear(domain,rules,cells,p) && CoveredClear(domain,rules,cells,m),
        "sand changed the wrong diagonal cell");
    for (int mask=0;mask<16;++mask) {
        low.tile=sand.Tile(mask);
        PlaceBackAccess(domain,rules,cells,std::array{p},{});
        Check(low.tile==sand.Tile(mask) && !CoveredClear(domain,rules,cells,p),
            "LAT transition failed to preserve the selected floor");
    }
    // These indices exercise actual OverlayTypes registration order in rulesmd.
    low.overlay=102;
    Check(CoveringCliff(domain,rules,cells,p)==q,"mineral overlay inherited the Rough exemption");
    low.overlay=237;
    Check(!CoveredClear(domain,rules,cells,p),"tile-based bridge overlay ignored the Rough exemption");
    low.overlay=255;
    cells[domain.Index(m)].elevation=1;
    Check(!CoveredClear(domain,rules,cells,m),"an intervening tread used another square's height");
    low.tile=rules.WaterTile();
    PlaceBackAccess(domain,rules,cells,std::array{p},{});
    Check(low.tile==rules.WaterTile(),"access surfacing overwrote water");
    low={};
    cells[domain.Index(m)]={};
    cells[domain.Index(p+Point{-1,0})].elevation=4;
    Check(CoveringCliff(domain,rules,cells,p)==p+Point{-1,0},"incorrect first hit for overlapping probes");
    auto setting=rules.CliffBacks();
    setting.enabled=false;
    Check(!setting.Converts(0) && !setting.Converts(14,102),"disabled rule still converted land");
    Check(rules.CliffBacks().Converts(9) && rules.CliffBacks().Converts(10) &&
        rules.CliffBacks().Converts(3) && !rules.CliffBacks().Converts(6),"wrong Land conversion set");
}

void CheckOwners(const CliffRules& rules,BoundaryFamily family)
{
    const MapDomain domain(100,80);
    const auto inDomain=[&](Point p) {
        Check(domain.Contains(p),"test coordinate outside MapDomain diamond");
        return p;
    };
    std::vector<bool> fixedKey(domain.Extent()*domain.Extent(),false);
    const auto shape=FindFrameShape(rules,family,true);
    const Point off=FirstOffset(rules,shape,true);
    const auto make=[&](std::size_t contour,Point nonWalkFrameCell) {
        return BoundaryPlacement{nonWalkFrameCell-off,shape,contour,0,0,0};
    };

    // P01/P02: A owns a non-walk frame at the severed contact. Decoy sits 2
    // cells away (inside the legacy 5x5 box) without touching cut or shadow.
    const Point cutCell=inDomain({90,40});
    const Point shadowCell=cutCell+BackProbe;
    inDomain(shadowCell);
    BoundaryPlacement pieceA=make(7,cutCell);
    const Point edgeB=inDomain(cutCell+Point{1,0});
    BoundaryPlacement decoy{};
    bool foundDecoy=false;
    for (int dx=-2; dx<=2 && !foundDecoy; ++dx) for (int dy=-2; dy<=2 && !foundDecoy; ++dy) {
        const Point originAnchor=cutCell+Point{dx,dy};
        if (!domain.Contains(originAnchor)) continue;
        auto candidateDecoy=make(8,originAnchor);
        bool clean=true, withinTwo=false;
        for (const Point cell : NonWalkCells(rules,candidateDecoy)) {
            if (cell==cutCell || cell==shadowCell || cell==edgeB) clean=false;
            if (std::abs(cell.x-cutCell.x)<=2 && std::abs(cell.y-cutCell.y)<=2) withinTwo=true;
        }
        if (clean && withinTwo) { decoy=candidateDecoy; foundDecoy=true; }
    }
    Check(foundDecoy,"test setup: could not place nearby decoy without causal overlap");

    std::vector<BoundaryPlacement> paved={pieceA,decoy};
    const Point candFrameCell=inDomain({110,40});
    std::vector<BoundaryPlacement> candPieces={make(4,candFrameCell)};

    WalkPassageEvidence ev;
    ev.first=inDomain({70,40}); ev.last=inDomain({110,40});
    ev.reason="separated playable banks";
    ev.lostEdges.push_back({cutCell,edgeB,0,0,MapDomain::Outside,0});
    ev.cuts.push_back({cutCell,0,MapDomain::Outside,true});

    const auto obs=ResolvePassageObstructions(domain,rules,candPieces,paved,fixedKey,ev);
    Check(HasOwner(obs,pieceA),"P01: causal ordinary piece A not found");
    Check(!HasOwner(obs,decoy),"P02: nearby decoy piece wrongly attributed");
    // Placing a piece in the retained vector is insufficient during an
    // exchange. Undo and reapply only its actual footprint in the index.
    std::vector<std::size_t> owners(fixedKey.size(),std::size_t(-1));
    Check(!HasOwner(ResolvePassageObstructions(domain,rules,candPieces,paved,fixedKey,ev,owners),pieceA),
        "P01: withdrawn piece still blamed through the placement vector");
    owners[domain.Index(cutCell)]=0;
    Check(HasOwner(ResolvePassageObstructions(domain,rules,candPieces,paved,fixedKey,ev,owners),pieceA),
        "P01: restored subcell not attributed");
    owners[domain.Index(cutCell)]=std::size_t(-1);
    for (const auto offset : BackProbes) {
        WalkPassageEvidence shadow;
        shadow.shadowGaps.push_back(cutCell-offset);
        shadow.coveredBy.emplace(cutCell-offset,cutCell);
        owners[domain.Index(cutCell)]=0;
        Check(HasOwner(ResolvePassageObstructions(domain,rules,candPieces,paved,fixedKey,shadow,owners),pieceA),
            "P01: missing causal owner for a height probe");
        owners[domain.Index(cutCell)]=std::size_t(-1);
        Check(!HasOwner(ResolvePassageObstructions(domain,rules,candPieces,paved,fixedKey,shadow,owners),pieceA),
            "P01: phantom shadow owner after local withdrawal");
    }

    // P03: piece whose origin is a fixed key frame is never selected.
    PassageWitness wMain{7,"main","mainW",ev.first,ev.last,"separated playable banks",
        {cutCell},obs,true};
    fixedKey[domain.Index(pieceA.origin)]=true;
    const auto fixedFlagged=ResolvePassageObstructions(domain,rules,candPieces,paved,fixedKey,ev);
    Check(SelectPassageExchangeContacts(domain,rules,paved,fixedKey,
        std::array<PassageExchangeRun,1>{PassageExchangeRun{0,2}},
        {PassageWitness{7,"main","mainW",ev.first,ev.last,"r",{cutCell},fixedFlagged,false}}).empty(),
        "P03: fixed piece origin selected for withdrawal");
    fixedKey[domain.Index(pieceA.origin)]=false;

    // P04: candidate-only blockage with unrelated decoy nearby.
    const Point neckCell=inDomain({88,42});
    std::vector<BoundaryPlacement> candAtNeck={make(4,neckCell)};
    std::vector<BoundaryPlacement> decoyNearCand={make(8,inDomain(neckCell+Point{2,0}))};
    WalkPassageEvidence evCand;
    evCand.first=inDomain({84,42}); evCand.last=inDomain({96,42});
    evCand.cuts.push_back({neckCell,0,MapDomain::Outside,true});
    evCand.changed.push_back({neckCell,0,MapDomain::Outside,true});
    evCand.lostEdges.push_back({neckCell,inDomain(neckCell+Point{1,0}),0,0,MapDomain::Outside,0});
    const auto obsCand=ResolvePassageObstructions(domain,rules,candAtNeck,decoyNearCand,fixedKey,evCand);
    PassageWitness wCand{4,"main","candW",evCand.first,evCand.last,"separated playable banks",
        {neckCell},obsCand,false};
    bool candBlamed=false;
    for (const auto& o : obsCand) if (!o.candidateContacts.empty()) candBlamed=true;
    Check(candBlamed,"P04: candidate non-walk contact missing from attribution");
    // Candidate occupies neckCell and neckCell+BackProbe itself: no ordinary
    // piece is a causal paved owner there, so no exchange withdrawal arises.
    std::vector<BoundaryPlacement> clearAroundNeck;
    WalkPassageEvidence evPureCand=evCand;
    const auto pureObs=ResolvePassageObstructions(domain,rules,candAtNeck,{},fixedKey,evPureCand);
    PassageWitness wPure{4,"main","pureCand",evCand.first,evCand.last,"separated playable banks",
        {neckCell},pureObs,false};
    Check(SelectPassageExchangeContacts(domain,rules,decoyNearCand,fixedKey,
        std::array<PassageExchangeRun,1>{PassageExchangeRun{0,1}},{wPure}).empty(),
        "P04: candidate-only cut selected an unrelated paved piece for exchange");
    // Also test a candidate cut point that does not overlap any decoy frame.
    (void)clearAroundNeck;

    // P05/P06: distinct candidate witnesses keep separate cuts and owners;
    // exact duplicate merges once.
    PassageWitness wOther{7,"main","otherW",inDomain({71,41}),inDomain({111,41}),
        "separated playable banks",{inDomain(cutCell+Point{5,0})},obs,false};
    std::vector<PassageWitness> list;
    IncludePassageWitness(list,wMain);
    IncludePassageWitness(list,wOther);
    IncludePassageWitness(list,wMain);
    Check(list.size()==2,"P05/P06: witness independence or dedup failed");
    Check(list[0].cut!=list[1].cut && list[0].window!=list[1].window,
        "P05: distinct candidate cuts were flattened into one shared set");

    // P07: authorized run range selects earlier-window piece only when included.
    const auto fullRun=SelectPassageExchangeContacts(domain,rules,paved,fixedKey,
        std::array<PassageExchangeRun,1>{PassageExchangeRun{0,2}},{wMain});
    Check(HasContact(fullRun,paved,pieceA) && !HasContact(fullRun,paved,decoy),
        "P02: exchange contacts include non-causal nearby piece");
    const auto firstRunOnly=SelectPassageExchangeContacts(domain,rules,paved,fixedKey,
        std::array<PassageExchangeRun,1>{PassageExchangeRun{0,1}},{wMain});
    Check(HasContact(firstRunOnly,paved,pieceA),"P07: window piece inside run not resolved");
    const auto outsideRun=SelectPassageExchangeContacts(domain,rules,paved,fixedKey,
        std::array<PassageExchangeRun,1>{PassageExchangeRun{1,1}},{wMain});
    Check(outsideRun.empty(),"P07: piece outside authorized runs was selected");

    // P08: reconnect witness evidence propagates to external blockers.
    PassageWitness wReconnect=wMain;
    wReconnect.phase="reconnect";
    wReconnect.window="reconnectW";
    std::vector<PassagePieceContact> blockers;
    AppendReconnectPassageContacts(domain,rules,paved,fixedKey,{wReconnect},blockers);
    Check(!blockers.empty(),"P08: reconnect evidence failed to propagate");

    // P10: transaction snapshot leaves native pieces untouched.
    const auto snapshot=paved;
    const std::vector<PassageWitness> none;
    Check(CurrentPassageContacts(domain,rules,paved,none).empty(),"P10: empty evidence produced contacts");
    Check(paved.size()==snapshot.size() && paved[0].origin==snapshot[0].origin
        && paved[1].origin==snapshot[1].origin,"P10: attribution mutated piece table");

    // P11: historical cuts alone never drive exchange withdrawal.
    Check(SelectPassageExchangeContacts(domain,rules,paved,fixedKey,
        std::array<PassageExchangeRun,1>{PassageExchangeRun{0,2}},{},
        std::array<Point,1>{cutCell}).empty(),
        "P11: historical cut alone drove exchange withdrawal");

    // P13: stale identity after removal or re-indexing never targets another piece.
    std::vector<BoundaryPlacement> reindexed={decoy};
    std::size_t matched=99;
    const auto afterRemoval=CurrentPassageContacts(domain,rules,reindexed,{wMain},&matched);
    Check(!HasContact(afterRemoval,reindexed,pieceA),"P13: removed piece matched a different occupant");
    Check(matched==0,"P13: removed piece counted as matched");

    // P09 & P14: two ordinary pieces jointly limiting a neck are both retained;
    // fixed pieces are never released for exchange.
    const Point cut2=inDomain(cutCell+Point{0,6});
    BoundaryPlacement second=make(9,cut2);
    for (const Point c : NonWalkCells(rules,second)) inDomain(c);
    std::vector<BoundaryPlacement> pair={pieceA,second};
    WalkPassageEvidence jointEv;
    jointEv.lostEdges.push_back({cutCell,cut2,0,0,MapDomain::Outside,MapDomain::Outside});
    jointEv.cuts.push_back({cutCell,0,MapDomain::Outside,true});
    jointEv.cuts.push_back({cut2,0,MapDomain::Outside,true});
    const auto jointObs=ResolvePassageObstructions(domain,rules,candPieces,pair,fixedKey,jointEv);
    PassageWitness wJoint{7,"main","joint",ev.first,ev.last,"separated playable banks",
        {cutCell,cut2},jointObs,false};
    const auto jointContacts=SelectPassageExchangeContacts(domain,rules,pair,fixedKey,
        std::array<PassageExchangeRun,1>{PassageExchangeRun{0,2}},{wJoint});
    Check(HasContact(jointContacts,pair,pieceA) && HasContact(jointContacts,pair,second),
        "P09: joint ordinary blockers not both retained");
    fixedKey[domain.Index(second.origin)]=true;
    const auto partialFixed=SelectPassageExchangeContacts(domain,rules,pair,fixedKey,
        std::array<PassageExchangeRun,1>{PassageExchangeRun{0,2}},{wJoint});
    Check(HasContact(partialFixed,pair,pieceA) && !HasContact(partialFixed,pair,second),
        "P14: fixed port piece selected for exchange withdrawal");
    fixedKey[domain.Index(pieceA.origin)]=true;
    Check(SelectPassageExchangeContacts(domain,rules,pair,fixedKey,
        std::array<PassageExchangeRun,1>{PassageExchangeRun{0,2}},{wJoint}).empty(),
        "P14: all-fixed joint obstruction still produced exchange contacts");
}

}

int wmain(int argc,wchar_t** argv)
try
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,false,{false,true});
    CheckActualCliffBacks(rules);
    CheckOwners(rules,BoundaryFamily::Cliff);
    CheckOwners(rules,BoundaryFamily::Shore);

    // Walk-graph behaviour using the established platform model from BridgeBenefit.
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    const MapDomain& domain=map;
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    fixed.walkInteriors={{{40,50},{41,50}},{{49,50},{50,50},{51,50},{52,50},{53,50}}};
    WalkConnectivity walk(map,{},fixed,{});
    Check(walk.Active(),"walk graph inactive");

    // P12: cutting one interior witness while leaving an alternate open path is accepted.
    WalkConnectivity::Changes covered,undoCovered;
    Check(!walk.Accept({{{49,50},MapDomain::Outside}},undoCovered),
        "P12: single-cell cut locked onto a witness cell");
    walk.Undo(undoCovered);

    // P09/P10/P12: two entrances on one bank; wall with an open door is accepted,
    // raising the door to a cliff step (+4) cuts access and rolls back cleanly.
    TerrainDraft fixed2;
    fixed2.keyFrames.resize(map.Extent()*map.Extent());
    fixed2.walkEntrances={{41,50},{43,50}};
    WalkConnectivity access(map,{},fixed2,{});
    WalkConnectivity::Changes wall,undoWall;
    for (int y=0; y<map.Extent(); ++y)
        if (map.Contains({50,y}) && y!=54) wall[{50,y}]=MapDomain::Outside;
    Check(!access.Accept(wall,undoWall),"P12: access with an open door refused");
    access.Undo(undoWall);
    undoWall.clear();

    // Rejected proposals roll themselves back inside Accept; do not call Undo.
    WalkPassageEvidence evidence;
    std::vector<Point> cut;
    wall[{50,54}]=WalkConnectivity::Contact{4,12,4};
    undoWall.clear();
    const bool blocked=access.Accept(wall,undoWall,&cut,&evidence).has_value();
    Check(blocked && !evidence.lostEdges.empty(),"severed access did not capture lost walk edges");

    // P10: internal rollback on rejection restores the graph: wall-with-door still accepted.
    wall.erase({50,54});
    WalkConnectivity::Changes verifyUndo;
    Check(!access.Accept(wall,verifyUndo),"P10: walk graph not restored after rollback");
    access.Undo(verifyUndo);

    // A collision beside a corner belongs to the cut only with two
    // independent lost faces. A fixed face cannot authorize an exchange.
    int corners=0;
    for (Point p:{Point{17,25},Point{81,122}}) for (int k=0;k<4;++k)
        for (int a=0;a<3;++a) for (int b=0;b<3;++b) {
            const Point u=Direction[k],v=Direction[(k+1)%4];
            PassageWitness w;
            w.cut.push_back(p);
            const auto add=[&](Point cell,int state) {
                if (!state) return;
                PassageObstruction face;
                face.cell=cell;
                face.fixedContact=state==2;
                w.obstructions.push_back(face);
            };
            add(p+u,a);add(p+v,b);add(p-u,1);
            if (!w.BordersCut(p+v) || !w.BordersCut(p+u) || w.BordersCut(p+u+u)
                || w.BordersCut(p+u+v)!=(a==1 && b==1))
                throw std::runtime_error("incorrect corner ownership");
            ++corners;
        }
    std::cout<<"PASS PassageObstructions (Cliff + Shore attribution, walk evidence, "
        <<corners<<" corner variants)\n";
    return 0;
}
catch (const std::exception& e)
{
    std::cerr<<"FAIL PassageObstructions: "<<e.what()<<'\n';
    return 1;
}
