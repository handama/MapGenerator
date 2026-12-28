#include "BoundaryWindows.h"
#include "../ContourEdit.h"
#include "WalkConnectivity.h"
#include "BoundaryRules.h"
#include "RampGeometry.h"
#include "ShoreBeach.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <limits>
#include <queue>
#include <ranges>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace NewGenerator
{
bool ClippedCornerJoin(MapBounds bounds,const Contour& before,const Contour& after,CliffPort exit)
{
    if (before.closed || after.closed || before.Edges().empty() || after.Edges().empty() ||
        before.low!=after.low || before.heightStep!=after.heightStep || before.waterRegion!=after.waterRegion)
        return false;
    const auto& tail=before.Edges().back();
    const auto& head=after.Edges().front();
    if ((tail.outward&1)==(head.outward&1)) return false;
    const auto entry=Across(exit);
    if (!bounds.Contains(exit.cell) || !bounds.Contains(entry.cell)) return false;
    // Reconstruct exactly the two clipped faces of one perimeter cell.
    // The reciprocal native sockets must meet on that very cell, and
    // the two missing faces must continue the visible edges in order.
    for (const auto corner : {exit.cell,entry.cell}) {
        if (!bounds.PerimeterCell(corner)) continue;
        const RimEdge a{corner,tail.outward},b{corner,head.outward};
        if (!bounds.Contains(a.Low()) && !bounds.Contains(b.Low()) &&
            tail.End()==a.Start() && a.End()==b.Start() && b.End()==head.Start()) return true;
    }
    return false;
}

PavedNativeRun::PavedNativeRun(const CliffRules& rules,std::span<const BoundaryPlacement> pieces,
    std::vector<RimEdge> source,std::vector<RimEdge> edges,FreeTerminals ends)
    : source_(std::move(source)),edges_(std::move(edges)),ends_(ends)
{
    if (pieces.empty()) throw std::logic_error("a paved run needs a physical interface");
    joints_.reserve(pieces.size()+1);
    std::vector<std::size_t> ordinary{0};
    std::map<Point,std::size_t> owner;
    for (const auto& piece : pieces) {
        const auto& shape=rules.Shape(piece.shape);
        for (const auto& frame : shape.frames) owner.emplace(piece.origin+frame.offset,joints_.size());
        const auto entry=At(shape.ports[piece.entry],piece.origin);
        joints_.push_back({entry,0,0,shape.corner.cap});
        ordinary.push_back(ordinary.back()+!shape.corner.cap);
    }
    const auto& last=pieces.back();
    joints_.push_back({Across(At(rules.Shape(last.shape).ports[last.entry^1],last.origin)),source_.size(),edges_.size()});
    // Locate interior joints between two known neighbors. Resolving a
    // returning arm from just one end could jump across its entire bend.
    const auto project=[&](const auto& self,std::size_t a,std::size_t b) -> void {
        if (b<=a+1) return;
        const auto mid=(a+b)/2;
        auto& cut=joints_[mid];
        const auto locate=[&](std::span<const RimEdge> rim,std::size_t from,std::size_t to) {
            if (to-from>=ordinary[b]-ordinary[a]) {
                from+=ordinary[mid]-ordinary[a];
                to-=ordinary[b]-ordinary[mid];
            }
            return ProjectGuideVertex(rim,RimEdge{cut.port.cell,CliffOutward(cut.port)}.Start(),from,to);
        };
        cut.source=locate(source_,joints_[a].source,joints_[b].source);
        cut.edge=locate(edges_,joints_[a].edge,joints_[b].edge);
        self(self,a,mid);
        self(self,mid,b);
    };
    project(project,0,pieces.size());

    // The visible rim may cut inside the physical socket, particularly
    // around a pair of corners. An edge supported exclusively on one side
    // of a joint must move with that side when a window is withdrawn.
    std::vector<std::size_t> low(joints_.size()),high(joints_.size(),edges_.size());
    for (std::size_t i=0; i<edges_.size(); ++i) {
        auto first=pieces.size();
        std::size_t past=0;
        for (const auto at : {edges_[i].high,edges_[i].Low()}) {
            const auto it=owner.find(at);
            if (it==owner.end()) continue;
            first=std::min(first,it->second);
            past=std::max(past,it->second+1);
        }
        if (!past) continue;
        low[past]=std::max(low[past],i+1);
        high[first]=std::min(high[first],i);
    }
    for (auto i=pieces.size(); i>0; --i) high[i-1]=std::min(high[i-1],high[i]);
    for (std::size_t i=1; i<pieces.size(); ++i) {
        low[i]=std::max(low[i-1],low[i]);
        auto& cut=joints_[i].edge;
        if (low[i]<=high[i]) cut=std::clamp(cut,low[i],high[i]);
        cut=std::max(joints_[i-1].edge,cut);
    }
}

NativeArcSlice PavedNativeRun::Slice(std::size_t first,std::size_t past) const
{
    if (first>=past || past>Size()) throw std::out_of_range("invalid native withdrawal");
    const auto& a=joints_[first];
    const auto& b=joints_.at(past);
    const auto source=std::span(source_).subspan(a.source,b.source-a.source);
    const auto edges=std::span(edges_).subspan(a.edge,b.edge-a.edge);
    std::vector<RimEdge> guide;
    if (!edges.empty()) guide=AttachNativeGuide(source,
        Free(first) && !source.empty() ? source.front().Start() : edges.front().Start(),
        Free(past) && !source.empty() ? source.back().End() : edges.back().End());
    return {Free(first) ? *ends_.entry : a.port,Free(past) ? *ends_.exit : b.port,source,edges,std::move(guide)};
}

void PavedNativeRun::Replace(const CliffRules& rules,std::size_t first,std::size_t past,
    std::span<const BoundaryPlacement> pieces,std::span<const RimEdge> edges)
{
    if (first>=past || past>Size()) throw std::out_of_range("invalid native replacement");
    const auto a=joints_[first],b=joints_[past];
    PavedNativeRun part(rules,pieces,{source_.begin()+a.source,source_.begin()+b.source},{edges.begin(),edges.end()});
    if ((!Free(first) && part.joints_.front().port!=a.port) || (!Free(past) && part.joints_.back().port!=b.port))
        throw std::logic_error("a replacement changed a retained native port");
    auto at=edges_.erase(edges_.begin()+a.edge,edges_.begin()+b.edge);
    edges_.insert(at,part.edges_.begin(),part.edges_.end());
    for (auto i=past; i<joints_.size(); ++i) joints_[i].edge=joints_[i].edge-b.edge+a.edge+part.edges_.size();
    for (auto& cut : part.joints_) { cut.source+=a.source; cut.edge+=a.edge; }
    joints_[past].port=part.joints_.back().port;
    const auto joint=joints_.erase(joints_.begin()+first,joints_.begin()+past);
    joints_.insert(joint,part.joints_.begin(),part.joints_.end()-1);
}

RetainedArc RetainArc(std::span<const RimEdge> contour,std::size_t first,std::size_t length)
{
    RetainedArc retained;
    retained.edges.reserve(contour.size()-length);
    for (std::size_t i=length; i<contour.size(); ++i) {
        const auto& edge=contour[(first+i)%contour.size()];
        retained.Hold(edge);
        retained.edges.push_back(edge);
    }
    return retained;
}

bool OwnsBoundaryFrame(const TerrainDraft& fixed,const MapDomain& domain,std::size_t contour,Point at)
{
    if (!fixed.boundaryFrames[domain.Index(at)]) return false;
    const auto line=domain.Curves().find({CurveId::Boundary,contour});
    if (line==domain.Curves().end()) return false;
    return std::ranges::any_of(line->second.links,[&](const CurveBinding& binding) {
        return binding.arc.Through() && domain.fixtures.Items().at(binding.owner).body.contains(at);
    });
}

bool FixedFrameSupportsEdge(const TerrainDraft& fixed,const MapDomain& domain,std::size_t contour,Point at,int facing,int neighbor)
{
    if (!OwnsBoundaryFrame(fixed,domain,contour,at)) return false;
    const auto index=domain.Index(at);
    const auto other=at+Direction[facing];
    if (domain.Contains(other) && OwnsBoundaryFrame(fixed,domain,contour,other)) return true;
    if (!fixed.walkableFrames[index]) return true;
    const auto& frame=fixed.cells[index];
    return RampEdge(frame.elevation,frame.slope,facing)==std::pair{neighbor,neighbor};
}

static bool NativeBoundarySupports(const BoundaryProfile& profile,std::size_t contour,const RimEdge& edge,
    const BoundaryFrameLookup& frameAt,bool fixedHigh,bool fixedLow)
{
    constexpr int left=BoundaryProfile::LeftLayer, right=BoundaryProfile::RightLayer;
    const auto low=frameAt(edge.Low()),high=frameAt(edge.high);
    // Adjacent native lips may touch. A unit edge already occupied
    // by the other lip cannot carry a second, coincident boundary.
    for (const auto& claim : {low,high}) if (claim.settled && claim.contour!=contour) {
        const auto& rim=claim.settled->Edges();
        if (std::ranges::find(rim,edge)!=rim.end() ||
            std::ranges::find(rim,RimEdge{edge.Low(),edge.outward^2})!=rim.end()) return false;
    }
    const auto hasFace=[&](BoundaryFrameClaim claim,int side) {
        return claim.frame && claim.contour==contour && (!profile.needsBothFaces || claim.side==side);
    };
    // Where the other face is uncovered, the native image itself
    // determines which side of the directed rim may meet that cell.
    const auto meets=[&](BoundaryFrameClaim claim,Point at,int direction,int expected) {
        if (!claim.shape || claim.contour!=contour) return true;
        const auto side=profile.ContactSide(*claim.shape,*claim.frame,at-claim.frame->offset,
            at+Direction[direction],direction);
        return !side || *side==expected;
    };
    if (!fixedLow && !low.frame && !meets(high,edge.high,edge.outward,left)) return false;
    if (!fixedHigh && !high.frame && !meets(low,edge.Low(),edge.outward^2,right)) return false;
    const bool coversRight=fixedHigh || hasFace(high,right)
        || (!high.frame && low.frame && low.contour==contour && low.frame->CoversDrySide(edge.outward^2));
    return profile.CoversEdge(coversRight,fixedLow || hasFace(low,left));
}

// A free guide names a path in the cut plane. Each prospective arc is
// accepted only when its exact reduced crossing word equals the
// reference word, including the hidden border transfers. Inverse
// crossings always undo one another, including a detour that leaves
// the reference path. A finite quotient would merge distinct words
// such as AB and BA that the final comparison must keep apart.
class GuideCover {
public:
    GuideCover(std::span<const Point> marks,std::span<const RimEdge> guide) : cuts_(marks) {
        cuts_.Append(reference_,guide);
    }

    const FaceCuts& Cuts() const { return cuts_; }
    std::size_t ReferenceSize() const { return reference_.size(); }

    bool RequiresReturn(Point start,Point end) const {
        FaceCuts::Word shortcut;
        cuts_.Append(shortcut,ProjectGuideEnds({},start,end));
        return shortcut!=reference_;
    }

    bool Matches(std::span<const RimEdge> arc,const BorderSlides& slides) const {
        if (arc.empty()) return false;
        FaceCuts::Word actual;
        // The border table points back to the original terminal.
        // Follow its first transfer forwards and its last in reverse.
        std::vector<RimEdge> prefix;
        auto first=arc.front().Start();
        while (slides[0].contains(first)) {
            prefix.push_back(slides[0].at(first));
            first=prefix.back().Start();
        }
        for (auto e : prefix | std::views::reverse) cuts_.Append(actual,e.Start(),e.End());
        cuts_.Append(actual,arc);
        auto last=arc.back().End();
        while (slides[1].contains(last)) {
            const auto e=slides[1].at(last);
            cuts_.Append(actual,e.End(),e.Start());
            last=e.Start();
        }
        return actual==reference_;
    }

private:
    FaceCuts cuts_;
    FaceCuts::Word reference_;
};

// Shared directed guide traversal. A free edit can offer whole sets
// of terminals. An actual native chain supplies its permissible edges.
static std::vector<RimEdge> TraceGuide(const std::set<Point>& entries,const std::set<Point>& exits,
    const BoundaryEdgeSupport& accepts,const std::set<RimEdge>& preferred,
    const auto& follows,const auto& crossing,const std::map<Point,std::vector<RimEdge>>* departures,
    const Point* source=nullptr,const Point* target=nullptr,std::size_t marks=0,
    const std::set<Point>& movable={},std::span<const RimEdge> editable={},const BorderSlides* slides=nullptr,
    std::optional<std::size_t> maximumLength={},const GuideCover* cover=nullptr,bool* capped=nullptr,
    std::size_t nodeLimit=1500000,bool exactWord=false,bool* mismatch=nullptr,std::size_t* usedNodes=nullptr,
    TraceStatus* status=nullptr)
{
    if (capped) *capped=false;
    if (mismatch) *mismatch=false;
    if (usedNodes) *usedNodes=0;
    // Reduced ordered boundary-crossing words are interned: a word is
    // a node in a persistent trie (parent + last letter), so appending a
    // letter never copies the whole history. Two paths with the same
    // physical vertex and parity may still allow different final
    // GuideCover::Matches outcomes (AB vs BA), so the word identity is
    // part of the visited state instead of a finite automaton quotient.
    struct WordNode { std::uint32_t parent; int letter; const std::string* flags=nullptr; };
    std::vector<WordNode> words{{0,0}};
    std::unordered_map<std::uint64_t,std::uint32_t> wordIds;
    const auto pushWord=[&](std::uint32_t id,int code) -> std::uint32_t {
        if (id && words[id].letter==-code) return words[id].parent;
        const std::uint64_t key=(std::uint64_t(id)<<32)|static_cast<std::uint32_t>(code);
        if (const auto it=wordIds.find(key); it!=wordIds.end()) return it->second;
        const auto next=static_cast<std::uint32_t>(words.size());
        words.push_back({id,code});
        wordIds.emplace(key,next);
        return next;
    };
    const auto wordLetters=[&](std::uint32_t id) {
        std::vector<int> letters;
        for (; id; id=words[id].parent) letters.push_back(words[id].letter);
        std::ranges::reverse(letters);
        return letters;
    };
    // Cancelling consecutive inverse cuts toggles the same witnesses
    // twice. A reduced word therefore determines the entire parity row,
    // including repeated witnesses in the caller's original order. Share
    // the row between labels. Different words may still have equal rows.
    std::unordered_set<std::string> rows;
    const auto intern=[&](std::string flags) {return &*rows.insert(std::move(flags)).first;};
    struct Winding {
        const std::string* parity;
        std::uint32_t word=0;
        bool operator==(const Winding&) const = default;
        auto operator<=>(const Winding& other) const {
            // Keep the original lexicographic tie break on the heap.
            if (parity!=other.parity) return *parity<=>*other.parity;
            return word<=>other.word;
        }
    };
    // Whether two actual edges can meet depends on the incoming
    // edge. A cheaper arrival from the wrong side must not close
    // the vertex to a second, legal approach.
    struct State {
        Point point;
        Winding winding;
        int incoming=-1;
        auto operator<=>(const State&) const = default;
    };
    const Winding zero{intern(std::string(marks,0)),0};
    const Winding goalWinding{intern(std::string(marks,source && target && *source==*target)),0};
    words.front().flags=zero.parity;
    const auto cross=[&](Winding value,RimEdge edge) {
        if (!marks) return value;
        if (cover) {
            cover->Cuts().Cross(edge.Start(),edge.End(),[&](int code) { value.word=pushWord(value.word,code); });
            if (const auto known=words[value.word].flags) return Winding{known,value.word};
        }
        auto flags=*value.parity;
        crossing(flags,edge);
        value.parity=intern(std::move(flags));
        if (cover) words[value.word].flags=value.parity;
        return value;
    };
    // A materialized arc can only follow actual native frames. A free
    // guide instead discovers outgoing edges as the frontier reaches
    // them. Each accepted edge costs at least one step.
    const bool freeGuide=!departures;
    struct VertexHash {
        std::size_t operator()(Point p) const noexcept {
            return unsigned(p.x)*73856093u ^ unsigned(p.y)*19349663u;
        }
    };
    // The native-face predicate is indirect and revisited many times by the
    // frontier; cache its verdict per directed edge and hash the movable set
    // used in the inner loop.
    struct FaceSupport { unsigned known=0,accepted=0; };
    std::unordered_map<Point,FaceSupport,VertexHash> acceptedEdges;
    const auto edgeAccepted=[&](const RimEdge& edge) {
        auto& cell=acceptedEdges[edge.high];
        const unsigned bit=1u<<edge.outward;
        if (!(cell.known&bit)) {
            if (accepts(edge)) cell.accepted|=bit;
            cell.known|=bit;
        }
        return (cell.accepted&bit)!=0;
    };
    std::unordered_set<Point,VertexHash> movableHash;
    if (movable.size()>32) movableHash.insert(movable.begin(),movable.end());
    const auto isMovable=[&](Point p) {
        return movableHash.empty() ? movable.contains(p) : movableHash.contains(p);
    };
    // Keep an intact prefix or suffix at no cost. Every point on it
    // remains a possible splice. Retreating costs just the length
    // actually discarded, so a shortcut cannot swallow a long return.
    std::size_t first=0,past=editable.size();
    const auto clear=[&](RimEdge e) {
        return edgeAccepted(e) && !isMovable(e.Start()) && !isMovable(e.End());
    };
    while (first<past && clear(editable[first])) ++first;
    while (past>first && clear(editable[past-1])) --past;
    std::map<Point,std::size_t> prefix,suffix;
    for (std::size_t i=0; i<first; ++i) prefix.emplace(editable[i].End(),i+1);
    for (std::size_t i=past; i<editable.size(); ++i) suffix.emplace(editable[i].Start(),i);
    if (!editable.empty()) {
        for (auto point : entries) prefix.emplace(point,0);
        for (auto point : exits) suffix.emplace(point,editable.size());
    }
    const auto goal=past<editable.size() ? editable[past].Start() : (target ? *target : Point{});
    // Every step outside the bounding box of the retained guide
    // pays the full deviation price. Count only the steps required
    // to get back to the box, even if the real attachment is farther.
    auto lo=goal,hi=goal;
    if (freeGuide) for (const auto e : editable) for (auto p : {e.Start(),e.End()}) {
        lo.x=std::min(lo.x,p.x); lo.y=std::min(lo.y,p.y);
        hi.x=std::max(hi.x,p.x); hi.y=std::max(hi.y,p.y);
    }
    bool priceExcursion=false;
    const auto lowerBound=[&](Point v) -> std::uint64_t {
        if (!freeGuide || !target || exits.size()!=1 || !exits.contains(*target)) return 0;
        const int outside=std::max({lo.x-v.x,0,v.x-hi.x})+std::max({lo.y-v.y,0,v.y-hi.y});
        return std::abs(v.x-goal.x)+std::abs(v.y-goal.y)+(priceExcursion ? preferred.size()*outside : 0);
    };
    // For an editable guide minimize newly introduced edges, then
    // length. A shortcut across a long bend must not erase an intact
    // arm just because one end needs to turn into a displaced socket.
    // Prefer paths that leave all other active guides in place.
    // Both kinds of contact share one frontier and predecessor map.
    using Cost=std::pair<std::size_t,std::uint64_t>;
    const std::uint64_t deviation=freeGuide ? preferred.size()+1 : 4;
    // On equal edit length, retain the existing splice rather than
    // replacing a straight exposed edge by a new edge at the same cost.
    const auto withdraw=deviation+1;
    // Charge both sides of an edit: leaving a guide adds an edge,
    // jumping across its mouth also loses the intervening stations.
    // There is no distance gate. Only the frontier needs a projection.
    // Estimate how many other contacts must move. Walk supported edges
    // backwards from every exit, charging one on entry into a movable
    // run in the forward direction. Turns and windings are relaxed.
    std::unordered_map<Point,std::size_t,VertexHash> remaining;
    std::size_t contactFloor=0;
    // When the direct connection changes the ordered faces, reaching the
    // end on the physical graph says nothing about reaching it on the
    // required sheet. Ranking every contact-free winding ahead of a
    // single movable contact can consume the entire frontier on detours.
    // Price entry into a movable run as one full guide. The fixed edges,
    // exact reduced word and final incidence checks still apply.
    const bool pricedContacts=cover && !editable.empty() && (exactWord ||
        (!movable.empty() && entries.size()==1 && exits.size()==1 &&
        (cover->RequiresReturn(editable.front().Start(),editable.back().End()) ||
            std::ranges::any_of(editable,[&](RimEdge edge){return !edgeAccepted(edge);}))));
    const auto contactPrice=exactWord ? deviation : withdraw*editable.size();
    const auto measureContacts=[&]() {
        // FIFO within a single contact count. Pushing every free step
        // to the front can walk the perimeter of a whole open face
        // before noticing a prefix one step from a different suffix.
        // Finish the cheaper layer before taking a paid edge. Only
        // distances strictly below the first prefix cost are observed.
        std::deque<Point> open,paid;
        std::size_t cost=0;
        for (const auto& terminal : suffix) open.push_back(terminal.first);
        // This 0-1 BFS is on physical vertices, not on winding states.
        // Stop at the cheapest possible entry into the intact prefix.
        // A short guide can still sit behind a long separating arm. A
        // truncated bound of zero would make every winding on the near
        // side look cheaper than the first unavoidable contact.
        while (!open.empty() || !paid.empty()) {
            if (open.empty()) { open.swap(paid); ++cost; }
            const auto p=open.front();
            if (prefix.contains(p)) {
                contactFloor=cost;
                break;
            }
            open.pop_front();
            if (!remaining.emplace(p,cost).second) continue;
            const bool inside=isMovable(p);
            for (int facing=0;facing<4;++facing) {
                const RimEdge edge{p-RimEdge{{},facing}.End(),facing};
                const auto before=edge.Start();
                if (remaining.contains(before) || !edgeAccepted(edge)) continue;
                (inside && !isMovable(before) ? paid : open).push_back(before);
            }
        }
        return !open.empty();
    };
    const auto disconnected=[&](std::size_t used) {
        if (status) *status=TraceStatus::FrontierExhausted;
        if (usedNodes) *usedNodes=used;
        return std::vector<RimEdge>{};
    };
    if (cover && !editable.empty() && !pricedContacts && !measureContacts()) return disconnected(0);
    // All unprocessed points are at least as costly. Clamping to the
    // front of the deque preserves consistency on every directed edge.
    const auto contactBound=[&](Point p) -> std::size_t {
        if (!contactFloor) return 0;
        const auto it=remaining.find(p);
        return it==remaining.end() ? contactFloor : it->second;
    };
    const auto estimateCost=[&](Cost paid,Point p) {
        const auto entriesLeft=contactBound(p);
        if (pricedContacts) paid.second+=entriesLeft*contactPrice;
        else paid.first+=entriesLeft;
        paid.second+=lowerBound(p);
        return paid;
    };
    std::vector<Point> guideVertices;
    if (!editable.empty()) {
        guideVertices.reserve(editable.size()+1);
        guideVertices.push_back(editable.front().Start());
        for (auto edge : editable) guideVertices.push_back(edge.End());
    }
    std::unordered_map<Point,std::size_t,VertexHash> projected;
    const auto station=[&](Point p) {
        const auto [it,fresh]=projected.try_emplace(p);
        if (fresh) it->second=ProjectGuideVertex(guideVertices,p);
        return it->second;
    };
    using Node=std::tuple<Cost,Cost,State,int>;
    std::priority_queue<Node,std::vector<Node>,std::greater<>> pending;
    // One record per directed state. The default key keeps the physical
    // vertex, the incoming edge and the crossing parity. Ordered crossing
    // relations (AB vs BA) can still change the final GuideCover::Matches
    // outcome, so a bounded exact-word recheck keys the same map by the
    // reduced word itself.
    struct Hash {
        bool exactWord=false;
        std::size_t operator()(const State& s) const {
            const auto xy=VertexHash{}(s.point);
            if (exactWord) return xy^(unsigned(s.incoming+1)*83492791u)
                ^(std::size_t(s.winding.word)*2654435761u);
            return xy^(unsigned(s.incoming+1)*83492791u)^std::hash<const std::string*>{}(s.winding.parity);
        }
    };
    struct Equal {
        bool exactWord=false;
        bool operator()(const State& a,const State& b) const {
            if (a.point!=b.point || a.incoming!=b.incoming) return false;
            return exactWord ? a.winding.word==b.winding.word : a.winding.parity==b.winding.parity;
        }
    };
    // Immutable parent links: a cheaper label for an earlier state must
    // never rewrite the ancestry of paths that already branched from it.
    struct TraceNode { int parent; Point start,end; RimEdge edge; int depth=0; int ckpt=-1; };
    struct Label { Cost cost; int node; };
    std::unordered_map<State,Label,Hash,Equal> labels(0,Hash{exactWord},Equal{exactWord});
    std::vector<TraceNode> traceNodes{{ -1,{}, {},{} }};
    constexpr std::size_t initialPool=4096;
    traceNodes.reserve(initialPool);
    const bool simple=cover && !editable.empty();
    const std::size_t nodeCap=nodeLimit;
    bool nodeCapHit=false;
    // A simple arrival may not repeat a vertex already on its own chain.
    // Walking the immutable chain per candidate costs O(depth); instead
    // keep a bitmap of ancestor vertices every `checkpointStride` levels,
    // so a query scans at most that many links and one bitmap.
    constexpr int checkpointStride=64;
    std::unordered_map<Point,int,VertexHash> pointBit;
    int pointCount=0;
    std::vector<std::vector<std::uint64_t>> checkpoints;
    const auto pointIndex=[&](Point p) {
        const auto [it,fresh]=pointBit.try_emplace(p,pointCount);
        if (fresh) ++pointCount;
        return it->second;
    };
    const auto recordNode=[&](int id) {
        auto& node=traceNodes[id];
        if (node.parent<0) {
            node.depth=1;
            if (simple) pointIndex(node.end);
            return;
        }
        node.depth=traceNodes[node.parent].depth+1;
        if (!simple) return;
        const int self=pointIndex(node.end);
        const int parent=node.parent;
        node.ckpt=traceNodes[parent].ckpt;
        if (node.depth%checkpointStride) return;
        const auto cover=traceNodes[parent].ckpt;
        // A vertex first seen after an ancestor was saved cannot be in
        // that ancestor. Only extend the bitmap for the new checkpoint.
        std::vector<std::uint64_t> bits((static_cast<std::size_t>(pointCount)+63)/64,0);
        if (cover>=0) std::ranges::copy(checkpoints[cover],bits.begin());
        const auto mark=[&](int index) {
            bits[static_cast<std::size_t>(index)>>6]|=std::uint64_t(1)<<(index&63);
        };
        for (int k=parent; k>0 && traceNodes[k].depth>node.depth-checkpointStride; k=traceNodes[k].parent)
            mark(pointBit.at(traceNodes[k].end));
        mark(self);
        node.ckpt=static_cast<int>(checkpoints.size());
        checkpoints.push_back(std::move(bits));
    };
    // Include the intact prefix and suffix in the winding of the
    // replacement. Every splice keeps the same side of the winding witness.
    std::vector<Winding> parity(editable.size()+1,zero);
    for (std::size_t i=0; i<editable.size(); ++i)
        parity[i+1]=cross(parity[i],editable[i]);
    // A free terminal is still joined to its original face by the
    // hidden perimeter. Count that oriented chain in the same winding
    // as an intact prefix or suffix, including when both ends slide.
    std::array<std::map<Point,Winding>,2> winding;
    const auto turn=[&](Point p,int side) {
        const auto& base=side ? parity.back() : zero;
        if (!slides || (*slides)[side].empty()) return base;
        auto& known=winding[side];
        const auto& border=(*slides)[side];
        std::vector<RimEdge> path;
        while (border.contains(p) && !known.contains(p)) {
            path.push_back(border.at(p));
            p=path.back().Start();
        }
        auto bit=known.contains(p) ? known.at(p) : base;
        for (auto e : path | std::views::reverse) {
            bit=cross(std::move(bit),e);
            known.emplace(e.End(),bit);
        }
        return bit;
    };
    // The intact prefix already begins at the reference guide start. When
    // that terminal slid along the border, the hidden transfer still
    // belongs to the winding measured from the reference origin.
    const auto seed=[&](Point p,std::uint64_t loss) {
        Winding start=zero;
        if (!editable.empty()) {
            if (const auto i=prefix.at(p)) {
                start=parity[i];
                const auto head=turn(editable.front().Start(),0);
                if (head.word || head.parity!=zero.parity) {
                    auto joined=head.word;
                    for (const int code : wordLetters(start.word)) joined=pushWord(joined,code);
                    start.word=joined;
                    auto flags=*start.parity;
                    for (std::size_t k=0;k<flags.size();++k) flags[k]^=(*head.parity)[k];
                    start.parity=intern(std::move(flags));
                }
            } else start=turn(p,0);
        }
        const State initial{p,start};
        // The first vertex may already lie on another arm. Starting
        // on it displaces that arm just as entering it on a later edge.
        const Cost cost{pricedContacts ? 0u : std::size_t(movable.contains(p)),
            loss+(pricedContacts && movable.contains(p) ? contactPrice : 0)};
        if (traceNodes.size()>=nodeCap) { nodeCapHit=true; return; }
        traceNodes.push_back(TraceNode{-1,p,p,{}});
        recordNode(static_cast<int>(traceNodes.size())-1);
        labels.emplace(initial,Label{cost,static_cast<int>(traceNodes.size())-1});
        pending.emplace(estimateCost(cost,p),cost,initial,static_cast<int>(traceNodes.size())-1);
    };
    if (editable.empty()) for (const auto entry : entries) seed(entry,source && entry!=*source);
    else for (auto [point,i] : prefix) {
        const auto d=point-editable.front().Start();
        const auto slide=i ? 0 : std::abs(d.x)+std::abs(d.y);
        seed(point,(first-i)*withdraw+slide*deviation);
    }
    const auto finished=[&](const State& state) {
        const auto p=state.point;
        const auto& mark=state.winding;
        if (editable.empty()) return exits.contains(p) && mark==goalWinding;
        const auto it=suffix.find(p);
        if (it==suffix.end()) return false;
        const auto& end=parity[it->second];
        if (it->second!=editable.size() || !slides) {
            if (exactWord) return mark==end;
            return mark.parity==end.parity;
        }
        const auto target=turn(p,1);
        if (exactWord) return mark==target;
        return mark.parity==target.parity;
    };
    // Labels on different sheets can project to the same physical
    // vertex. A winding detour that folds back onto its own prefix
    // must not dominate a simple arrival on the target sheet. Only
    // inspect ancestry at an already settled projection. Equal-sheet
    // returns have already been dominated by their cheaper prefix.
    std::unordered_set<Point,VertexHash> settled;
    const auto repeats=[&](int node,Point next) {
        if (!simple || !settled.contains(next)) return false;
        const auto bit=pointBit.find(next);
        if (bit==pointBit.end()) return false;
        for (int id=node; id>0;) {
            const auto& n=traceNodes[id];
            if (n.end==next) return true;
            if (n.depth%checkpointStride==0) {
                const auto& bits=checkpoints[n.ckpt];
                const auto index=static_cast<std::size_t>(bit->second)>>6;
                return index<bits.size() && ((bits[index]>>(bit->second&63))&1u)!=0;
            }
            id=n.parent;
        }
        return false;
    };
    std::optional<Cost> best;
    std::vector<RimEdge> result;
    std::size_t validExpanded=0;
    bool deferredBound=pricedContacts;
    while (!pending.empty()) {
        const auto [estimate,length,state,node]=pending.top();
        pending.pop();
        const auto found=labels.find(state);
        if (found==labels.end() || found->second.cost!=length || found->second.node!=node) continue;
        if (best && *best<=estimate) break;
        // A priced projection can spend its entire frontier on free
        // detours when every splice crosses a movable arm. Once the
        // initial pool fills, charge the same relaxed lower bound in
        // the priced cost component. Old keys can only increase. Repair
        // them lazily without restarting the search or creating nodes.
        if (deferredBound && traceNodes.size()>=initialPool) {
            deferredBound=false;
            priceExcursion=true;
            if (!measureContacts()) return disconnected(traceNodes.size());
        }
        if (priceExcursion) {
            const auto revised=estimateCost(length,state.point);
            if (estimate<revised) {
                pending.emplace(revised,length,state,node);
                continue;
            }
        }
        if (maximumLength && estimate.second>*maximumLength) continue;
        ++validExpanded;
        if (simple) settled.insert(state.point);
        const bool isFinished=traceNodes[node].parent>0 && finished(state);
        if (isFinished) {
            auto score=length;
            if (!editable.empty()) {
                const auto i=suffix.at(state.point);
                const auto d=state.point-editable.back().End();
                const auto slide=i<editable.size() ? 0 : std::abs(d.x)+std::abs(d.y);
                score.second+=(i-past)*withdraw+slide*deviation;
            }
            if (best && *best<=score) continue;
            int rootNode=node;
            std::vector<RimEdge> arc;
            std::set<Point> vertices;
            vertices.insert(state.point);
            for (int id=node; traceNodes[id].parent>=0; id=traceNodes[id].parent) {
                rootNode=id;
                arc.push_back(traceNodes[id].edge);
                if (!vertices.insert(traceNodes[id].start).second) {
                    // A closed free curve legitimately returns to its seed
                    // on the last edge. Any earlier return, including a
                    // repeated interior vertex, is still a self-intersection.
                    const bool closes=source && target && *source==*target
                        && traceNodes[traceNodes[id].parent].parent<0
                        && traceNodes[id].start==state.point;
                    if (!closes) { arc.clear(); break; }
                }
            }
            if (arc.empty()) continue;
            const Point startVertex=traceNodes[rootNode].start;
            std::ranges::reverse(arc);
            if (!editable.empty()) {
                const auto pi=prefix.find(startVertex);
                if (pi==prefix.end()) continue;
                const auto head=editable.first(pi->second),tail=editable.subspan(suffix.at(state.point));
                for (auto e : head) if (!vertices.insert(e.Start()).second) { arc.clear(); break; }
                if (arc.empty()) continue;
                for (auto e : tail) if (!vertices.insert(e.End()).second) { arc.clear(); break; }
                if (arc.empty()) continue;
                arc.insert(arc.begin(),head.begin(),head.end());
                arc.insert(arc.end(),tail.begin(),tail.end());
            }
            if (cover && !cover->Matches(arc,*slides)) {
                if (mismatch && !exactWord) *mismatch=true;
                continue;
            }
            result=std::move(arc);
            best=score;
            if (score==length) break;
            continue;
        }
        // When the end cannot slide, every completion includes that
        // vertex, even if it keeps part of the original suffix. Leaving
        // it on the wrong sheet can only produce a repeated vertex.
        if (simple && target && exits.size()==1 && state.point==*target && exits.contains(*target))
            continue;
        const auto lastEdge=node>0 ? std::optional<RimEdge>(traceNodes[node].edge) : std::optional<RimEdge>{};
        const bool hasArrival=traceNodes[node].parent>=0;
        const auto from=editable.empty() ? 0 : station(state.point);
        const bool onContact=isMovable(state.point);

        const auto advance=[&](const RimEdge& edge) {
            // Every entry already owns the intact prefix up to it.
            if (prefix.contains(edge.End())) return;
            if (hasArrival && lastEdge && !follows(*lastEdge,edge)) return;
            const bool entering=!onContact && isMovable(edge.End());
            const State to{edge.End(),cross(state.winding,edge),freeGuide ? -1 : edge.outward};
            const auto previous=labels.find(to);
            Cost cost{length.first+(pricedContacts ? 0 : entering),length.second+1};
            if (!preferred.contains(edge)) {
                const auto dest=editable.empty() ? 0 : station(to.point);
                cost.second=length.second+deviation*(1+(from<dest ? dest-from : from-dest));
            }
            if (pricedContacts && entering) cost.second+=contactPrice;
            if (previous!=labels.end() && previous->second.cost<=cost) return;
            if (freeGuide && !edgeAccepted(edge)) return;
            const bool repeat=repeats(node,to.point);
            if (repeat) return;
            // The cap belongs to node creation so a legal terminal already
            // in the queue is still inspected after the pool fills.
            if (traceNodes.size()>=nodeCap) { nodeCapHit=true; return; }
            const int id=static_cast<int>(traceNodes.size());
            traceNodes.push_back(TraceNode{node,edge.Start(),edge.End(),edge});
            recordNode(id);
            labels.insert_or_assign(to,Label{cost,id});
            pending.emplace(estimateCost(cost,to.point),cost,to,id);
        };
        if (freeGuide) {
            for (int facing=0; facing<4; ++facing) {
                const RimEdge edge{state.point-RimEdge{{},facing}.Start(),facing};
                advance(edge);
            }
        } else if (const auto next=departures->find(state.point); next!=departures->end()) {
            for (const auto edge : next->second) advance(edge);
        }
    }
    char* diag=nullptr;
    std::size_t diagLength=0;
    if (_dupenv_s(&diag,&diagLength,"NG_TRACE_DIAG")==0 && diag) {
        if (diag[0]=='1' && (nodeCapHit || traceNodes.size()>50000)) {
            std::size_t maxWord=0,sumWord=0,overRef=0;
            std::unordered_map<std::uint32_t,std::size_t> lengths{{0,0}};
            const auto wordLength=[&](std::uint32_t id) {
                std::vector<std::uint32_t> chain;
                while (id && !lengths.contains(id)) { chain.push_back(id); id=words[id].parent; }
                std::size_t n=lengths.at(id);
                for (auto it=chain.rbegin(); it!=chain.rend(); ++it) lengths.emplace(*it,++n);
                return n;
            };
            for (const auto& [state,label] : labels) {
                const auto n=wordLength(state.winding.word);
                maxWord=std::max(maxWord,n);
                sumWord+=n;
                if (n>2*(cover ? cover->ReferenceSize() : 0)) ++overRef;
            }
            fprintf(stderr,"TRACEGUIDE-DIAG capHit=%d hasSolution=%d nodes=%zu labels=%zu pending=%zu expanded=%zu guide=%zu movable=%zu marks=%zu ref=%zu maxWord=%zu avgWord=%.1f overRef=%zu\n",
                (int)nodeCapHit,(int)!result.empty(),traceNodes.size(),labels.size(),pending.size(),validExpanded,
                editable.size(),movable.size(),marks,cover ? cover->ReferenceSize() : 0,maxWord,
                labels.empty() ? 0.0 : double(sumWord)/double(labels.size()),overRef);
        }
        free(diag);
    }
    if (capped) *capped=nodeCapHit;
    if (usedNodes) *usedNodes=traceNodes.size();
    if (status) *status=result.empty() ? (nodeCapHit ? TraceStatus::NodeBudgetExhausted : TraceStatus::FrontierExhausted)
        : TraceStatus::Found;
    // Deferred exact-word refinement. A parity-merged label can hide the
    // only arrival whose ordered word matches the reference. It runs
    // inside this same search entry, keeps the remaining node budget and
    // never resets the caller's transaction. Frontier exhaustion of the
    // parity pass alone does not prove the window unsolvable.
    if (result.empty() && cover && !exactWord && mismatch && *mismatch && !nodeCapHit && traceNodes.size()<nodeCap) {
        // The refinement shares the remaining budget and stays bounded:
        // large windows keep the fast result instead of turning into a
        // long exact-word search.
        constexpr std::size_t refinementCap=100000;
        const auto refineLimit=std::min(refinementCap,nodeCap-traceNodes.size());
        bool refineCapped=false;
        std::size_t refineUsed=0;
        auto refined=TraceGuide(entries,exits,accepts,preferred,follows,crossing,departures,
            source,target,marks,movable,editable,slides,maximumLength,cover,&refineCapped,refineLimit,
            true,nullptr,&refineUsed);
        if (!refined.empty()) {
            result=std::move(refined);
            nodeCapHit=false;
        } else if (refineCapped) {
            nodeCapHit=false;
        }
        if (usedNodes) *usedNodes=traceNodes.size()+refineUsed;
        if (capped) *capped=nodeCapHit || refineCapped;
        if (status) *status=!result.empty() ? TraceStatus::Found
            : refineCapped ? TraceStatus::WordRefinementIncomplete : TraceStatus::FrontierExhausted;
        return result;
    }
    return result;
}

bool SealedFaceSeparation(const MapDomain& domain,std::span<const RimEdge> guide,
    std::span<const Point> witnesses,const BoundaryEdgeSupport& supports)
{
    if (witnesses.size()<2 || guide.empty()) return false;
    // Walk between cell centres across seams unusable in BOTH directions.
    // The signed crossings of the old guide along such a walk must sum
    // to zero between any two witnesses. Otherwise the closed difference
    // of old and new guides has different winding at those witnesses.
    const auto sealed=[&](RimEdge e) {
        return e.InMap(domain) && !supports(e) && !supports({e.Low(),e.outward^2});
    };
    std::map<RimEdge,int> crossings;
    for (auto e : guide) if (sealed(e)) {
        ++crossings[e];
        --crossings[{e.Low(),e.outward^2}];
    }
    // Only the endpoints of a nonzero crossing need four signed
    // increments. Give other cells the shared zero row. Unreachable
    // components have no witness and never enter the queue.
    if (std::ranges::none_of(crossings,[](const auto& step){return step.second!=0;})) return false;
    if (std::ranges::all_of(witnesses,[&](Point p){return p==witnesses.front();})) return false;
    constexpr int unseen=std::numeric_limits<int>::min();
    struct Label { int value; std::size_t incident; };
    std::vector<Label> cells(std::size_t(domain.Extent())*domain.Extent(),{unseen,0});
    std::vector<std::array<int,4>> weights(1);
    for (const auto& [e,amount] : crossings) if (amount) {
        auto& at=cells[domain.Index(e.high)];
        if (!at.incident) {
            at.incident=weights.size();
            weights.emplace_back();
        }
        weights[at.incident][e.outward]=amount;
    }
    std::vector<Point> queue;
    for (auto p : witnesses) if (domain.Contains(p)) {
        auto& at=cells[domain.Index(p)];
        if (at.value!=unseen) continue;
        at.value=0;
        queue.push_back(p);
    }
    for (std::size_t i=0;i<queue.size();++i) {
        const auto p=queue[i];
        const auto here=cells[domain.Index(p)];
        for (int dir=0;dir<4;++dir) {
            const RimEdge edge{p,dir};
            if (!domain.Contains(edge.Low())) continue;
            const int delta=weights[here.incident][dir];
            const int expected=here.value+delta;
            auto& next=cells[domain.Index(edge.Low())];
            if (next.value==expected) continue;
            if (!delta && !sealed(edge)) continue;
            if (next.value!=unseen) return true;
            next.value=expected;
            queue.push_back(edge.Low());
        }
    }
    return false;
}

std::vector<RimEdge> JoinGuideEnds(const std::set<Point>& entries,const std::set<Point>& exits,
    const BoundaryEdgeSupport& accepts,const std::set<Point>& movable,std::optional<std::size_t> maximumLength)
{
    return TraceGuide(entries,exits,accepts,{},[](RimEdge,RimEdge){return true;},
        [](auto&,RimEdge){},nullptr,nullptr,exits.size()==1 ? &*exits.begin() : nullptr,0,movable,{},nullptr,maximumLength);
}

bool OnMapPerimeter(const MapDomain& domain,Point vertex)
{
    for (const auto d : {Point{0,0},Point{-1,0},Point{0,-1},Point{-1,-1}})
        if (!domain.Contains(vertex+d)) return true;
    return false;
}

// The far end may belong to a later window of the same curve.
// It is absent from the frame owners until its pieces are placed.
// A whole-span slide has no retained end: its order is checked by
// the signed perimeter closures in SweptArcSides.
bool RetainedArc::Touches(Point vertex) const
{
    return std::ranges::any_of(edges,[&](RimEdge e){return e.Start()==vertex || e.End()==vertex;});
}

bool RetainedArc::Separates(const MapDomain& domain,std::span<const RimEdge> guide) const
{
    if (guide.empty() || vertices.empty()) return false;
    const auto start=guide.front().Start(),finish=guide.back().End();
    // TraceArc may slide a terminal on the rim or choose a loop's
    // opening. Only two distinct, fixed interior joints are a proof.
    if (start==finish || OnMapPerimeter(domain,start) || OnMapPerimeter(domain,finish))
        return false;

    // An intact guide witnesses connectivity in the relaxed graph.
    if (std::ranges::none_of(guide,[&](RimEdge e) {
        const auto p=e.End();
        return p!=start && p!=finish && vertices.contains(p);
    })) return false;

    // Every legal seam is a four-neighbour walk avoiding the retained
    // vertices except for the two joints. Ignore direction, frames and
    // footprints, and allow even a shortcut through the entire exterior.
    // Stop each wave when it first reaches that common exterior.
    enum : unsigned char { Free, First, Last, Held };
    std::vector<unsigned char> marked(std::size_t(domain.Extent())*domain.Extent(),Free);
    for (auto p : vertices) if (domain.Contains(p)) marked[domain.Index(p)]=Held;
    marked[domain.Index(start)]=First;
    marked[domain.Index(finish)]=Last;
    unsigned char escaped=Free;
    std::vector<Point> queue{start,finish};
    for (std::size_t i=0;i<queue.size();++i) {
        const auto p=queue[i];
        const auto side=marked[domain.Index(p)];
        if (side==escaped) continue;
        for (auto step : Direction) {
            const auto next=p+step;
            if (!domain.Contains(next)) {
                if (escaped!=Free) return false;
                escaped=side;
                break;
            }
            auto& other=marked[domain.Index(next)];
            if (other==Held || other==side) continue;
            if (other!=Free) return false;
            other=side;
            queue.push_back(next);
        }
    }
    return true;
}

static std::vector<RimEdge> TraceArc(const MapDomain& domain,std::span<const RimEdge> original,
    std::span<const RimEdge> guide,std::span<const Point> footprint,const BoundaryEdgeSupport& supports,
    const std::set<Point>& retained,const BoundaryFrames* art,
    const GuideIncidence* incident=nullptr,bool paired=false,bool* capped=nullptr,
    std::size_t nodeLimit=1500000,TraceStatus* status=nullptr)
{
    if (capped) *capped=false;
    if (guide.empty()) return {};
    const auto start=guide.front().Start(), finish=guide.back().End();
    const auto perimeter=[&](Point vertex) { return OnMapPerimeter(domain,vertex); };
    // A guide passing around a corner owns one opening on each
    // incident side. Sliding both ends onto just one of those sides
    // would give the entire corner to the opposite face.
    const auto sideOfFrame=[&](Point v) {
        const int u=v.x-v.y,w=v.x+v.y-1-domain.Extent();
        return std::abs(u)*domain.Height()>std::abs(w)*domain.Width() ?
            (u>0 ? 1 : 3) : (w>0 ? 2 : 0);
    };
    const bool cornerArc=art && perimeter(start) && perimeter(finish) &&
        sideOfFrame(start)!=sideOfFrame(finish);
    // A movable end follows the visible terminal image, in any
    // orientation. Retained and interior joints stay exact.
    const auto terminals=[&](Point source,bool first) {
        std::set<Point> contacts{source};
        if (incident && !incident->slides[first ? 0 : 1].empty()) {
            for (const auto& [point,step] : incident->slides[first ? 0 : 1]) contacts.insert(point);
            std::erase_if(contacts,[&](Point p){return retained.contains(p);});
            return contacts;
        }
        if (!art || start==finish || footprint.empty() || !perimeter(source) || retained.contains(source)) return contacts;
        const int side=first ? 0 : 1;
        const auto port=art->terminals[side];
        if (art->edgeFrames[side].empty()) return contacts;
        const RimEdge face{port.cell,CliffOutward(port)};
        const auto corner=first ? face.Start() : face.End();
        const bool exposed=domain.Contains(port.cell) && !domain.Contains(Across(port).cell)
            && perimeter(corner) && !retained.contains(corner) && supports(face);
        contacts.clear();
        for (const auto at : art->edgeFrames[side])
            for (const auto d : {Point{},Point{1,0},Point{0,1},Point{1,1}}) {
                const auto v=at+d;
                if (perimeter(v) && !retained.contains(v) &&
                    (!cornerArc || sideOfFrame(v)==sideOfFrame(source))) contacts.insert(v);
            }
        // A clipped two-sided tile can touch the rim at an internal
        // bend. Trace its entire visible seam before taking an exit.
        if (paired) for (const auto at : art->edgeFrames[side]) {
            const auto current=art->cells.at(at).side;
            for (int d=0; d<4; ++d) {
                const auto next=at+Direction[d];
                const auto it=art->cells.find(next);
                if (it==art->cells.end() || current==it->second.side) continue;
                const auto seam=current==BoundaryProfile::RightLayer ? RimEdge{at,d} : RimEdge{next,d^2};
                contacts.erase(first ? seam.End() : seam.Start());
            }
        }
        if (exposed && contacts.contains(corner)) return std::set<Point>{corner};
        return contacts;
    };
    const auto entries=terminals(start,true),exits=terminals(finish,false);
    std::set<Point> originalContacts;
    for (const auto edge : original) if (perimeter(edge.Start())) originalContacts.insert(edge.Start());
    // The diamond is a retained boundary. Only an actual exposed end
    // may slide on it. A new contact in an interior window cuts one
    // containing face into two even if no native frames overlap.
    const bool exposedEnd=art && start!=finish && (perimeter(start) || perimeter(finish));
    const auto allowed=[&](Point vertex) {
        return entries.contains(vertex) || exits.contains(vertex) || (!retained.contains(vertex)
            && (exposedEnd || !perimeter(vertex) || originalContacts.contains(vertex)));
    };
    const auto accepts=[&](const RimEdge& edge) {
        return allowed(edge.Start()) && allowed(edge.End()) && supports(edge);
    };
    // Diagonally touching frames are not a joint. Following them
    // across the corner would skip the entire intervening native run.
    const auto follows=[&](RimEdge a,RimEdge b) {
        // A return over the same edge has no enclosed face. Reject it
        // before it can conceal a real directed cycle at this seam.
        if (a.Start()==b.End()) return false;
        if (!art || a.outward==b.outward) return true;
        const auto& cells=art->cells;
        for (auto side : {0,1}) {
            const auto p=side ? a.high : a.Low(),q=side ? b.high : b.Low();
            if (p.x==q.x || p.y==q.y || cells.contains({p.x,q.y}) || cells.contains({q.x,p.y})) continue;
            const auto u=cells.find(p),v=cells.find(q);
            if (u==cells.end() || v==cells.end()) continue;
            const auto& first=u->second;
            const auto& next=v->second;
            if (!first.frame || !next.frame || !first.shape || !next.shape) continue;
            const auto x=p-first.frame->offset,y=q-next.frame->offset;
            if (x==y && first.shape==next.shape) return true;
            for (auto input : first.shape->ports) for (auto output : next.shape->ports)
                if (Across(At(input,x))==At(output,y)) return true;
            return false;
        }
        return true;
    };
    const auto interior=start==finish ? SweptArcSides({},original) : std::map<Point,int>{};
    if (start==finish && interior.empty()) return {};
    const auto aligned=[&](std::span<const RimEdge> arc) {
        if (start!=finish) return true;
        if (art) {
            const auto area=TwiceDirectedArea(arc);
            return area && (area>0)==(TwiceDirectedArea(original)>0);
        }
        // A free guide keeps its topological witness until actual mates
        // declare the orientation of the replacement.
        const auto enclosed=SweptArcSides({},arc);
        return std::ranges::any_of(enclosed,[&](const auto& face) {
            const auto old=interior.find(face.first);
            return old!=interior.end() && old->second==face.second;
        });
    };
    const std::set<Point> empty;
    const auto& movable=incident ? incident->movable : empty;
    if (entries.contains(start) && exits.contains(finish) &&
        !movable.contains(start) && std::ranges::none_of(guide,[&](auto e){return movable.contains(e.End());}) &&
        std::ranges::all_of(guide,accepts)
        && std::ranges::adjacent_find(guide,[&](auto a,auto b){return !follows(a,b);})==guide.end() && aligned(guide))
        return {guide.begin(),guide.end()};
    const std::set<RimEdge> preferred(guide.begin(),guide.end());
    std::map<Point,std::vector<RimEdge>> departures;
    std::set<RimEdge> seen;
    for (const auto at : footprint) for (int facing=0; facing<4; ++facing) {
        const auto near=at+Direction[facing];
        for (const auto edge : {RimEdge{at,facing},RimEdge{near,facing^2}}) {
            if (seen.insert(edge).second && accepts(edge)) departures[edge.Start()].push_back(edge);
        }
    }
    const bool anchored=incident && !incident->witnesses.empty() && start!=finish;
    const auto marks=anchored ? incident->witnesses.size() : std::size_t(!interior.empty());
    const auto crossing=[&](auto& flags,const RimEdge& edge) {
        if (!marks) return;
        if (art || !footprint.empty()) {
            if (edge.End()==finish) flags[0]^=1;
            return;
        }
        if (edge.Start().x==edge.End().x) for (std::size_t i=0; i<marks; ++i) {
            const auto p=anchored ? incident->witnesses[i] : interior.begin()->first;
            if (RayCrossing(edge,p)) flags[i]^=1;
        }
    };
    const bool freeGuide=!art && footprint.empty();
    std::optional<GuideCover> cover;
    if (anchored && freeGuide) cover.emplace(incident->witnesses,guide);
    bool mismatch=false;
    std::size_t used=0;
    auto arc=TraceGuide(entries,exits,accepts,preferred,follows,crossing,
        freeGuide ? nullptr : &departures,&start,&finish,marks,movable,
        freeGuide && start!=finish ? guide : std::span<const RimEdge>{},
        cover ? &incident->slides : nullptr,{},cover ? &*cover : nullptr,capped,nodeLimit,
        false,&mismatch,&used,status);
    if (!arc.empty() && !aligned(arc)) return {};
    return arc;
}

std::vector<RimEdge> TraceNativeArc(const MapDomain& domain,std::span<const RimEdge> original,
    std::span<const RimEdge> guide,std::span<const Point> footprint,const BoundaryEdgeSupport& supports,
    const std::set<Point>& retained,const GuideIncidence* incident,bool* capped,std::size_t nodeLimit,
    TraceStatus* status)
{
    return TraceArc(domain,original,guide,footprint,supports,retained,nullptr,incident,false,capped,nodeLimit,status);
}

BoundaryFrames NativeArcFrames(const MapDomain& domain,const CliffRules& rules,const BoundaryProfile& profile,
    const NativeBoundaryChain& chain)
{
    BoundaryFrames incoming;
    if (!chain.Pieces().empty()) {
        const auto& start=chain.Pieces().front();
        const auto& end=chain.Pieces().back();
        incoming.terminals={At(rules.Shape(start.shape).ports[start.entry],start.origin),
            At(rules.Shape(end.shape).ports[end.entry^1],end.origin)};
    }
    for (const auto& piece : chain.Pieces()) {
        const auto& shape=rules.Shape(piece.shape);
        for (const auto& frame : shape.frames) {
            const auto at=piece.origin+frame.offset;
            if (!domain.Contains(at)) continue;
            if (domain.Bounds().PerimeterCell(at)) {
                if (&piece==&chain.Pieces().front()) incoming.edgeFrames[0].push_back(at);
                if (&piece==&chain.Pieces().back()) incoming.edgeFrames[1].push_back(at);
            }
            if (incoming.cells.emplace(at,BoundaryFrameClaim{&frame,piece.contour,
                profile.FrameSide(frame),&shape}).second) incoming.pathOrder.push_back(at);
        }
    }
    return incoming;
}

// Extend both descriptions by the same directed port tangents. Counting
// signed quarter-turns distinguishes a right turn from three left turns,
// even though both options leave by exactly the same native socket.
// A slide, or a half-turn at an ambiguous projected joint, has no common
// directed extension. In those cases the ordinary contact checks apply.
bool ProjectedArc::PreservesRetainedTurns(std::span<const RimEdge> source,
    const std::array<CliffPort,2>& terminals,const RetainedArc& retained) const
{
    if (source.empty() || edges.empty()) return false;
    if (retained.closingArea) {
        // A provisional split can carry a full turn from one span to
        // the next. At closure the actual cycle supersedes that local
        // test. On the unit lattice simplicity also excludes crossings.
        auto ring=edges;
        ring.insert(ring.end(),retained.edges.begin(),retained.edges.end());
        const int area=TwiceDirectedArea(ring);
        return area && *retained.closingArea && (area>0)==(*retained.closingArea>0)
            && ContinuousGuide(ring,true);
    }
    if (retained.vertices.empty() || sweep.empty()) return true;
    const auto entry=ApproachEdge(terminals.front(),0),exit=ApproachEdge(terminals.back(),0);
    const auto rotation=[&](std::span<const RimEdge> path) -> std::optional<int> {
        if (path.front().Start()!=entry.Start() || path.back().End()!=exit.End()) return {};
        int prior=entry.outward,sum=0;
        const auto append=[&](int normal) {
            const auto turn=(normal-prior+4)%4;
            prior=normal;
            if (turn==2) return false;
            sum+=turn==3 ? -1 : turn;
            return true;
        };
        for (const auto& edge : path) if (!append(edge.outward)) return {};
        if (!append(exit.outward)) return {};
        return sum;
    };
    const auto before=rotation(source),after=rotation(edges);
    if (!before || !after || *before==*after) return true;

    // A different turn about a still movable split can be taken back by
    // the next span. Reject only a turn that wraps a retained joint.
    // At a grid vertex the four incident cells must be strictly inside
    // the same swept face. A touch or a slide along its rim is harmless.
    return std::ranges::none_of(retained.vertices,[&](Point vertex) {
        const auto found=sweep.find(vertex);
        if (found==sweep.end()) return false;
        for (auto delta : {Point{-1,0},Point{0,-1},Point{-1,-1}}) {
            const auto other=sweep.find(vertex+delta);
            if (other==sweep.end() || other->second!=found->second) return false;
        }
        return true;
    });
}

// Flood only the incident face cut off by physical pockets. Reaching
// the edge of this footprint is a possible escape. A local rejection
// needs a fully enclosed component and another contact outside it.
static bool PocketCutsFace(std::span<const RimEdge> edges,int side,const std::set<Point>& pockets,
    const auto& inside)
{
    const auto outsideTurn=[&](RimEdge e) {return side==BoundaryProfile::LeftLayer ? e.Low() : e.high;};
    std::vector<Point> cells;
    if (pockets.empty()) return false;
    std::set<Point> incident;
    std::set<RimEdge> walls;
    for (auto e:edges) {
        if (!pockets.contains(outsideTurn(e))) incident.insert(outsideTurn(e));
        walls.insert(e);
        walls.insert({e.Low(),e.outward^2});
    }
    std::set<Point> exterior;
    for (auto p:incident) {
        if (!inside(p) || !std::ranges::any_of(Direction,[&](Point d){return pockets.contains(p+d);}) ||
            exterior.contains(p)) continue;
        std::set<Point> seen{p};
        cells.assign(1,p);
        bool open=false;
        std::size_t contacts=0;
        for (std::size_t i=0;i<cells.size() && !open;++i) {
            const auto at=cells[i];
            if (incident.contains(at)) ++contacts;
            for (int d=0;d<4;++d) {
                const auto q=at+Direction[d];
                if (walls.contains({at,d}) || pockets.contains(q)) continue;
                if (!inside(q) || exterior.contains(q)) {open=true;break;}
                if (seen.insert(q).second) cells.push_back(q);
            }
        }
        if (!open && contacts<incident.size()) return true;
        if (open) exterior.insert(cells.begin(),cells.end());
    }
    return false;
}

// A ring of native contacts can bound a face that the centre line
// never enters. At fill time that ring owns its interior. If it faces
// the connected layer but all its frames are across the physical arc,
// the new face would have only diagonal contact (or none) with that
// layer. Prove this only within the current chain and its two mates.
static bool SealsSeparateFace(const MapDomain& domain,const TerrainDraft& fixed,
    const BoundaryProfile& profile,std::size_t id,std::span<const RimEdge> edges,
    const RetainedArc& retained,std::span<const Point> contacts,const auto& frameAt)
{
    const int side=profile.connectedLayer;
    if (side<0 || contacts.empty()) return false;
    // At a convex turn the two outside cells have only two common
    // neighbours. One belongs to the opposite face. If the other lies
    // beyond the diamond, the connected side ends at a point contact.
    const auto insideTurn=[&](RimEdge e) {return side==BoundaryProfile::LeftLayer ? e.high : e.Low();};
    const auto outsideTurn=[&](RimEdge e) {return side==BoundaryProfile::LeftLayer ? e.Low() : e.high;};
    const auto clipped=[&](RimEdge a,RimEdge b) {
        if (a.End()!=b.Start() || insideTurn(a)!=insideTurn(b)) return false;
        const auto p=outsideTurn(a),q=outsideTurn(b);
        return domain.Contains(p) && domain.Contains(q) && !domain.Contains(p+q-insideTurn(a));
    };
    for (std::size_t i=1;i<edges.size();++i) if (clipped(edges[i-1],edges[i])) return true;
    for (auto e : {edges.front(),edges.back()}) if (domain.Bounds().PerimeterCell(outsideTurn(e))) {
        for (const auto& peer : retained.edges)
            if ((clipped(peer,e) || clipped(e,peer)) && retained.vertices.contains(peer.Start()) &&
                retained.vertices.contains(peer.End())) return true;
    }
    Point lo=contacts.front(),hi=lo;
    for (auto at : contacts) {
        lo.x=std::min(lo.x,at.x); lo.y=std::min(lo.y,at.y);
        hi.x=std::max(hi.x,at.x); hi.y=std::max(hi.y,at.y);
    }
    const auto inside=[&](Point p) {
        return p.x>lo.x && p.x<hi.x && p.y>lo.y && p.y<hi.y && domain.Contains(p);
    };
    const auto faces=[&](const BoundaryFrameClaim& f,Point p,int d,int layer) {
        return f.frame && f.shape && f.contour==id &&
            profile.ContactSide(*f.shape,*f.frame,p-f.frame->offset,p+Direction[d],d)==layer;
    };
    std::map<Point,Point> components;
    std::vector<Point> cells;
    const auto sealed=[&](Point start,int layer) {
        cells.assign(1,start);
        components.emplace(start,start);
        for (std::size_t i=0;i<cells.size();++i) {
            const auto p=cells[i];
            const auto at=domain.Index(p);
            if ((!fixed.clearLandings.empty() && fixed.clearLandings[at]) ||
                (!fixed.boundaryFrames.empty() && fixed.boundaryFrames[at])) return false;
            for (int d=0;d<4;++d) {
                const auto q=p+Direction[d];
                if (!domain.Contains(q)) return false;
                const auto peer=frameAt(q);
                if (peer.frame) {
                    if (!faces(peer,q,d^2,layer)) return false;
                } else {
                    if (!inside(q)) return false;
                    const auto [it,fresh]=components.emplace(q,start);
                    if (fresh) cells.push_back(q);
                    else if (it->second!=start) return false;
                }
            }
        }
        if (layer!=side) return true;
        // No trace may intervene between the starting frame and any
        // other frame of this pocket. Otherwise their sides can differ.
        const auto contains=[&](Point p) {
            const auto it=components.find(p);
            return it!=components.end() && it->second==start;
        };
        const auto touches=[&](RimEdge e) { return contains(e.high) || contains(e.Low()); };
        return std::ranges::none_of(edges,touches) && std::ranges::none_of(retained.edges,touches);
    };
    for (auto e : edges) {
        const auto outside=side==BoundaryProfile::LeftLayer ? e.high : e.Low();
        const auto frame=frameAt(outside);
        for (int d=0;d<4;++d) {
            const auto p=outside+Direction[d];
            if (inside(p) && !components.contains(p) && !frameAt(p).frame && faces(frame,outside,d,side) && sealed(p,side))
                return true;
        }
    }
    // An enclosed native face overrides the side of the projected
    // trace on its own cells. An opposite pocket can close the last
    // narrow outlet *between* the trace and the pocket, even when
    // neither one separates the connected layer by itself.
    components.clear();
    std::set<Point> pockets;
    for (auto e:edges) {
        const auto p=outsideTurn(e);
        const auto frame=frameAt(p);
        for (int d=0;d<4;++d) {
            const auto q=p+Direction[d];
            if (inside(q) && !components.contains(q) && !frameAt(q).frame &&
                faces(frame,p,d,side^1) && sealed(q,side^1))
                pockets.insert(cells.begin(),cells.end());
        }
    }
    return PocketCutsFace(edges,side,pockets,inside);
}

std::optional<ProjectedArc> ProjectNativeArc(const MapDomain& domain,const TerrainDraft& fixed,
    std::span<const Contour> contours,std::size_t id,std::span<const RimEdge> original,std::span<const RimEdge> guide,
    const BoundaryFrames& incoming,const BoundaryFrameLookup& remaining,const RetainedArc& retained,
    std::string* rejection)
{
    const auto reject=[&](const char* reason) -> std::optional<ProjectedArc> {
        if (rejection) *rejection=reason;
        return {};
    };
    const auto& contour=contours[id];
    const auto& profile=ProfileFor(contour);
    const int right=profile.SurfaceForSide(contour,BoundaryProfile::RightLayer).level;
    const int left=profile.SurfaceForSide(contour,BoundaryProfile::LeftLayer).level;
    for (const auto at : incoming.pathOrder) if (remaining(at).frame) return reject("native frames overlap");
    const auto frameAt=[&](Point at) {
        if (const auto proposed=incoming.cells.find(at); proposed!=incoming.cells.end()) return proposed->second;
        return remaining(at);
    };
    // A traversable frame, even a flat wing at the foot of a cliff,
    // cannot supply a vertical face. Bare contacts must match both
    // vertices. A native face covering the cell owns its own seam.
    const auto meetsFixedSurface=[&](Point at,int level) {
        if (fixed.keyFrames[domain.Index(at)] || frameAt(at).frame) return true;
        for (int side=0; side<4; ++side) {
            const auto next=at+Direction[side];
            if (!domain.Contains(next)) continue;
            const auto i=domain.Index(next);
            if (!fixed.keyFrames[i] || !fixed.walkableFrames[i]) continue;
            const auto& cell=fixed.cells[i];
            if (RampEdge(cell.elevation,cell.slope,side^2)!=std::pair{level,level}) return false;
        }
        return true;
    };
    // A fixed attachment specifies a directed edge, not just
    // its corner. Never turn onto the fixed frame itself.
    const auto attaches=[&](int end) {
        if (guide.empty()) return false;
        const auto port=Across(incoming.terminals[end]);
        return domain.Contains(port.cell) && fixed.keyFrames[domain.Index(port.cell)]
            && ApproachEdge(port,1)==(end ? guide.back() : guide.front());
    };
    const bool fixedEntry=attaches(0),fixedExit=attaches(1);
    const auto supports=[&](const RimEdge& edge) {
        if (fixedEntry && edge.Start()==guide.front().Start() && edge!=guide.front()) return false;
        if (fixedExit && edge.End()==guide.back().End() && edge!=guide.back()) return false;
        return domain.Contains(edge.high) && domain.Contains(edge.Low())
            && meetsFixedSurface(edge.high,right) && meetsFixedSurface(edge.Low(),left)
            && NativeBoundarySupports(profile,id,edge,frameAt,
                FixedFrameSupportsEdge(fixed,domain,id,edge.high,edge.outward,left),
                FixedFrameSupportsEdge(fixed,domain,id,edge.Low(),edge.outward^2,right));
    };
    // A projected joint need not touch the incoming piece itself. The
    // mate on the retained side can supply faces up to the actual vertex.
    auto contacts=incoming.pathOrder;
    std::set<Point> included;
    const auto includeMate=[&](Point at) {
        if (!domain.Contains(at)) return;
        const auto claim=remaining(at);
        if (!claim.frame || !claim.shape || claim.contour!=id) return;
        const auto origin=at-claim.frame->offset;
        if (!included.insert(origin+claim.shape->frames.front().offset).second) return;
        for (const auto& frame : claim.shape->frames) {
            const auto cell=origin+frame.offset;
            if (domain.Contains(cell)) contacts.push_back(cell);
        }
    };
    if (!guide.empty()) {
        for (auto v : {guide.front().Start(),guide.back().End()})
            for (auto d : {Point{},Point{-1,0},Point{0,-1},Point{-1,-1}}) includeMate(v+d);
        for (const auto& port : incoming.terminals) includeMate(Across(port).cell);
    }
    bool searchCapped=false;
    auto edges=TraceArc(domain,original,guide,contacts,supports,retained.vertices,&incoming,nullptr,profile.needsBothFaces,
        &searchCapped);
    if (edges.empty()) return reject(searchCapped ? "native edge trace search capped before a passage was found"
        : "no continuous native edge trace");
    // A clipped mouth may be reduced to the two faces of a
    // single cell. A frame on the opposite plane cannot be the sole
    // remaining support of that side.
    if (!incoming.edgeFrames[0].empty() && !incoming.edgeFrames[1].empty()) {
        for (int side : {BoundaryProfile::LeftLayer,BoundaryProfile::RightLayer}) {
            const auto cell=[&](RimEdge e) { return side==BoundaryProfile::LeftLayer ? e.Low() : e.high; };
            const auto p=cell(edges.front());
            const auto here=frameAt(p);
            if (here.frame && here.side!=side && std::ranges::all_of(edges,[&](RimEdge e){return cell(e)==p;}))
                return reject("clipped arc left no support on one side");
        }
    }
    if (SealsSeparateFace(domain,fixed,profile,id,edges,retained,contacts,frameAt))
        return reject("native contacts isolated a connected face");
    // Compare the reduced crossing word of the two directed arcs.
    // An arm may bend freely or double back across a cut. Sweeping a
    // source or separating the branches of a junction changes the word.
    if (!PreservesFacePoints(original,edges,edges.front().Start(),edges.back().End(),fixed.faceWitnesses))
        return reject("arc changed face incidence");
    // At the diamond rim, two consecutive images can meet only at a
    // corner after clipping. Sliding to that vertex must not skip the
    // visible terminal image and leave its exposed face on the far side.
    for (int end : {0,1}) {
        const auto& rim=incoming.edgeFrames[end];
        if (rim.empty() || (end ? edges.back().End()==original.back().End()
            : edges.front().Start()==original.front().Start())) continue;
        if (std::ranges::none_of(edges,[&](RimEdge e) {
            return std::ranges::any_of(rim,[&](Point p){return p==e.high || p==e.Low();});
        })) return reject("perimeter slide missed the terminal image");
    }
    // Two opposite bends at one vertex leave only a diagonal connection
    // between the incident faces. Do not introduce that contact between
    // unrelated ordinary runs. A pre-existing joint or an exposed end
    // belongs to the connection plan and retains its own socket rules.
    for (std::size_t i=1;i<edges.size();++i) {
        const auto before=edges[i-1],after=edges[i];
        if (before.outward==after.outward) continue;
        const auto v=after.Start();
        if (std::ranges::any_of(original,[&](RimEdge e){return e.Start()==v || e.End()==v;})) continue;
        const auto opposite=[&](RimEdge e) {
            const int d=e.outward^2;
            return RimEdge{v-RimEdge{{},d}.Start(),d};
        };
        const auto next=opposite(after);
        const auto prior=opposite(before);
        const RimEdge prev{prior.high-(prior.End()-v),prior.outward};
        for (auto p : {prev.high,prev.Low(),next.high,next.Low()}) {
            if (!domain.Contains(p)) continue;
            const auto peer=remaining(p);
            if (!peer.settled || peer.contour==id) continue;
            const auto& arc=peer.settled->Edges();
            const auto it=std::ranges::find(arc,next);
            if (it!=arc.end() && (it!=arc.begin() ? it[-1]==prev :
                peer.settled->closed && arc.back()==prev)) return reject("new diagonal contact with a settled bend");
        }
    }
    if (!fixed.frameDivisions.empty()) for (auto e:original) {
        const auto v=e.Start();
        if (fixed.frameDivisions.contains(v) && v!=original.front().Start() &&
            std::ranges::none_of(edges,[&](RimEdge next){return next.Start()==v;}))
            return reject("arc would merge enclosing faces at the frame");
    }
    const auto occupiedEnd=[&](Point vertex) {
        if (!contour.closed && retained.Touches(vertex)) return true;
        for (const auto d : {Point{},Point{-1,0},Point{0,-1},Point{-1,-1}}) {
            const auto p=vertex+d;
            if (!domain.Contains(p)) continue;
            const auto owner=remaining(p);
            if (!owner.settled || owner.contour==id || owner.settled->closed) continue;
            const auto& rim=owner.settled->Edges();
            if (!rim.empty() && (rim.front().Start()==vertex || rim.back().End()==vertex)) return true;
        }
        return false;
    };
    auto sweep=SweptArcSides(domain,original,edges,occupiedEnd);
    if (!sweep) return reject("invalid swept region or occupied end");
    for (const auto& [p,side] : *sweep) {
        const auto i=domain.Index(p);
        // A replacement may go around any free ground. Sweeping over
        // a fixture would switch its other sockets to the opposite side.
        if (fixed.keyFrames[i] || domain.fixtures.Obstacles().RequiresFrame(p)) return reject("arc crossed a fixed frame");
        if (fixed.OpenGround(i)) return reject("arc crossed reserved open ground");
    }
    // A window can pass around a complete island without touching
    // any of its edges. Its inside must stay in the same enclosing face,
    // including while neighbouring pieces are temporarily withdrawn.
    if (!PreservesEnclosedFaces(contours,id,*sweep)) return reject("arc swept an enclosed face");
    if (!CurveCrossings{fixed.crossings,contours}.Retained(contour,*sweep,edges,retained.edges)) return reject("arc lost a required crossing");
    ProjectedArc projection{std::move(edges),std::move(*sweep)};
    if (!projection.PreservesRetainedTurns(original,incoming.terminals,retained))
        return reject(retained.closingArea ? "actual ring is open, non-simple or reversed"
            : "arc changed rotation around a retained joint");
    return projection;
}

std::optional<int> NearestArcSide(std::span<const RimEdge> arc,Point at)
{
    constexpr int left=BoundaryProfile::LeftLayer, right=BoundaryProfile::RightLayer;
    int distance=std::numeric_limits<int>::max();
    unsigned sides=0;
    for (const auto& edge : arc) for (const int side : {left,right}) {
        const auto near=(side==right ? edge.high : edge.Low())-at;
        const int length=std::abs(near.x)+std::abs(near.y);
        if (length<distance) { distance=length; sides=0; }
        if (length==distance) sides|=1u<<side;
    }
    if (sides==(1u<<left)) return left;
    if (sides==(1u<<right)) return right;
    return {};
}

namespace
{
std::vector<int> FillBoundaryValues(const MapDomain& domain,std::span<const Contour> contours,
    std::span<const BoundaryFill> fills,std::span<const NativeRegionBoundary> nativeRegions,
    int BoundaryFillCell::* value,int defaultValue=0,const std::vector<bool>* scope=nullptr)
{
    const auto size=static_cast<std::size_t>(domain.Extent())*domain.Extent();
    std::vector<unsigned char> barriers(size);
    std::vector<int> required(size,-1), values(size,-1);
    std::vector<int> nativeRegion(size,-1);
    for (std::size_t id=0; id<nativeRegions.size(); ++id)
        for (const auto at : nativeRegions[id].cells) nativeRegion[domain.Index(at)]=static_cast<int>(id);
    const auto constrain=[&](Point at,int side,int label) {
        const auto index=domain.Index(at);
        if (required[index]>=0 && required[index]!=label)
            throw std::runtime_error("inconsistent sides of final boundary at ("+std::to_string(at.x)+","+std::to_string(at.y)+")");
        required[index]=label;
        barriers[index]|=1u<<side;
    };
    for (std::size_t id=0; id<contours.size(); ++id) {
        const int left=fills[id][BoundaryProfile::LeftLayer].*value;
        const int right=fills[id][BoundaryProfile::RightLayer].*value;
        if (left==right) continue;
        for (const auto& edge : contours[id].Edges()) {
            const auto high=domain.Index(edge.high), low=domain.Index(edge.Low());
            if (nativeRegion[high]>=0 && nativeRegion[high]==nativeRegion[low]) continue;
            if (nativeRegion[high]<0) constrain(edge.high,edge.outward,right);
            if (nativeRegion[low]<0) constrain(edge.Low(),edge.outward^2,left);
        }
    }
    // An enclosing native face replaces the provisional rim where it
    // meets the unpaved region. The frame itself is not a fill seed.
    for (const auto& region : nativeRegions) {
        const int label=fills[region.contour][region.side].*value;
        for (const auto& rim : region.rims) for (const auto& edge : rim.Edges()) {
            const bool right=region.side==BoundaryProfile::RightLayer;
            const Point inside=right ? edge.high : edge.Low();
            const Point outside=right ? edge.Low() : edge.high;
            const int direction=right ? edge.outward : edge.outward^2;
            constrain(inside,direction,label);
            barriers[domain.Index(outside)]|=1u<<(direction^2);
        }
    }
    // A retained native frame or selection edge closes a local domain.
    // Only the newly solved edges supply labels inside it.
    std::vector<bool> visited(size);
    std::vector<int> contact;
    if (scope) for (std::size_t i=0;i<size;++i) visited[i]=!(*scope)[i];
    std::vector<Point> component;
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        const Point start{x,y};
        const auto index=domain.Index(start);
        if (!domain.Contains(start) || visited[index]) continue;
        component.assign(1,start);
        visited[index]=true;
        int label=-1;
        for (std::size_t i=0; i<component.size(); ++i) {
            const auto at=component[i];
            const auto cell=domain.Index(at);
            if (required[cell]>=0) {
                if (label>=0 && label!=required[cell])
                    throw std::runtime_error("final boundaries do not separate their sides at ("+std::to_string(at.x)+","+std::to_string(at.y)+")");
                label=required[cell];
            }
            for (int side=0; side<4; ++side) {
                if (barriers[cell]&(1u<<side)) continue;
                const auto next=at+Direction[side];
                if (!domain.Contains(next)) continue;
                const auto nextIndex=domain.Index(next);
                if (visited[nextIndex]) continue;
                visited[nextIndex]=true;
                component.push_back(next);
            }
        }
        // The perimeter of a closed native face can isolate a strip of
        // its own frames against the physical map edge. There is no
        // unpaved cell to carry a side constraint there. Use the actual
        // frame side only for a wholly occupied, unlabelled component,
        // never to seed adjacent ground or override a directed edge.
        if (label<0 && !nativeRegions.empty()) {
            if (contact.empty()) {
                contact.assign(size,-1);
                for (const auto& region:nativeRegions)
                    for (const auto& [at,side]:region.frameSides)
                        contact[domain.Index(at)]=fills[region.contour][side].*value;
            }
            const int sideValue=contact[index];
            if (sideValue>=0 && std::ranges::all_of(component,[&](Point p) {
                return contact[domain.Index(p)]==sideValue;
            })) label=sideValue;
        }
        for (const auto at : component) values[domain.Index(at)]=label<0 ? defaultValue : label;
    }
    return values;
}
}

std::vector<NativeRegionBoundary> TraceNativeRegionBoundaries(const MapDomain& domain,const CliffRules& rules,
    std::span<const Contour> contours,std::span<const BoundaryPlacement> pieces,const TerrainDraft& fixed)
{
    struct Face { const BoundaryPlacement* piece=nullptr; const CliffFrame* frame=nullptr; };
    std::vector<Face> faces(fixed.keyFrames.size());
    std::vector<bool> occupied=fixed.boundaryFrames;
    for (const auto& piece : pieces) for (const auto& frame : rules.Shape(piece.shape).frames) {
        const auto at=piece.origin+frame.offset;
        if (!domain.Contains(at)) continue;
        const auto index=domain.Index(at);
        occupied[index]=true;
        faces[index]={&piece,&frame};
    }
    std::vector<NativeRegionBoundary> regions;
    std::vector<bool> visited=occupied;
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        const Point start{x,y};
        const auto index=domain.Index(start);
        if (!domain.Contains(start) || visited[index]) continue;
        NativeRegionBoundary region{contours.size(),-1,{}, {start}};
        std::vector<RimEdge> boundary;
        visited[index]=true;
        bool bounded=true;
        for (std::size_t i=0; i<region.cells.size(); ++i) {
            const auto at=region.cells[i];
            if (fixed.clearLandings[domain.Index(at)]) bounded=false;
            for (int direction=0; direction<4; ++direction) {
                const auto near=at+Direction[direction];
                if (!domain.Contains(near)) { bounded=false; continue; }
                const auto peer=domain.Index(near);
                if (!occupied[peer]) {
                    if (!visited[peer]) { visited[peer]=true; region.cells.push_back(near); }
                    continue;
                }
                if (!bounded) continue;
                const auto& face=faces[peer];
                if (!face.piece) { bounded=false; continue; }
                const auto id=face.piece->contour;
                const auto& profile=ProfileFor(contours[id]);
                const auto side=profile.ContactSide(rules.Shape(face.piece->shape),*face.frame,face.piece->origin,at,direction^2);
                if (!side || (region.side>=0 && (region.contour!=id || region.side!=*side))) {
                    bounded=false;
                    continue;
                }
                region.contour=id;
                region.side=*side;
                region.frameSides.emplace_back(near,profile.FrameSide(*face.frame));
                boundary.push_back(*side==BoundaryProfile::RightLayer ? RimEdge{at,direction} : RimEdge{near,direction^2});
            }
        }
        if (!bounded || boundary.empty()) continue;
        region.rims=OrderRegionRims(std::move(boundary));
        if (!region.rims.empty() && std::ranges::all_of(region.rims,&Contour::closed)) regions.push_back(std::move(region));
    }
    return regions;
}

FilledBoundarySurface::FilledBoundarySurface(const MapDomain& domain,std::vector<int> levels)
    : ground(domain.Width(),domain.Height())
{
    ground.fixtures=domain.fixtures;
    ground.UseFilledLevels(std::move(levels));
}

FilledBoundarySurface FilledBoundarySurface::FillBoundarySurface(const MapDomain& domain,int baseLevel,std::span<const Contour> contours,
    std::span<const BoundaryFill> fills,std::span<const NativeRegionBoundary> nativeRegions,bool hasWater,const std::vector<bool>* scope)
{
    FilledBoundarySurface surface(domain,FillBoundaryValues(domain,contours,fills,nativeRegions,
        &BoundaryFillCell::level,baseLevel,scope));
    if (hasWater) {
        surface.wet=FillBoundaryValues(domain,contours,fills,nativeRegions,&BoundaryFillCell::waterOwner,0,scope);
        std::ranges::replace(surface.wet,-1,0);
    }
    if (std::ranges::any_of(fills,[](const BoundaryFill& fill) { return fill[0].tile || fill[1].tile; }))
        surface.tiles=FillBoundaryValues(domain,contours,fills,nativeRegions,&BoundaryFillCell::tile,0,scope);
    return surface;
}



namespace
{
int Distance(Point a,Point b)
{
    return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y));
}

struct AnchorChoice {
    CliffPort entry;
    Point origin;
    std::size_t shape;
    int entryEnd;
    std::uint32_t rank;
};

class NativeBoundaryWindows {
public:
    NativeBoundaryWindows(const MapDomain& ground,const CliffRules& rules,const TerrainDraft& fixed,std::vector<Contour>& contours,
        const BoundaryWindowSearch& search,WalkConnectivity* walking)
        : ground_(ground),rules_(rules),fixed_(fixed),contours_(contours),search_(search),
          frames_(static_cast<std::size_t>(ground.Extent())*ground.Extent()),walking_(walking) {}

    void Mark(const BoundaryPlacement& piece,bool occupied)
    {
        const auto& shape=rules_.Shape(piece.shape);
        const auto& contour=contours_[piece.contour];
        const auto& profile=ProfileFor(contour);
        for (const auto& frame : shape.frames) {
            const auto at=piece.origin+frame.offset;
            if (ground_.Contains(at)) frames_[ground_.Index(at)]=occupied
                ? BoundaryFrameClaim{&frame,piece.contour,profile.FrameSide(frame),&shape,&contour}
                : BoundaryFrameClaim{};
        }
    }

    bool Fit(std::vector<BoundaryPlacement>& course,std::uint32_t seed,bool findMissing)
    {
        const auto& anchors=rules_.WindowAnchors(ProfileFor(contours_[course.front().contour]).family);
        std::vector<AnchorChoice> choices;
        for (const auto& piece : course) {
            const auto start=Port(piece,piece.entry);
            if (!ground_.Contains(start.cell) || !ground_.Contains(Across(start).cell)) continue;
            for (const auto shape : anchors) for (int end=0; end<2; ++end) {
                const auto& native=rules_.Shape(shape);
                const auto port=native.ports[end];
                if (port.facing!=start.facing || port.side!=start.side) continue;
                const auto origin=start.cell-port.cell;
                const auto rank=CoordinateHash(origin.x,origin.y,seed^static_cast<std::uint32_t>(0x51a2u+shape));
                if ((rank%100>=native.anchorPreference->samplePercent)==findMissing) choices.push_back({start,origin,shape,end,rank});
            }
        }
        std::ranges::stable_sort(choices,{},&AnchorChoice::rank);
        bool changed=false;
        for (const auto& choice : choices) {
            const auto& shape=rules_.Shape(choice.shape);
            auto& placed=accepted_[choice.shape];
            if ((findMissing && !placed.empty()) ||
                std::ranges::any_of(placed,[&](Point at) { return Distance(at,choice.origin)<shape.anchorPreference->spacing; })) continue;
            const auto first=std::ranges::find_if(course,[&](const auto& piece) { return Port(piece,piece.entry)==choice.entry; });
            if (first==course.end()) continue;
            const BoundaryPlacement anchor{choice.origin,choice.shape,first->contour,first->datum,
                shape.tileVariants.front(),choice.entryEnd};
            if (TryWindow(course,static_cast<std::size_t>(first-course.begin()),anchor)) {
                placed.push_back(choice.origin);
                changed=true;
            }
        }
        return changed;
    }

private:
    CliffPort Port(const BoundaryPlacement& piece,int end) const { return At(rules_.Shape(piece.shape).ports[end],piece.origin); }

    bool TryWindow(std::vector<BoundaryPlacement>& course,std::size_t first,const BoundaryPlacement& anchor)
    {
        std::vector<std::pair<int,std::size_t>> targets;
        const auto source=Port(anchor,anchor.entry^1).cell;
        for (std::size_t i=first; i<std::min(course.size(),first+16); ++i) {
            const auto& old=course[i];
            if (rules_.Shape(old.shape).anchorPreference || Distance(old.origin,anchor.origin)>15) break;
            const auto exit=Port(old,old.entry^1);
            // A picture exchange is local to the withdrawn arc. A distal
            // mismatch is not a reason to re-route the surrounding course.
            const int gap=Distance(source,exit.cell);
            if (gap<=CliffPortApproach && ground_.Contains(exit.cell) && ground_.Contains(Across(exit).cell))
                targets.emplace_back(gap,i+1);
        }
        std::ranges::stable_sort(targets,{},&std::pair<int,std::size_t>::first);
        for (const auto& [distance,past] : targets) {
            std::set<Point> removed;
            for (const auto& old : std::span(course).subspan(first,past-first))
                for (const auto& frame : rules_.Shape(old.shape).frames) removed.insert(old.origin+frame.offset);
            const auto remaining=[&](Point at) {
                return removed.contains(at) ? BoundaryFrameClaim{} : frames_[ground_.Index(at)];
            };
            if (std::ranges::any_of(rules_.Shape(anchor.shape).frames,[&](const CliffFrame& frame) {
                const auto at=anchor.origin+frame.offset;
                return !ground_.Contains(at) || remaining(at).frame ||
                    (!removed.contains(at) && fixed_.clearLandings[ground_.Index(at)]);
            })) continue;
            const auto& shape=rules_.Shape(anchor.shape);
            if (AttachNativeFrame(ground_,rules_,fixed_,ProfileFor(contours_[anchor.contour]),
                shape,anchor.origin,anchor.datum,remaining).conflict) continue;
            const auto apply=[&](const NativeBoundaryChain& chain) { return TrySpan(course,first,past,chain); };
            if (search_({course,first,past},anchor,apply,remaining)) return true;
        }
        return false;
    }

    bool TrySpan(std::vector<BoundaryPlacement>& course,std::size_t first,std::size_t past,
        const NativeBoundaryChain& chain)
    {
        const auto path=chain.Pieces();
        const auto id=path.front().contour;
        auto& contour=contours_[id];
        auto replacement=course;
        const auto insert=replacement.erase(replacement.begin()+first,replacement.begin()+past);
        replacement.insert(insert,path.begin(),path.end());
        if (!NativeBoundaryRunFits(rules_,contour,replacement)) return false;
        const auto& profile=ProfileFor(contour);
        const auto oldEntry=Port(course[first],course[first].entry);
        const auto oldExit=Port(course[past-1],course[past-1].entry^1);
        const auto start=std::ranges::find(contour.Edges(),RimEdge{oldEntry.cell,CliffOutward(oldEntry)});
        const auto end=std::ranges::find(contour.Edges(),RimEdge{oldExit.cell,CliffOutward(oldExit)});
        if (start==contour.Edges().end() || end==contour.Edges().end() || (!contour.closed && end<start)) return false;
        const auto count=contour.Edges().size();
        const auto begin=static_cast<std::size_t>(start-contour.Edges().begin());
        const auto length=(static_cast<std::size_t>(end-contour.Edges().begin())+count-begin)%count+1;
        if (length==count) return false;
        std::vector<RimEdge> guide;
        for (std::size_t i=0; i<length; ++i) guide.push_back(contour.Edges()[(begin+i)%count]);

        const auto incoming=NativeArcFrames(ground_,rules_,profile,chain);
        std::set<Point> removed;
        for (std::size_t i=first; i<past; ++i) for (const auto& frame : rules_.Shape(course[i].shape).frames) {
            const auto at=course[i].origin+frame.offset;
            if (!ground_.Contains(at)) return false;
            removed.insert(at);
        }
        const auto remaining=[&](Point at) {
            return removed.contains(at) ? BoundaryFrameClaim{} : frames_[ground_.Index(at)];
        };
        const auto frameAt=[&](Point at) {
            if (const auto part=incoming.cells.find(at); part!=incoming.cells.end()) return part->second;
            return remaining(at);
        };
        auto retained=RetainArc(contour.Edges(),begin,length);
        if (contour.closed) retained.closingArea=TwiceDirectedArea(contour.Edges());
        auto projected=ProjectNativeArc(ground_,fixed_,contours_,id,guide,guide,incoming,remaining,retained);
        if (!projected) return false;
        auto& [arc,sweep]=*projected;
        // This optional replacement competes with a legal existing
        // chain. Do not take additional access away from open sockets
        // merely to insert a different picture.
        for (const auto at : incoming.pathOrder)
            if (!removed.contains(at) && fixed_.clearLandings[ground_.Index(at)]) return false;
        // Compare attached cells as well as the painted frames. The
        // old course already connects, so a style replacement must
        // not take a new approach away from another curve.
        const auto contacts=[&](std::span<const BoundaryPlacement> pieces) {
            std::set<Point> held;
            for (const auto& piece : pieces)
                AttachNativeFrame(ground_,rules_,fixed_,profile,rules_.Shape(piece.shape),
                    piece.origin,piece.datum,remaining,&held);
            return held;
        };
        const auto next=contacts(path);
        if (!next.empty() && !std::ranges::includes(contacts(std::span(course).subspan(first,past-first)),next))
            return false;
        auto footprint=margins_;
        const auto& anchor=path.front();
        footprint.Include(rules_.Shape(anchor.shape),anchor.origin,anchor.datum);
        if (!footprint.Meets(ground_,fixed_,frameAt,*projected,anchor.datum)) return false;
        auto edges=std::move(arc);
        for (std::size_t i=length; i<count; ++i) edges.push_back(contour.Edges()[(begin+i)%count]);
        auto rims=TryOrderRegionRims(std::move(edges));
        if (!rims || rims->size()!=1 || rims->front().closed!=contour.closed) return false;
        auto& rim=rims->front().Edges();
        if (!contour.closed && (rim.front().Start()!=contour.Edges().front().Start() || rim.back().End()!=contour.Edges().back().End()))
            return false;

        if (!NativeBoundaryMacroFits(rules_,replacement,course)) return false;
        if (walking_) {
            WalkConnectivity::Changes changed,previous;
            for (const auto& [at,side] : sweep) if (!frameAt(at).frame)
                walking_->AddGroundChange(changed,at,profile.SurfaceForSide(contour,side));
            for (const auto at : removed) if (!incoming.cells.contains(at) && !sweep.contains(at))
                walking_->AddGroundChange(changed,at,profile.SurfaceForSide(contour,frames_[ground_.Index(at)].side));
            for (const auto& [at,claim] : incoming.cells)
                changed[at]=WalkConnectivity::FrameContact(*claim.frame,contour.low);
            if (walking_->Accept(changed,previous)) return false;
        }
        for (std::size_t i=first; i<past; ++i) Mark(course[i],false);
        for (const auto& piece : path) Mark(piece,true);
        auto& replacementRim=rims->front();
        replacementRim.low=contour.low;
        replacementRim.waterRegion=contour.waterRegion;
        replacementRim.heightStep=contour.heightStep;
        contour=std::move(replacementRim);
        margins_=std::move(footprint);
        course=std::move(replacement);
        return true;
    }

    const MapDomain& ground_;
    const CliffRules& rules_;
    const TerrainDraft& fixed_;
    std::vector<Contour>& contours_;
    const BoundaryWindowSearch& search_;
    std::vector<BoundaryFrameClaim> frames_;
    WalkConnectivity* walking_;
    BeachFootprint margins_;
    std::map<std::size_t,std::vector<Point>> accepted_;
};
}

bool FitBoundaryWindows(const MapDomain& ground,const CliffRules& rules,
    const TerrainDraft& fixed,std::vector<Contour>& contours,std::vector<BoundaryPlacement>& placements,
    std::uint32_t seed,
    const BoundaryWindowSearch& search,WalkConnectivity* walking)
{
    if (std::ranges::none_of(contours,[&](const Contour& contour) { return !rules.WindowAnchors(ProfileFor(contour).family).empty(); }))
        return false;
    NativeBoundaryWindows fitter(ground,rules,fixed,contours,search,walking && walking->Active() ? walking : nullptr);
    for (const auto& piece : placements) fitter.Mark(piece,true);
    const auto fitCourses=[&](bool findMissing) {
        bool changed=false;
        for (std::size_t first=0; first<placements.size();) {
            const auto id=placements[first].contour;
            std::size_t past=first+1;
            while (past<placements.size() && placements[past].contour==id) ++past;
            if (rules.WindowAnchors(ProfileFor(contours[id]).family).empty()) {
                first=past;
                continue;
            }
            std::vector<BoundaryPlacement> course(placements.begin()+first,placements.begin()+past);
            if (!fitter.Fit(course,seed,findMissing)) {
                first=past;
                continue;
            }
            const auto insert=placements.erase(placements.begin()+first,placements.begin()+past);
            placements.insert(insert,course.begin(),course.end());
            first+=course.size();
            changed=true;
        }
        return changed;
    };
    bool changed=fitCourses(false);
    return fitCourses(true) || changed;
}
}

