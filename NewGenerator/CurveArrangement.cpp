#include "CurveArrangement.h"
#include "ContourEdit.h"
#include "TerrainRules/BoundaryWindows.h"

#include <algorithm>
#include <deque>
#include <fstream>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace NewGenerator
{
RimEdge CurveArrangement::Edge(Id side) const
{
    const auto edge=supports_.at(side/2);
    return side%2 ? RimEdge{edge.Low(),edge.outward^2} : edge;
}

CurveArrangement::Id CurveArrangement::Add(RimEdge edge)
{
    auto& from=vertices_[edge.Start()].outgoing[edge.outward];
    if (from!=none) return from;
    from=sides_.size();
    vertices_[edge.End()].outgoing[edge.outward^2]=Twin(from);
    supports_.push_back(edge);
    sides_.resize(from+2);
    return from;
}

CurveArrangement::CurveArrangement(const MapDomain& domain,std::span<const Contour> curves,
    std::span<const FixedSeam> seams,const std::vector<bool>& perimeterPins,
    std::set<Point> landmarks) : landmarks_(std::move(landmarks))
{
    for (const auto& curve : curves) {
        kinds_.push_back(!curve.closed ? Kind::Open : IsDiscardableClosedLoop(curve) ? Kind::Optional : Kind::Ring);
        auto& path=paths_.emplace_back();
        path.reserve(curve.Edges().size());
        for (auto e : curve.Edges()) {
            const auto h=Add(e);
            auto& side=sides_[h];
            if (side.curve!=none) throw std::logic_error("duplicate directed guide edge at ("+
                std::to_string(e.high.x)+","+std::to_string(e.high.y)+") on curves "+
                std::to_string(side.curve)+" and "+std::to_string(paths_.size()-1));
            side.curve=paths_.size()-1;
            side.station=path.size();
            path.push_back(h);
        }
        if (!path.empty() && !curve.closed) {
            const auto family=ProfileFor(curve).family;
            vertices_.at(Edge(path.front()).Start()).ends.push_back({paths_.size()-1,true,family,curve.low});
            vertices_.at(Edge(path.back()).End()).ends.push_back({paths_.size()-1,false,family,curve.low});
        }
    }
    std::vector<Id> fixed;
    for (const auto& seam : seams) {
        const auto h=Add(seam.edge);
        sides_[h].fixed=sides_[Twin(h)].fixed=true;
        fixed.push_back(h);
    }
    for (const auto& border : MapRims(domain)) for (auto e : border.Edges()) {
        const auto h=Add(e);
        if (!perimeterPins.empty() && perimeterPins.at(domain.Index(e.high)))
            sides_[h].heldBorder=sides_[Twin(h)].heldBorder=true;
    }
    Close();
    IndexWitnesses(domain);
    for (Id i=0; i<curves.size(); ++i) {
        const auto& curve=curves[i];
        const auto& rule=ProfileFor(curve);
        const auto left=rule.SurfaceForSide(curve,BoundaryProfile::LeftLayer);
        const auto right=rule.SurfaceForSide(curve,BoundaryProfile::RightLayer);
        for (auto h : paths_[i]) {
            Describe(h,left);
            Describe(Twin(h),right);
        }
    }
    for (Id i=0; i<seams.size(); ++i) {
        const auto& seam=seams[i];
        Describe(fixed[i],{seam.leftLevel,seam.leftWater});
        Describe(Twin(fixed[i]),{seam.rightLevel,seam.rightWater});
    }
}

void CurveArrangement::Save(const std::filesystem::path& file) const
{
    std::ofstream out(file);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<"half\ttwin\tprevious\tnext\tface\tcycles\tlevel\twater\tdisputed\tcurve\tstation\tx\ty\tdirection\tperimeter\tfixed\n";
    for (Id h=0; h<sides_.size(); ++h) {
        const auto& s=Half(h);
        const auto& face=Region(s.face);
        const auto& a=face.surface;
        const auto e=Edge(h);
        const auto origin=e.Start();
        out<<h<<'\t'<<Twin(h)<<'\t'<<s.previous<<'\t'<<s.next<<'\t'<<s.face<<'\t'<<face.cycles.size()
            <<'\t'<<(a ? a->level : -1)<<'\t'<<(a ? a->waterOwner : -1)<<'\t'<<face.disputed
            <<'\t'<<(s.curve==none ? -1 : int(s.curve))<<'\t'<<(s.station==none ? -1 : int(s.station))
            <<'\t'<<origin.x<<'\t'<<origin.y<<'\t'<<e.outward<<'\t'<<OnPerimeter(origin)<<'\t'<<s.fixed<<'\n';
    }
}

void CurveArrangement::Label::Observe(BoundarySurfaceCell incoming)
{
    if (!surface) surface.emplace(incoming);
    else if (*surface!=incoming) disputed=true;
}

void CurveArrangement::Describe(Id side,BoundarySurfaceCell surface)
{
    auto& face=faces_[Half(side).face];
    face.Observe(surface);
    if (face.disputed && face.conflict==none) face.conflict=side;
}

SpaceConflict CurveArrangement::CheckSides() const
{
    for (Id i=1; i<faces_.size(); ++i)
        if (faces_[i].disputed) return {Edge(faces_[i].conflict).Start(),"inconsistent incident sides"};
    return {};
}

// A boundary walk may revisit a corner where two rings touch.
// Report the simple rings separately, keeping the directed half-edges.
void CurveArrangement::VisitRings(const Face& face,const std::function<void(std::span<const Id>,int)>& visit) const
{
    for (auto seed : face.cycles) {
        std::vector<Id> trail;
        std::map<Point,Id> open;
        auto h=seed;
        do {
            const auto edge=Edge(h);
            open.emplace(edge.Start(),trail.size());
            trail.push_back(h);
            if (const auto end=open.find(edge.End()); end!=open.end()) {
                const auto first=end->second;
                const auto ring=std::span(trail).subspan(first);
                std::vector<RimEdge> cycle;
                for (Id u : ring) {
                    cycle.push_back(Edge(u));
                    open.erase(cycle.back().Start());
                }
                if (const int area=TwiceDirectedArea(cycle)) visit(ring,area);
                trail.resize(first);
            }
            h=Half(h).next;
        } while (h!=seed);
    }
}

// A through bend grazing the frame is normally free. A second bend
// can cut off a distinct face containing its own inner cycle. Moving
// either contact off the frame would merge the two sets of siblings.
std::set<Point> CurveArrangement::FrameDivisions() const
{
    std::set<Point> result;
    std::map<Id,bool> holes;
    const auto hasHole=[&](Id face) {
        auto [it,fresh]=holes.emplace(face,false);
        if (fresh) VisitRings(Region(face),[&](std::span<const Id>,int area) {
            if (area>0) it->second=true;
        });
        return it->second;
    };
    for (Id i=0;i<paths_.size();++i) {
        const auto& path=Path(i);
        for (Id j=kinds_[i]==Kind::Open ? 1 : 0;j<path.size();++j) {
            const auto a=j ? path[j-1] : path.back(),b=path[j];
            const auto separates=[&](Id u,Id v) {
                const auto from=Half(u).face,to=Half(v).face;
                return from!=to && from && to && OnPerimeter(Edge(b).Start()) &&
                    hasHole(from) && hasHole(to);
            };
            if (separates(a,b) || separates(Twin(a),Twin(b))) result.insert(Edge(b).Start());
        }
    }
    return result;
}

SpaceConflict CurveArrangement::CheckEnclosures(const CurveArrangement& before,std::span<const Id> retired) const
{
    // The surrounding cycle and all its holes belong to the same face.
    // A hole can itself be assembled from several arms and fixed seams.
    // Use directed owners as its identity so a complete translation of
    // the drawing does not change this relation.
    if (paths_.size()!=before.paths_.size()) throw std::logic_error("inconsistent curve identities");
    using Owner=std::pair<Id,bool>;
    // An arm split between several faces (for example at a moving
    // junction) cannot identify any one of those faces on its own.
    const auto single=[](const CurveArrangement& graph,Id id,bool back) {
        Id face=none;
        for (Id h : graph.Path(id)) {
            const auto f=graph.Half(back ? Twin(h) : h).face;
            if (!f || (face!=none && face!=f)) return false;
            face=f;
        }
        return face!=none;
    };
    std::set<Owner> labels;
    for (Id i=0; i<paths_.size(); ++i) if (std::ranges::find(retired,i)==retired.end())
        for (bool back : {false,true}) if (single(before,i,back) && single(*this,i,back)) labels.emplace(i,back);
    const auto relations=[&](const CurveArrangement& graph) {
        // A contact moving to the perimeter may take a short outside
        // edge with it. Identify the containing face by its inner cycles
        // and a surviving directed side of the surrounding ring.
        std::map<std::set<Owner>,std::set<Owner>> parents;
        for (Id i=1; i<graph.faces_.size(); ++i) {
            const auto& face=graph.Region(i);
            std::set<Owner> inside,outside;
            graph.VisitRings(face,[&](std::span<const Id> ring,int area) {
                auto& owners=area>0 ? inside : outside;
                for (Id u : ring) for (bool back : {false,true}) {
                    const auto id=graph.Half(back ? Twin(u) : u).curve;
                    if (id!=none && labels.contains({id,back})) owners.emplace(id,back);
                }
            });
            if (!inside.empty()) parents.emplace(std::move(inside),std::move(outside));
        }
        return parents;
    };
    const auto actual=relations(*this),original=relations(before);
    for (const auto& [holes,surrounding] : original) {
        const auto sharesParent=[&](const auto& owners) {
            return (surrounding.empty() && owners.empty()) ||
                std::ranges::any_of(surrounding,[&](Owner side){return owners.contains(side);});
        };
        const auto it=actual.find(holes);
        if (it!=actual.end() && sharesParent(it->second)) continue;
        // The set of sibling holes can split in two. Point at a hole
        // that left the old parent, even if a surviving sibling has a
        // smaller index. Keep the stricter group test above.
        const auto moved=std::ranges::find_if(holes,[&](Owner hole) {
            return std::ranges::none_of(actual,[&](const auto& region) {
                return region.first.contains(hole) && sharesParent(region.second);
            });
        });
        const auto& path=before.Path((moved==holes.end() ? holes.begin() : moved)->first);
        return {before.Edge(path.front()).Start(),"inner cycle changed enclosing face"};
    }
    for (const auto& [holes,surrounding] : actual) if (!original.contains(holes))
        return {Edge(Path(holes.begin()->first).front()).Start(),"new inner cycle on enclosing face"};
    return {};
}

// A native projection may change every sample and slide an exposed end.
// The graph after confirmation has a stronger contract than a planning
// edit. Its fixed seams, port rotations and named sides have to survive.
SpaceConflict CurveArrangement::CheckPaving(const CurveArrangement& before) const
{
    if (paths_.size()!=before.paths_.size()) return {{},"paving changed curve count"};
    if (auto why=CheckSides()) return why;
    if (auto why=CheckEnclosures(before,{})) return why;

    std::vector<bool> removed(paths_.size());
    for (Id i=0; i<paths_.size(); ++i) {
        if (Path(i).empty() && before.Path(i).empty()) continue;
        if (before.Path(i).empty()) return {Edge(Path(i).front()).Start(),"paving introduced a curve"};
        const auto point=before.Edge(before.Path(i).front()).Start();
        if (Path(i).empty()) {
            if (before.kinds_[i]!=Kind::Optional) return {point,"paving lost a required curve"};
            removed[i]=true;
        } else if ((kinds_[i]==Kind::Open)!=(before.kinds_[i]==Kind::Open))
            return {point,"paving changed open ends"};
    }

    // Ordinary sides are named by guide and direction. A fixed seam
    // already has a permanent directed edge, even at a degree-two join.
    using Dart=std::tuple<Id,bool,RimEdge>;
    using Rotation=std::vector<Dart>;
    struct Drawing {
        std::map<Point,Rotation> joints;
        Rotation rim;
        std::map<Dart,Point> tips;
        std::map<Dart,Id> faces;
        std::vector<Id> region;
    };
    const auto rotate=[](Rotation& turns) {
        // Every port occurs exactly once, so its minimum fixes a cut.
        std::rotate(turns.begin(),std::ranges::min_element(turns),turns.end());
    };
    const auto describe=[&](const CurveArrangement& graph,Drawing& out) -> SpaceConflict {
        std::vector<Id> parent(graph.faces_.size());
        std::iota(parent.begin(),parent.end(),Id{});
        const auto root=[&](Id i) {
            while (parent[i]!=i) i=parent[i]=parent[parent[i]];
            return i;
        };
        const auto join=[&](Id a,Id b) {
            a=root(graph.Half(a).face);
            b=root(graph.Half(b).face);
            parent[std::max(a,b)]=std::min(a,b);
        };
        std::map<Point,std::map<int,Dart>> stars;
        const auto bind=[&](Dart tag,Id h,bool endpoint) {
            const auto e=graph.Edge(h);
            if (endpoint) stars[e.Start()].emplace(e.outward,tag);
            out.tips.emplace(tag,e.Start());
            out.faces.emplace(tag,graph.Half(h).face);
        };
        for (Id i=0; i<paths_.size(); ++i) {
            const auto& path=graph.Path(i);
            if (path.empty()) continue;
            if (removed[i]) {
                for (auto h : path) join(h,Twin(h));
                continue;
            }
            const bool open=graph.kinds_[i]==Kind::Open;
            bind({i,false,{}},path.front(),open);
            bind({i,true,{}},Twin(path.back()),open);
            // A corner kiss between two through bends is not a declared
            // junction. Separate their two strands in a small disk at
            // the vertex. Never smooth alternating arms or a fixed port.
            for (Id j=open ? 1 : 0; j<path.size(); ++j) {
                const auto a=j ? path[j-1] : path.back(),b=path[j];
                const bool left=graph.Half(a).next==b,right=graph.Half(Twin(b)).next==Twin(a);
                if (left && right) continue;
                const auto at=graph.Edge(a).End();
                const auto& v=graph.vertices_.at(at);
                if ((!left && !right) || !v.ends.empty() ||
                    std::ranges::any_of(v.outgoing,[&](Id h){return h==none || graph.Half(h).fixed;}))
                    return {at,"ordinary arc crosses or contains an undeclared joint"};
                join(a,b);
                join(Twin(a),Twin(b));
            }
        }
        for (Id h=0; h<graph.sides_.size(); ++h)
            if (graph.Half(h).fixed) bind({none,false,graph.Edge(h)},h,true);
        for (Id i=0; i<parent.size(); ++i) out.region.push_back(root(i));
        // Follow the true exterior. Two ends may occupy one border
        // corner before a slide. The inward fan fixes their order.
        for (auto first : graph.Region(0).cycles) {
            auto h=first;
            do {
                const auto& side=graph.Half(h);
                const auto it=stars.find(graph.Edge(h).Start());
                if (it!=stars.end()) {
                    const auto d=graph.Edge(Twin(side.previous)).outward;
                    for (int i=0; i<4; ++i)
                        if (const auto tip=it->second.find((d+4-i)%4); tip!=it->second.end())
                            out.rim.push_back(tip->second);
                    stars.erase(it);
                }
                h=side.next;
            } while (h!=first);
        }
        rotate(out.rim);
        for (const auto& [p,fan] : stars) {
            auto& turns=out.joints[p];
            for (const auto& [d,tag] : fan) turns.push_back(tag);
            rotate(turns);
        }
        return {};
    };
    Drawing old,next;
    if (auto why=describe(before,old)) return why;
    if (auto why=describe(*this,next)) return why;
    for (const auto& [p,ports] : old.joints) {
        const auto it=next.joints.find(p);
        if (it==next.joints.end() || ports!=it->second) return {p,"paving changed fixed port rotation"};
    }
    for (const auto& [p,ports] : next.joints)
        if (!old.joints.contains(p)) return {p,"paving introduced a junction"};
    if (old.rim!=next.rim) {
        const auto [a,b]=std::ranges::mismatch(old.rim,next.rim);
        return {a==old.rim.end() ? next.tips.at(*b) : old.tips.at(*a),"paving changed perimeter port order"};
    }

    // Face numbers have no meaning across revisions. Enforce a bijection
    // on the sides of surviving arcs, including all boundary components.
    std::map<Id,Id> forward,reverse;
    for (const auto& [tag,f] : old.faces) {
        const auto it=next.faces.find(tag);
        if (it==next.faces.end()) return {old.tips.at(tag),"paving lost a directed seam"};
        const auto g=it->second;
        const auto a=old.region[f],b=next.region[g];
        if (forward.emplace(a,b).first->second!=b || reverse.emplace(b,a).first->second!=a)
            return {old.tips.at(tag),"paving split or merged incident regions"};
        if (before.Region(f).surface!=Region(g).surface)
            return {old.tips.at(tag),"paving changed a region label"};
    }
    for (const auto& [tag,f] : next.faces)
        if (!old.faces.contains(tag)) return {next.tips.at(tag),"paving introduced a directed seam"};
    // Recompute the incident face of each confirmed landmark on the
    // complete drawing. Identical surface labels on separate bodies do
    // not make their sources interchangeable.
    for (const auto p : before.Landmarks()) {
        const auto a=old.region[before.Containing(p)], b=next.region[Containing(p)];
        if (forward.emplace(a,b).first->second!=b || reverse.emplace(b,a).first->second!=a)
            return {p,"paving changed the region of a named landmark"};
    }
    return {};
}

std::vector<CurveArrangement::Id> CurveArrangement::JoinedLoops(const CurveArrangement& previous,
    const FixtureLayout& layout,std::span<const Contour> guides,std::span<const RimEdge> retained) const
{
    std::vector<Id> joined;
    if (!CheckSides()) return joined;
    const std::set<RimEdge> pins(retained.begin(),retained.end());
    std::map<std::pair<Id,Id>,Label> transfers;
    std::vector<Id> loops;
    for (Id id=0; id<guides.size(); ++id) {
        const auto& curve=guides[id];
        if (std::ranges::equal(Path(id),previous.Path(id),{},[&](Id h){return Edge(h);},
            [&](Id h){return previous.Edge(h);})) {
            if (curve.closed && !Path(id).empty() && layout.Lines().at({CurveId::Boundary,id}).links.empty())
                loops.push_back(id);
            continue;
        }
        // A retreating arc exposes its opposite side. Trace that
        // transfer by the unchanged curve identity, even when an open
        // side reaches the map perimeter and has no containing ring.
        for (int side : {0,1}) {
            std::set<Id> offered;
            for (auto h : Path(id)) {
                const auto to=Half(side ? Twin(h) : h).face;
                if (to && Region(to).disputed) offered.insert(to);
            }
            if (offered.empty()) continue;
            const auto label=ProfileFor(curve).SurfaceForSide(curve,side);
            for (auto h : previous.Path(id)) {
                const auto from=previous.Half(side ? h : Twin(h)).face;
                for (auto to : offered) transfers[{from,to}].Observe(label);
            }
        }
    }
    for (auto id : loops) {
        const auto& path=Path(id);
        const bool clockwise=TwiceDirectedArea(guides[id].Edges())>0;
        const auto outside=[&](Id h) {return clockwise ? h : Twin(h);};
        const auto from=previous.Half(outside(previous.Path(id).front())).face;
        const auto h=outside(path.front());
        const auto offered=transfers.find({from,Half(h).face});
        const auto& inner=Region(Half(Twin(h)).face);
        if (offered==transfers.end() || offered->second.disputed || !inner.surface || inner.disputed ||
            previous.Region(from).disputed) continue;
        if (offered->second.surface!=inner.surface) {
            // Moving the parent past a free tip can remove its last
            // supporting face. Only a disposable, empty loop can move
            // out with it, never an occupied island or another cycle.
            const auto& loop=guides[id];
            if (inner.cycles.size()!=1 || !IsDiscardableClosedLoop(loop)) continue;
            const auto sweep=SweptArcSides(loop.Edges(),{});
            if (std::ranges::any_of(sweep,[&](const auto& cell) {
                return layout.All().InUse(cell.first) || layout.Strips().contains(cell.first);
            })) continue;
        }
        // A retained crossing, a fixed wall or another terminal
        // gives the loop its own identity. Merely touching
        // a displaced neighbour at a corner creates no attachment.
        if (std::ranges::all_of(path,[&](Id u) {
            return !Half(u).fixed && !pins.contains(Edge(u)) &&
                Ends(Edge(u).Start()).empty() && previous.Ends(Edge(u).Start()).empty();
        })) joined.push_back(id);
    }
    return joined;
}

std::span<const CurveArrangement::Arm> CurveArrangement::Ends(Point vertex) const
{
    const auto it=vertices_.find(vertex);
    if (it==vertices_.end()) return {};
    return it->second.ends;
}

// Two uncut arcs can return to the same unbound vertex. Their
// chords coincide even when they run around different sides of a
// large face. A fixed contact between the ends breaks this coupling.
std::optional<Point> CurveArrangement::UnboundReturn(Point vertex,const FixtureLayout& layout,
    const std::set<RimEdge>& pins) const
{
    std::map<Point,Id> peers;
    for (const auto& arm:Ends(vertex)) {
        const auto& path=Path(arm.curve);
        if (path.empty() || !layout.Lines().at({CurveId::Boundary,arm.curve}).links.empty()) continue;
        const auto peer=arm.first ? Edge(path.back()).End() : Edge(path.front()).Start();
        if (peer==vertex || Ends(peer).size()<2) continue;
        if (!pins.empty() && std::ranges::any_of(path,[&](Id i){return pins.contains(Edge(i));})) continue;
        const auto [it,added]=peers.emplace(peer,arm.curve);
        if (!added && it->second!=arm.curve) return peer;
    }
    return {};
}

// Measure to the first actual contact on each arm. A translated
// passage owns its two new sockets, not its old survey station.
int CurveArrangement::ContactDistance(Point vertex,const FixtureLayout& layout,const std::set<RimEdge>& pins) const
{
    int distance=std::numeric_limits<int>::max();
    for (const auto& arm : Ends(vertex)) {
        const auto& path=Path(arm.curve);
        const auto& line=layout.Lines().at({CurveId::Boundary,arm.curve});
        for (Id i=0; i<path.size(); ++i) {
            const int k=int(arm.first ? i : path.size()-1-i);
            const auto edge=Edge(path[k]);
            const auto at=std::ranges::find_if(line.links,[&](const auto& link) {
                const auto& arc=link.arc;
                if (arc.Through()) return k>=arc.cut.first && k<=arc.cut.last;
                return i+1==path.size() && arc.Uses(arm.first ? 0 : 1);
            });
            if (at==line.links.end() && !pins.contains(edge)) continue;
            const auto tip=at!=line.links.end() ? Across(at->arc.ports[arm.first ? 0 : 1]).cell :
                (arm.first ? edge.Start() : edge.End());
            const auto delta=tip-vertex;
            distance=std::min(distance,std::abs(delta.x)+std::abs(delta.y));
            break;
        }
    }
    return distance;
}

void CurveArrangement::IndexWitnesses(const MapDomain& domain)
{
    witnesses_.resize(paths_.size());
    struct Witness {
        Point point;
        std::set<Id> owners;
    };
    // A mounted footprint can lie well inside a face. A shortcut
    // around it changes its supporting region without crossing a frame
    // or touching any edge of the original arm. Preserve that incidence
    // for the whole edit, including the terminal projection.
    for (const auto& mount : domain.fixtures.All().mounted)
        for (const auto& frame : mount.frames)
            landmarks_.insert(mount.origin+frame.offset);
    // A continuous ground strip may be wholly inside a returning
    // arm. Taking a shortcut past both ends never touches a frame
    // and would put the whole road on the opposite bank. Keep one
    // supporting landmark per connected part of each incident face.
    std::map<Point,Id> strips;
    for (auto [p,z]:domain.fixtures.Strips().Cells())
        if (const auto face=Containing(p)) strips.emplace(p,face);
    while (!strips.empty()) {
        const auto [first,face]=*strips.begin();
        strips.erase(first);
        std::vector<Point> part{first};
        for (std::size_t k=0;k<part.size();++k) for (auto d:Direction) {
            const auto it=strips.find(part[k]+d);
            if (it==strips.end() || it->second!=face) continue;
            part.push_back(it->first);
            strips.erase(it);
        }
        if (part.size()>=2*CliffPortApproach) landmarks_.insert(part[part.size()/2]);
    }
    std::map<Id,std::vector<Witness>> byFace;
    for (auto p : landmarks_) if (auto face=Containing(p)) byFace[face].push_back({p,{}});

    // Parallel arms with the same two moving vertices also encode which
    // face is outside. Cyclic order at the vertices alone cannot distinguish
    // the outer arc from a shortcut through the bounded face. Use one
    // geometric representative of each such face for this edit only.
    std::map<std::pair<Point,Point>,std::vector<Id>> bundles;
    std::vector<Id> perimeter(faces_.size());
    for (const auto& side:sides_) ++perimeter.at(side.face);
    std::set<Id> lenses;
    std::map<std::pair<Id,Id>,unsigned> contacts;
    for (Id i=0;i<paths_.size();++i) if (kinds_[i]==Kind::Open && !Path(i).empty()) {
        const auto a=Edge(Path(i).front()).Start(),b=Edge(Path(i).back()).End();
        // Two degree-two cuts only subdivide one ring. Treating the
        // interior as a junction witness would pin the ring to itself.
        if (a==b || Ends(a).size()<2 || Ends(b).size()<2 ||
            (Ends(a).size()==2 && Ends(b).size()==2)) continue;
        bundles[std::minmax(a,b)].push_back(i);
        // The short side of a return can itself be split by one or
        // more junctions. Its endpoints then differ from those of the
        // outer arm. A single arm longer than the rest of a bounded
        // face still needs the same orientation witness: projecting a
        // terminal to the far bend could otherwise erase the whole lobe.
        std::map<Id,Id> lengths;
        for (auto h:Path(i)) {
            const auto left=Half(h).face,right=Half(Twin(h)).face;
            if (left!=right) { ++lengths[left]; ++lengths[right]; }
        }
        for (const auto& [face,length]:lengths)
            if (face && 2*length>perimeter[face]) lenses.insert(face);
        // Another junction can split either side of a return. The two
        // arms no longer have the same endpoints, but can still bound
        // the very same pair of faces. A shortcut around the opposite
        // side inverts the entire island without crossing another arm.
        if (Ends(a).size()>2 && Ends(b).size()>2) {
            const auto h=Path(i).front();
            const auto left=Half(h).face,right=Half(Twin(h)).face;
            if (left && right && left!=right) ++contacts[std::minmax(left,right)];
        }
    }
    for (const auto& [ends,arms] : bundles) if (arms.size()>1) {
        std::map<Id,std::size_t> common;
        for (auto i : arms) {
            const auto h=Path(i).front();
            const auto left=Half(h).face,right=Half(Twin(h)).face;
            if (left!=right) { ++common[left]; ++common[right]; }
        }
        for (const auto& [face,count] : common) if (face && count>=2) lenses.insert(face);
    }
    for (const auto& [pair,count] : contacts) if (count>1) {
        lenses.insert(pair.first);
        lenses.insert(pair.second);
    }
    if (!lenses.empty()) {
        std::map<Id,std::vector<RegionSpan>> rows;
        for (const auto& [s,face] : sections_) if (lenses.contains(face)) {
            if (domain.Bounds().PerimeterCell({s.first,s.y}) || domain.Bounds().PerimeterCell({s.past-1,s.y}))
                lenses.erase(face);
            else rows[face].push_back(s);
        }
        for (auto id : lenses) {
            const auto& spans=rows[id];
            if (spans.empty()) continue;
            // Use a point in the face, even when the centroid falls in a
            // hole. This is an orientation test, not a reserved waypoint.
            const auto center=std::midpoint(spans.front().y,spans.back().y);
            const auto best=std::ranges::max_element(spans,{},[&](RegionSpan s) {
                const int y=std::min(s.y-spans.front().y,spans.back().y-s.y);
                return std::pair{std::min(s.past-s.first,2*y+1),-std::abs(s.y-center)};
            });
            // A long scan line can run along the lip of a return.
            // Place the witness in a square actually contained by the
            // face. A hole or a break between rows ends the square.
            // Only the preceding row is needed, even on a large face.
            const Point target{std::midpoint(best->first,best->past-1),best->y};
            Point witness=target;
            int radius=0,distance=0;
            const int left=std::ranges::min(spans,{},&RegionSpan::first).first;
            const int past=std::ranges::max(spans,{},&RegionSpan::past).past;
            std::vector<int> above(past-left+1),row(above.size());
            int y=spans.front().y;
            for (auto s : spans) {
                if (y!=s.y) {
                    above.swap(row);
                    if (s.y!=y+1) std::ranges::fill(above,0);
                    std::ranges::fill(row,0);
                    y=s.y;
                }
                for (int x=s.first;x<s.past;++x) {
                    const int i=x-left+1;
                    row[i]=1+std::min({row[i-1],above[i-1],above[i]});
                    const int r=(row[i]-1)/2;
                    if (r<radius) continue;
                    const Point p{x-r,y-r};
                    const int d=std::abs(p.x-target.x)+std::abs(p.y-target.y);
                    if (r>radius || d<distance) {
                        radius=r;
                        distance=d;
                        witness=p;
                    }
                }
            }
            byFace[id].push_back({witness,{}});
        }
    }

    // A hole can be a single ring or a chain of ordinary arms joined
    // by fixed seams. Use the same directed boundary walks as the
    // enclosure check, and never constrain a contributor by its own hole.
    // A hole touching its shell at a corner is part of the same
    // boundary walk. Look for two sectors of one face at a vertex
    // before skipping a face with only one walk.
    std::vector<bool> repeated(faces_.size());
    for (const auto& [point,vertex] : vertices_) {
        const auto& star=vertex.outgoing;
        for (std::size_t i=0;i<star.size();++i) if (star[i]!=none)
            for (std::size_t j=0;j<i;++j) if (star[j]!=none && Half(star[i]).face==Half(star[j]).face)
                repeated[Half(star[i]).face]=true;
    }
    for (Id face=1;face<faces_.size();++face) {
        const auto& region=Region(face);
        if (region.cycles.size()<2 && !repeated[face]) continue;
        VisitRings(region,[&](std::span<const Id> ring,int area) {
            if (area<=0) return;
            std::vector<RimEdge> edges;
            std::set<Id> owners;
            bool required=false;
            for (auto h : ring) {
                edges.push_back(Edge(h));
                for (auto side : {h,Twin(h)}) {
                    const auto& use=Half(side);
                    if (use.curve!=none) owners.insert(use.curve);
                    required|=use.fixed || (use.curve!=none && kinds_[use.curve]!=Kind::Optional);
                }
            }
            if (!required) return;
            // Find the cell nearest the centroid without materializing
            // the interior. The centroid itself can be outside a bend.
            std::vector<Contour> boundary;
            boundary.emplace_back(0,true,std::move(edges));
            const auto spans=MapInterior(domain,boundary);
            if (spans.empty()) return;
            long long count=0,x=0,y=0;
            for (auto span : spans) {
                const long long n=span.past-span.first;
                count+=n;
                x+=n*(span.first+span.past-1)/2;
                y+=n*span.y;
            }
            const int nearest=int((x+(count-1)/2)/count);
            std::pair<long long,Point> best{std::numeric_limits<long long>::max(),{}};
            for (auto span : spans) {
                const Point p{std::clamp(nearest,span.first,span.past-1),span.y};
                best=std::min(best,std::pair{std::abs(p.x*count-x)+std::abs(p.y*count-y),p});
            }
            byFace[face].push_back({best.second,std::move(owners)});
        });
    }
    if (byFace.empty()) return;
    for (Id i=0;i<paths_.size();++i) {
        std::set<Id> incident;
        for (auto h : Path(i)) for (auto side : {h,Twin(h)}) {
            const auto face=Half(side).face;
            if (byFace.contains(face)) incident.insert(face);
        }
        for (auto face : incident) for (const auto& w : byFace.at(face))
            if (!w.owners.contains(i)) witnesses_[i].push_back(w.point);
    }
}

bool CurveArrangement::OnPerimeter(Point vertex) const
{
    const auto it=vertices_.find(vertex);
    return it!=vertices_.end() && std::ranges::any_of(it->second.outgoing,[&](Id h) {
        return h!=none && !Half(h).face;
    });
}

std::map<Point,RimEdge> CurveArrangement::BorderMoves(Point origin,Id curve,Id first,Id past,
    const std::set<Point>& movingEnds,const std::set<Id>& freeLoops) const
{
    std::map<Point,RimEdge> moves;
    const auto found=vertices_.find(origin);
    if (found==vertices_.end()) return moves;
    // When every mouth on this rim is mobile both directions can
    // reach the same vertex. Store the nearest oriented predecessor,
    // or a one-edge slide would transfer the rest of the map border.
    std::deque<Id> pending;
    for (auto h : found->second.outgoing)
        if (h!=none && (!Half(h).face)!=(!Half(Twin(h)).face)) pending.push_back(h);
    while (!pending.empty()) {
        const auto h=pending.front();
        pending.pop_front();
        if (Half(h).fixed || Half(h).heldBorder) continue;
        const auto e=Edge(h);
        const auto p=e.End();
        const auto& rays=vertices_.at(p).outgoing;
        // An ordinary bend of the end being replaced may itself
        // touch the map. Only a surviving incidence stops the slide.
        const auto held=[&](Id t) {
            if (t==none) return false;
            if (Half(t).fixed) return true;
            if (!Half(t).face || !Half(Twin(t)).face) return false;
            const auto& arc=Half(Half(t).curve==none ? Twin(t) : t);
            // An unbound loop can move with this exchange. Its old
            // contact with the perimeter is not a fixed terminal.
            if (freeLoops.contains(arc.curve)) return false;
            if (movingEnds.contains(p) && std::ranges::any_of(Ends(p),[&](auto end){
                return end.curve==arc.curve && arc.station==(end.first ? 0 : Path(arc.curve).size()-1);
            })) return false;
            return arc.curve!=curve || arc.station<first || arc.station>=past;
        };
        // The two ends of one arm must not pass each other, even
        // when both may slide. That would invert the hidden closure.
        if (p==origin || std::ranges::any_of(Ends(p),[&](auto end) {
                return end.curve==curve || !movingEnds.contains(p);
            }) || std::ranges::any_of(rays,held) || !moves.emplace(p,e).second) continue;
        pending.push_back(!Half(h).face ? Half(h).next : Twin(Half(Twin(h)).previous));
    }
    return moves;
}

const CurveArrangement::Arm* CurveArrangement::Incident(Point vertex,BoundaryFamily family,int datum,bool first) const
{
    const Arm* hit=nullptr;
    for (const auto& arm : Ends(vertex)) {
        if (arm.family!=family || arm.datum!=datum || arm.first!=first) continue;
        if (hit) throw std::logic_error("ambiguous original boundary end");
        hit=&arm;
    }
    return hit;
}

CurveArrangement::Id CurveArrangement::Containing(Point p) const
{
    const auto it=std::ranges::lower_bound(sections_,std::pair{p.y,p.x+1},{},[](const auto& section) {
        return std::pair{section.span.y,section.span.past};
    });
    return it!=sections_.end() && it->span.y==p.y && it->span.first<=p.x ? it->face : 0;
}

CurveArrangement CurveArrangement::Barriers(const MapDomain& domain,const std::set<Point>& vertices)
{
    // Only face membership is needed for a mobile contact. Sweep the
    // dual cuts into intervals directly, without materializing twins,
    // incident sockets and closed cycles for every projected fixture.
    CurveArrangement dual;
    struct Scan { std::vector<int> split,blockedAbove; };
    std::map<int,Scan> rows;
    const auto block=[&](RimEdge edge) {
        const auto a=edge.Start(),b=edge.End();
        if (a.y==b.y) rows[a.y].split.push_back(std::max(a.x,b.x));
        else rows[std::max(a.y,b.y)].blockedAbove.push_back(a.x);
    };
    const auto add=[&](Point p) {
        for (int d=0; d<4; ++d) block({p,d});
    };
    domain.fixtures.Obstacles().VisitBlocked(add);
    for (auto [p,level] : domain.fixtures.Strips().Cells()) add(p);
    // A guide can end at the map rim, but cannot cross the exterior
    // to reach the other side of a full-width obstacle.
    for (const auto& rim : MapRims(domain)) for (auto e : rim.Edges())
        add(domain.Contains(e.high) ? e.Low() : e.high);
    // Adjacent cells of one uninterrupted frame share their tier.
    // Only its internal steps form the barrier, never the exposed rim.
    for (const auto& [id,object] : domain.fixtures.Items()) {
        const auto span=[&](Point p) {
            for (int d=0; d<2; ++d) {
                const RimEdge edge{p,d};
                if (object.HoldsTier(edge.Low())) block(edge);
            }
        };
        for (auto p : object.overlays) span(p);
        for (auto [p,z] : object.overhead.Cells()) span(p);
    }
    // A connected arm occupies grid vertices. Its projected passage
    // can already separate the remaining ends of a mobile junction.
    for (auto v : vertices) for (int d=0; d<4; ++d) {
        RimEdge step{{},d};
        step.high=v-step.Start();
        block(step);
    }
    std::vector<Id> parent{0};
    const auto root=[&](Id i) {
        while (parent[i]!=i) i=parent[i]=parent[parent[i]];
        return i;
    };
    const auto join=[&](Id a,Id b) {
        a=root(a);
        b=root(b);
        parent[std::max(a,b)]=std::min(a,b);
    };
    auto& sections=dual.sections_;
    Id previous=0;
    const auto sweep=[&](int y,Scan& row) {
        std::ranges::sort(row.split);
        std::ranges::sort(row.blockedAbove);
        const auto first=sections.size();
        int x=std::numeric_limits<int>::min();
        for (int past : row.split) {
            if (past==x) continue;
            const Id id=x==std::numeric_limits<int>::min() ? 0 : parent.size();
            if (id) parent.push_back(id);
            sections.push_back({{y,x,past},id});
            x=past;
        }
        sections.push_back({{y,x,std::numeric_limits<int>::max()},0});
        // Consecutive intervals share a face if any step between
        // them is unobstructed. Multiple claims may block one step.
        std::size_t k=0;
        for (Id a=previous,b=first; a<first && b<sections.size();) {
            const auto& upper=sections[a];
            const auto& lower=sections[b];
            int at=std::max(upper.span.first,lower.span.first);
            const auto past=std::min(upper.span.past,lower.span.past);
            while (k<row.blockedAbove.size() && row.blockedAbove[k]<past) {
                if (row.blockedAbove[k]==at) ++at;
                ++k;
            }
            if (at<past) join(upper.face,lower.face);
            if (upper.span.past==past) ++a;
            if (lower.span.past==past) ++b;
        }
        previous=first;
    };
    if (!rows.empty()) {
        Scan exterior;
        sweep(rows.begin()->first-1,exterior);
        for (auto& [y,row] : rows) {
            if (sections.back().span.y<y-1) sweep(y-1,exterior);
            sweep(y,row);
        }
        sweep(rows.rbegin()->first+1,exterior);
    }
    for (auto& section : sections) section.face=root(section.face);
    return dual;
}

bool CurveArrangement::Connected(Point first,Point last,std::span<const Point> release,
    const std::function<bool(RimEdge)>& supports) const
{
    const auto u=Containing(first),v=Containing(last);
    if (u==v) return true;
    // Merge only across steps actually released for this arc. The
    // embedding remains immutable for every other pair of terminals.
    std::map<Id,Id> parent;
    const auto root=[&](Id h) {
        while (parent.contains(h)) h=parent.at(h);
        return h;
    };
    for (auto p : release) for (int d=0; d<4; ++d) {
        const RimEdge step{p,d};
        const auto a=root(Containing(step.Start())),b=root(Containing(step.End()));
        if (a==b) continue;
        if (!supports(step) && !supports({step.Low(),d^2})) continue;
        parent[std::max(a,b)]=std::min(a,b);
        if (root(u)==root(v)) return true;
    }
    return false;
}

void CurveArrangement::Close()
{
    // Rotate around the common vertex. With Y pointing down the first
    // left turn is one less than the incoming normal. A free end turns
    // onto its twin and has the same face on both sides.
    const Id exterior=sides_.size();
    std::vector<Id> parent(exterior+1);
    std::iota(parent.begin(),parent.end(),Id{});
    const auto root=[&](Id i) {
        while (i!=parent[i]) i=parent[i]=parent[parent[i]];
        return i;
    };
    const auto join=[&](Id a,Id b) {
        a=root(a);
        b=root(b);
        parent[std::max(a,b)]=std::min(a,b);
    };
    for (Id h=0; h<exterior; ++h) {
        const auto e=Edge(h);
        const auto& star=vertices_.at(e.End()).outgoing;
        for (int i=0; i<4; ++i) {
            const auto next=star[(e.outward+3+i)%4];
            if (next==none) continue;
            sides_[h].next=next;
            if (sides_[next].previous!=none) throw std::logic_error("ambiguous boundary rotation");
            sides_[next].previous=h;
            join(h,next);
            break;
        }
    }

    // Join disjoint cycles looking into the same face. Consecutive
    // intersections on a sweep line expose two sides of one open strip.
    // Sweep both axes so a detached, straight open arc is also attached.
    std::array<std::map<int,std::vector<std::pair<int,Id>>>,2> cuts;
    for (Id h=0; h<exterior; h+=2) {
        const auto e=Edge(h);
        const auto positive=e.outward==1 || e.outward==2 ? h : Twin(h);
        if (e.outward%2) cuts[0][e.high.y].emplace_back(e.Start().x,positive);
        else cuts[1][e.high.x].emplace_back(e.Start().y,positive);
    }
    for (int axis : {0,1}) for (auto& [line,ordered] : cuts[axis]) {
        std::ranges::sort(ordered);
        Id previous=exterior;
        int first=0;
        for (auto [position,side] : ordered) {
            join(previous,Twin(side));
            if (!axis && previous!=exterior) sections_.push_back({{line,first,position},previous});
            first=position;
            previous=side;
        }
        join(previous,exterior);
    }
    std::vector<Id> names(parent.size(),none);
    names[root(exterior)]=0;
    faces_.emplace_back();
    for (Id h=0; h<exterior; ++h) if (sides_[h].face==none) {
        auto& id=names[root(h)];
        if (id==none) {
            id=faces_.size();
            faces_.emplace_back();
        }
        faces_[id].cycles.push_back(h);
        auto current=h;
        do {
            auto& side=sides_.at(current);
            if (side.face!=none || root(current)!=root(h)) throw std::logic_error("open boundary cycle");
            side.face=id;
            current=side.next;
        } while (current!=h);
    }
    for (auto& s : sections_) s.face=sides_[s.face].face;
}

std::vector<CurveArrangement::Bend> CurveArrangement::SeparateTouches(
    const std::function<bool(const Bend&)>& allows) const
{
    std::vector<Bend> edits;
    std::set<Point> changed;
    for (const auto& [point,vertex] : vertices_) {
        if (std::ranges::find(vertex.outgoing,none)!=vertex.outgoing.end()) continue;
        // Two through bends can meet at a single vertex without an
        // endpoint. Resolve the touch before taking the face baseline.
        // Never splice different owners or split a self-touch here.
        const bool interior=vertex.ends.empty();
        const auto owner=[&](Id h) { return Half(h).curve!=none ? Half(h).curve : Half(Twin(h)).curve; };
        auto rays=vertex.outgoing;
        if (interior) {
            if (std::ranges::any_of(rays,[&](Id h) {
                const bool forward=Half(h).curve!=none,backward=Half(Twin(h)).curve!=none;
                return Half(h).fixed || forward==backward;
            })) continue;
            // Keep an independent inner ring intact when the surrounding
            // open arc can yield the same corner.
            std::ranges::stable_partition(rays,[&](Id h) {
                const auto& path=Path(owner(h));
                return Edge(path.front()).Start()!=Edge(path.back()).End();
            });
        }
        for (auto ray : rays) {
            auto a=Twin(ray),b=Half(a).next;
            const auto& middle=Region(Half(a).face);
            if (!middle.surface || middle.disputed) continue;
            const auto& one=Region(Half(ray).face);
            const auto& two=Region(Half(Twin(b)).face);
            if (!one.surface || one.disputed || two.disputed || one.surface!=two.surface) continue;
            if (Half(a).curve==none) {
                std::swap(a,b);
                a=Twin(a);
                b=Twin(b);
            }
            if (Half(a).curve==none || Half(b).curve==none || Half(a).fixed || Half(b).fixed) continue;
            if (interior) {
                const auto other=vertex.outgoing[Edge(ray).outward^2];
                if (Half(a).curve!=Half(b).curve || Half(a).curve==owner(other)) continue;
            }
            const auto u=Edge(a),v=Edge(b);
            const auto d=u.End()-u.Start(),e=v.End()-v.Start();
            const Point corner=u.Start()+e;
            if (vertices_.contains(corner) || changed.contains(corner) || changed.contains(point) ||
                changed.contains(u.Start()) || changed.contains(v.End())) continue;
            Bend bend{{a,b},{RimEdge{v.high-d,v.outward},RimEdge{u.high+e,u.outward}}};
            if (!allows(bend)) continue;
            edits.push_back(bend);
            changed.insert(point);
            changed.insert(corner);
            break;
        }
    }
    return edits;
}

FootprintAvoidance CurveArrangement::JoinContacts(const MapDomain& domain,
    const std::function<bool(Point,Point,Id)>& conflict,const std::function<bool(RimEdge)>& pinned,
    const std::function<bool(Point,int)>& blocked,
    const std::function<bool(Point,Point)>& displaced) const
{
    FootprintAvoidance edit;
    std::set<Point> changed;
    const auto original=[&](Id h) { return Half(h).curve==none ? Twin(h) : h; };
    const auto movable=[&](Id h) {
        const auto k=original(h);
        return !Half(h).fixed && Half(k).curve!=none && !pinned(Edge(k))
            && !changed.contains(Edge(h).Start()) && !changed.contains(Edge(h).End());
    };
    const auto trivalent=[&](Point p) {
        const auto& vertex=vertices_.at(p);
        return vertex.ends.size()==3 && std::ranges::count(vertex.outgoing,none)==1;
    };
    const auto replace=[&](Id like,RimEdge e) {
        const auto t=original(like);
        if (t!=like) e={e.Low(),e.outward^2};
        edit.seams[Half(t).curve].after.push_back(e);
    };
    const auto release=[&](Id t) {
        const auto r=original(t);
        edit.seams[Half(r).curve].before.push_back(Edge(r));
    };
    std::vector<Id> candidates;
    for (Id i=0; i<paths_.size(); ++i) {
        const auto& path=paths_[i];
        if (path.empty()) continue;
        const auto p=Edge(path.front()).Start(),q=Edge(path.back()).End();
        const auto open=[&](Point v){return OnPerimeter(v) && Ends(v).size()==1;};
        if (p!=q && ((trivalent(p) && (trivalent(q) || open(q))) || (open(p) && trivalent(q)))
            && conflict(p,q,i)) candidates.push_back(i);
    }
    std::ranges::stable_sort(candidates,{},[&](Id i){return paths_[i].size();});
    for (auto i : candidates) {
        auto path=paths_[i];
        if (!std::ranges::all_of(path,movable)) continue;
        // Along u, path, v the same face B is on the left. Traverse
        // the two incident cycles to identify a common third face C.
        // The stationary boundary changes neighbours from B/A to C/A.
        for (int reversed : {0,1}) {
            if (reversed) {
                std::ranges::reverse(path);
                for (auto& h : path) h=Twin(h);
            }
            const Id h=path.front(),k=path.back();
            const Id u=Half(h).previous,v=Half(k).next;
            const Id a=Twin(Half(Twin(h)).next),b=Twin(Half(Twin(k)).previous);
            const Id left=Half(h).face,right=Half(Twin(h)).face,third=Half(Twin(u)).face;
            const Id peer=Half(Twin(v)).face;
            const auto target=third ? third : peer;
            if (!left || !right || !target || left==right || third==left || third==right ||
                peer==left || peer==right || Half(a).face!=third || Half(b).face!=peer ||
                Region(left).disputed || Region(right).disputed || Region(target).disputed ||
                !Region(target).surface) continue;
            // On an exposed rim the third face is the exterior. The two
            // other arms end on the perimeter and need no physical vertex.
            const bool clipped=!third || !peer;
            const auto sideFree=[&](Id t) {
                if (Half(original(t)).curve!=none) return movable(t);
                return clipped && !Half(t).fixed && !Half(Twin(t)).face && !pinned(Edge(t)) &&
                    !changed.contains(Edge(t).Start()) && !changed.contains(Edge(t).End());
            };
            if (!sideFree(u) || !sideFree(v)) continue;
            if (!clipped && (Region(peer).disputed || Region(third).surface!=Region(peer).surface ||
                Half(original(a)).curve==none || Half(original(b)).curve==none ||
                (original(a)==a)!=(original(b)==b) || (original(u)==u)!=(original(v)==v))) continue;
            const Id along=third ? a : b,across=third ? u : v;
            if (Half(original(along)).curve==none || Half(original(across)).curve==none) continue;
            if (std::ranges::any_of(path,[&](auto t){
                return Half(t).face!=left || Half(Twin(t)).face!=right;
            })) continue;

            // The merged face inherits the two same-sided surfaces.
            // Test its new volume as well as the old contact positions.
            const auto occupied=[&](Point p){return blocked(p,Region(target).surface->level);};
            const auto merge=[&] {
                if (clipped || third==peer) return;
                const auto pair=[&](Id x,Id y) {
                    if (original(x)==Twin(x))
                        edit.joined.emplace_back(Half(Twin(x)).curve,Half(Twin(y)).curve);
                };
                pair(a,b);
                pair(Twin(u),Twin(v));
            };
            // Both ends of the return arc may already be incident
            // to the contacts being removed. With no ordinary edge
            // left between them, the face itself closes the exchange.
            if (v==u || Half(v).next==u) {
                if (clipped || Region(left).cycles.size()!=1) continue;
                if (std::ranges::any_of(sections_,[&](const Section& s) {
                    if (s.face!=left) return false;
                    for (int x=s.span.first; x<s.span.past; ++x)
                        if (occupied({x,s.span.y})) return true;
                    return false;
                })) continue;
                merge();
                for (auto t : path) {
                    release(t);
                    replace(a,Edge(t));
                    changed.insert(Edge(t).Start());
                }
                release(u);
                if (u!=v) release(v);
                changed.insert(Edge(u).Start());
                changed.insert(Edge(v).Start());
                break;
            }

            const auto enters=[&](Point p,int d) {
                const auto& star=vertices_.at(p).outgoing;
                if (star[d]!=none) return false;
                for (int j=1; j<4; ++j) {
                    const auto t=star[(d+j)%4];
                    if (t!=none) return Half(t).face==left;
                }
                return false;
            };
            // A bend can back into the common wall. Expose the
            // nearest ordinary vertex with a free departure into this
            // face, stopping at the next connection or retained seam.
            const auto expose=[&](Id initial,bool incoming) {
                std::vector<Id> end{initial};
                for (;;) {
                    const Id at=end.back();
                    const Point p=incoming ? Edge(at).Start() : Edge(at).End();
                    for (int d=0; d<4; ++d) {
                        if (!enters(p,d)) continue;
                        const RimEdge e{p-RimEdge{{},d}.Start(),d};
                        if (!vertices_.contains(e.End()) && !changed.contains(e.End()) &&
                            e.InMap(domain) && !occupied(e.high) && !occupied(e.Low())) return end;
                    }
                    const auto next=incoming ? Half(at).previous : Half(at).next;
                    if (Half(original(next)).curve!=Half(original(initial)).curve || !sideFree(next) ||
                        Half(Twin(at)).face!=Half(Twin(next)).face || !Ends(p).empty() || next==initial) return end;
                    end.push_back(next);
                }
            };
            auto prefix=expose(u,true),suffix=expose(v,false);
            // A narrow face can be crossed in one edge. Its whole
            // interior may have no free vertex. Both ends then splice
            // directly into the two ordinary runs being withdrawn.
            std::set<Point> entries,exits;
            for (auto t : prefix) entries.insert(Edge(t).Start());
            for (auto t : suffix) exits.insert(Edge(t).End());
            const auto bridge=JoinGuideEnds(entries,exits,[&](RimEdge e) {
                if (!e.InMap(domain) || occupied(e.high) || occupied(e.Low())) return false;
                if (entries.contains(e.Start())) {
                    if (!enters(e.Start(),e.outward)) return false;
                } else if (vertices_.contains(e.Start()) || changed.contains(e.Start())) return false;
                if (exits.contains(e.End())) return enters(e.End(),e.outward^2);
                return !vertices_.contains(e.End()) && !changed.contains(e.End());
            });
            if (bridge.empty()) continue;
            while (Edge(prefix.back()).Start()!=bridge.front().Start()) prefix.pop_back();
            while (Edge(suffix.back()).End()!=bridge.back().End()) suffix.pop_back();
            if (std::ranges::find(prefix,suffix.back())!=prefix.end()) continue;
            std::vector<RimEdge> old;
            for (auto t : std::views::reverse(prefix)) old.push_back(Edge(t));
            for (auto t : path) old.push_back(Edge(t));
            for (auto t : suffix) old.push_back(Edge(t));
            // Do not pass over an inner cycle or a fixed footprint. The
            // temporary sweep is a geometric difference, never a surface.
            const auto swept=SweptArcSides(old,bridge);
            if (swept.empty() || std::ranges::any_of(swept,[&](const auto& cell) {
                const auto [p,side]=cell;
                if (occupied(p) || side!=BoundaryProfile::RightLayer) return true;
                for (int d=0; d<4; ++d) {
                    const RimEdge e{p,d};
                    const auto t=vertices_.find(e.Start());
                    if (changed.contains(e.Start()) || (t!=vertices_.end() &&
                        t->second.outgoing[d]!=none && swept.contains(e.Low()))) return true;
                }
                return false;
            })) continue;
            merge();
            for (auto t : path) {
                release(t);
                replace(along,Edge(t));
            }
            const auto trim=[&](Id t) {
                if (Half(original(t)).curve!=none) release(t);
                else edit.perimeter[Half(original(across)).curve].push_back(Edge(original(across)==across ? Twin(t) : t));
            };
            for (auto t : prefix) trim(t);
            for (auto t : suffix) trim(t);
            for (auto e : bridge) replace(across,e);
            for (auto edges : {std::span<const RimEdge>(old),std::span<const RimEdge>(bridge)}) for (auto e : edges) {
                changed.insert(e.Start());
                changed.insert(e.End());
            }
            break;
        }
    }
    // A return can also close on itself or on the perimeter. If the
    // displaced frame covers that entire free face, transfer the two
    // ordinary arms to their common neighbour. No inner cycle may move.
    for (Id f=1; f<faces_.size(); ++f) {
        const auto& cap=Region(f);
        if (cap.disputed || !cap.surface || cap.cycles.size()!=1) continue;
        std::vector<Id> border,arcs;
        Id h=none;
        const auto seed=cap.cycles.front();
        for (auto t=seed;;) {
            if (!Half(Twin(t)).face) border.push_back(t);
            else {
                if (!movable(t)) {h=none; break;}
                arcs.push_back(t);
                const auto q=Edge(t).Start();
                if (trivalent(q) && !OnPerimeter(q) && displaced(q,Edge(t).Low())) h=t;
            }
            t=Half(t).next;
            if (t==seed) break;
        }
        if (h==none) continue;
        const auto vertex=Edge(h).Start();
        const auto j=Half(h).previous,k=Half(Twin(h)).next;
        const auto a=Half(Twin(h)).face,b=Half(Twin(j)).face;
        if (!a || !b || a==b || Half(original(k)).curve==none ||
            Region(a).disputed || Region(b).disputed || !Region(a).surface || !Region(b).surface) continue;
        const auto peer=[&](Id t){return Half(Twin(t)).face;};
        if (std::ranges::any_of(arcs,[&](Id t){return peer(t)!=a && peer(t)!=b;})) continue;
        // Prefer the adjacent face on the same tier, then the longer
        // common boundary. Only the opposite arc will need a new owner.
        const bool sameA=Region(a).surface->level==cap.surface->level;
        const bool sameB=Region(b).surface->level==cap.surface->level;
        const bool along=sameA!=sameB ? sameA : std::ranges::count(arcs,a,peer)>=std::ranges::count(arcs,b,peer);
        const auto target=along ? a : b;
        if (std::ranges::any_of(sections_,[&](const Section& area) {
            if (area.face!=f) return false;
            for (int x=area.span.first; x<area.span.past; ++x) {
                const Point p{x,area.span.y};
                if (!displaced(vertex,p) || blocked(p,Region(target).surface->level)) return true;
            }
            return false;
        })) continue;
        for (auto t : arcs) {
            release(t);
            if (peer(t)!=target) replace(along ? k : Twin(k),Edge(t));
            changed.insert(Edge(t).Start());
            changed.insert(Edge(t).End());
        }
        const auto divider=along ? h : j;
        for (auto t : border)
            edit.perimeter[Half(original(divider)).curve].push_back(Edge(original(divider)==divider ? Twin(t) : t));
    }
    return edit;
}

std::optional<std::vector<RegionSpan>> CurveArrangement::OutsideLoop(Id curve,bool clockwise) const
{
    const auto& path=Path(curve);
    if (path.empty()) return {};
    const auto outer=[&](Id h){return clockwise ? h : Twin(h);};
    const auto h=outer(path.front());
    const auto parent=Half(h).face,child=Half(Twin(h)).face;
    if (!parent || !child || parent==child || Region(child).cycles.size()!=1) return {};
    for (auto side : path) {
        const auto t=outer(side);
        if (Half(t).face!=parent || Half(Twin(t)).face!=child || Half(t).fixed) return {};
    }
    std::vector<RegionSpan> outside;
    for (const auto& [span,region] : sections_)
        if (region!=parent && region!=child) outside.push_back(span);
    return UnionRegionSpans(std::move(outside));
}

std::vector<RegionSpan> CurveArrangement::Outside(std::span<const Point> vertices,
    const std::function<bool(Id,Id)>& canYield) const
{
    std::set<Id> adjacent;
    for (auto p : vertices) {
        const auto v=vertices_.find(p);
        if (v==vertices_.end()) throw std::logic_error("missing vertex in boundary arrangement");
        for (auto h : v->second.outgoing) if (h!=none) {
            adjacent.insert(Half(h).face);
        }
    }
    // The movable component can span more than one face. Traverse
    // only ordinary arcs, never the outside of the physical map.
    if (canYield) {
        std::vector<Id> visit(adjacent.begin(),adjacent.end());
        for (Id i=0; i<visit.size(); ++i) {
            if (!visit[i]) continue;
            for (const auto h : Region(visit[i]).cycles) {
                auto t=h;
                do {
                    const auto peer=Half(Twin(t)).face;
                    const auto& e=Half(Half(t).curve!=none ? t : Twin(t));
                    if (peer && !adjacent.contains(peer) && e.curve!=none && !e.fixed && canYield(e.curve,e.station)) {
                        adjacent.insert(peer);
                        visit.push_back(peer);
                    }
                    t=Half(t).next;
                } while (t!=h);
            }
        }
    }
    std::vector<RegionSpan> outside;
    for (auto& [span,region] : sections_) if (!adjacent.contains(region)) outside.push_back(span);
    return UnionRegionSpans(std::move(outside));
}
}
