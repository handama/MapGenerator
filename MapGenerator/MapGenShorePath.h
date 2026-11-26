#pragma once
#include "MapGenHillSurface.h"
#include "MapGenPathStyle.h"
#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <queue>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace MapGenShorePath {
using XY=std::pair<int,int>;
using Point=std::pair<double,double>;
static constexpr int DX[4]={0,1,0,-1},DY[4]={-1,0,1,0};
struct Stats {int arcs=0,goals=0,offsets=0,corners=0,runs=0,commits=0,accepted=0,returns=0,lateral=0;};
struct Controls {
    bool cliffs=false;
    bool repairStyleRuns=false;
    int maximumSlot=40,maxChanges=10,totalBudget=14000,arcBudget=800,returnChance=20;
    double maxDeviation=4.5;
    double maxDirectionRun=0;
    double maxPatternRun=0;
    int maxGeometryRun=0;
    std::vector<int> slots;
    std::vector<XY> styleAnchors;
    // Complete pieces that anchor the contour can count towards a run
    // even if this edit cannot replace them.
    std::function<bool(int)> contextPiece;
    std::function<double(const std::set<XY>&)> deviationLimit;
    std::function<bool(int,int,int,const std::set<XY>&)> placementFits;
};
inline double DistanceToLine(Point at,const std::vector<Point>& line) {
    double best=1e20;
    for(size_t i=1;i<line.size();++i) {
        const double x=line[i].first-line[i-1].first,y=line[i].second-line[i-1].second;
        const double length=x*x+y*y;
        const double t=length?(std::max)(0.0,(std::min)(1.0,((at.first-line[i-1].first)*x+(at.second-line[i-1].second)*y)/length)):0;
        best=(std::min)(best,std::hypot(at.first-line[i-1].first-t*x,at.second-line[i-1].second-t*y));
    }
    return best;
}
inline bool Offset(int slot) {return slot==5 || slot==6 || slot==13 || slot==14 || slot==21 || slot==22 || slot==29 || slot==30;}
inline bool Inside(const std::vector<Point>& p,double x,double y) {
    bool yes=false;
    for(size_t i=0,j=p.size()-1;i<p.size();j=i++)if((p[i].second>y)!=(p[j].second>y)
        && x<(p[j].first-p[i].first)*(y-p[i].second)/(p[j].second-p[i].second)+p[i].first)yes=!yes;
    return yes;
}
template<class Piece,class Shapes,class Next,class Holds,class Eligible,class Commit>
int Refine(const std::vector<Piece>& pieces,const Shapes& shapes,Next next,Holds holds,Eligible eligible,Commit commit,uint32_t seed,Stats* stats=nullptr,const Controls& control={})
{
    const auto offset=[&](int slot){return !control.cliffs && Offset(slot);};
    std::vector<int> geometry(shapes.size());
    std::vector<uint8_t> corners;
    std::map<std::vector<int>,int> families;
    for(int slot=1;slot<=control.maximumSlot && slot<static_cast<int>(shapes.size());++slot) {
        auto signature = MapGenPathStyle::NativeGeometry(shapes[slot].link.ends, shapes[slot].frames);
        const auto entry = families.emplace(std::move(signature),static_cast<int>(families.size()));
        geometry[slot] = entry.first->second;
        if (entry.second) {
            const auto& ends = shapes[slot].link.ends;
            corners.push_back(control.cliffs ? MapGenPathStyle::CliffCorner(ends[0],ends[1])
                : MapGenPathStyle::ChangesCourse(ends[0],ends[1]));
        }
    }
    MapGenPathStyle::DirectionCatalogue angles;
    for(size_t slot=1;slot<shapes.size();++slot)if(!shapes[slot].frames.empty()) {
        const auto& a=shapes[slot].link.ends[0];const auto& b=shapes[slot].link.ends[1];
        const Point v{b.x+.5*DX[b.dir]-a.x-.5*DX[a.dir],b.y+.5*DY[b.dir]-a.y-.5*DY[a.dir]};
        angles.Add(v);angles.Add({-v.first,-v.second});
    }
    angles.Prepare();
    const auto polygonOf=[&](const std::vector<Piece>& p,const std::vector<int>& inputs) {
            std::vector<Point> points;
            if(p.empty())return points;
            const auto&s=shapes[p.front().slot].link.ends[inputs.front()];
            points.emplace_back(p.front().x+s.x+.5*DX[s.dir],p.front().y+s.y+.5*DY[s.dir]);
            for(size_t k=0;k<p.size();++k) {
                const auto&e=shapes[p[k].slot].link.ends[inputs[k]^1];
                points.emplace_back(p[k].x+e.x+.5*DX[e.dir],p[k].y+e.y+.5*DY[e.dir]);
            }
            return points;
        };
    const auto typesOf=[&](const std::vector<Piece>& p) {
        std::vector<int> result;result.reserve(p.size());for(const auto& piece:p)result.push_back(geometry[piece.slot]);return result;
    };
    const auto measure=[&](const std::vector<Piece>& p,const std::vector<int>& inputs) {
        return MapGenPathStyle::AnalyzeNative(polygonOf(p,inputs),angles,typesOf(p));
    };
    const auto excess = [&](const auto& path, const auto& inputs, size_t first = 0, size_t last = size_t(-1)) {
        const auto line = polygonOf(path,inputs);
        return MapGenPathStyle::RunExcess(line,typesOf(path),control.maxDirectionRun,control.maxGeometryRun,
            first,last,control.maxPatternRun,control.cliffs,&corners)
            + (control.repairStyleRuns ? MapGenPathStyle::SustainedDirectionExcess(line,first,last) : 0);
    };
    struct Arc {std::vector<int> ids,in;uint32_t rank;bool strip=false;double penalty=0;int monotonous=0;double excess=0;};std::vector<Arc> arcs;
    for(size_t i=0;i<pieces.size();++i) {
        const auto rank=MapGenHills::Hash(pieces[i].x,pieces[i].y,seed);
        if(pieces[i].slot>control.maximumSlot || !holds(pieces[i]))continue;
        if (control.repairStyleRuns) {
            const auto& start=pieces[i];
            if (std::none_of(control.styleAnchors.begin(),control.styleAnchors.end(),[&](XY at) {
                return std::abs(at.first-start.x)+std::abs(at.second-start.y)<=8;
            })) continue;
            for (int entry=0;entry<2;++entry) {
                Arc arc{{},{},rank};
                int id=static_cast<int>(i), in=entry;
                for (int n=0;n<7 && id>=0;++n) {
                    if (!holds(pieces[id]) || std::find(arc.ids.begin(),arc.ids.end(),id)!=arc.ids.end()) break;
                    arc.ids.push_back(id);
                    arc.in.push_back(in);
                    if (arc.ids.size()>=2) arcs.push_back(arc);
                    const auto following=next(id,in^1);
                    id=following.first;in=following.second;
                }
            }
            continue;
        }
        Arc strip{{},{},rank,true};int stripId=static_cast<int>(i),stripIn=rank&1;
        for(int k=0;k<8 && stripId>=0;++k) {
            const auto&p=pieces[stripId];if(p.slot>control.maximumSlot || !holds(p))break;
            const auto&a=shapes[p.slot].link.ends[stripIn],b=shapes[p.slot].link.ends[stripIn^1];
            if((a.dir^2)!=b.dir || a.side!=b.side || offset(p.slot))break;
            strip.ids.push_back(stripId);strip.in.push_back(stripIn);const auto n=next(stripId,stripIn^1);stripId=n.first;stripIn=n.second;
        }
        if(strip.ids.size()>=3)arcs.push_back(std::move(strip));
        if(rank%2 && !control.maxDirectionRun)continue;
        Arc a{{},{},rank};int id=static_cast<int>(i),in=rank&1;
        const int count=4+static_cast<int>((rank>>8)%5);
        for(int k=0;k<count && id>=0;++k) {
            if(pieces[id].slot>control.maximumSlot || !holds(pieces[id]) || std::find(a.ids.begin(),a.ids.end(),id)!=a.ids.end())break;
            a.ids.push_back(id);a.in.push_back(in);const auto n=next(id,in^1);id=n.first;in=n.second;
        }
        if(a.ids.size()>=3)arcs.push_back(std::move(a));
    }
    std::set<std::vector<int>> distinct;
    arcs.erase(std::remove_if(arcs.begin(),arcs.end(),[&](const Arc& arc){
        auto ids=arc.ids;
        if (!control.repairStyleRuns) std::sort(ids.begin(),ids.end());
        return !distinct.insert(std::move(ids)).second;
    }),arcs.end());
    for(auto& arc:arcs) {
        std::vector<Piece> old;for(int id:arc.ids)old.push_back(pieces[id]);
        const auto style=measure(old,arc.in);
        arc.penalty=style.penalty;arc.monotonous=style.monotonous;
        arc.excess = excess(old, arc.in);
    }
    std::sort(arcs.begin(),arcs.end(),[](const Arc&a,const Arc&b){
        if(a.excess!=b.excess)return a.excess>b.excess;
        if(a.monotonous!=b.monotonous)return a.monotonous>b.monotonous;
        if(a.penalty!=b.penalty)return a.penalty>b.penalty;
        return a.strip!=b.strip?a.strip>b.strip:a.rank<b.rank;
    });
    int changed=0,totalBudget=control.totalBudget,stripChanges=0;
    for(const auto& arc:arcs) {
        if(changed>=control.maxChanges || totalBudget<=0)break;
        if(!control.cliffs && arc.strip && stripChanges>=4)continue;
        std::set<XY> oldCells;int oldOffsets=0;bool current=true;
        for(int id:arc.ids) {
            const auto&p=pieces[id];if(!holds(p)){current=false;break;}oldOffsets+=offset(p.slot);
            for(const auto&f:shapes[p.slot].frames)oldCells.emplace(p.x+f.x,p.y+f.y);
        }
        if(!current)continue;
        const auto& first=pieces[arc.ids.front()];const auto& last=pieces[arc.ids.back()];
        auto start=shapes[first.slot].link.ends[arc.in.front()],goal=shapes[last.slot].link.ends[arc.in.back()^1];
        start.x+=first.x;start.y+=first.y;goal.x+=last.x;goal.y+=last.y;
        const Point begin{start.x+.5*DX[start.dir],start.y+.5*DY[start.dir]},end{goal.x+.5*DX[goal.dir],goal.y+.5*DY[goal.dir]};
        const double vx=end.first-begin.first,vy=end.second-begin.second,length=std::sqrt(vx*vx+vy*vy);
        if(length<(control.repairStyleRuns?4:6) || length>20)continue;
        const double tx=vx/length,ty=vy/length,nx=-ty,ny=tx,sign=(arc.rank&2)?1.0:-1.0;
        const double maxDeviation = control.deviationLimit ? control.deviationLimit(oldCells) : control.maxDeviation;
        const double amplitude = (std::min)(maxDeviation, arc.excess > 0 ? 1.25 : (control.cliffs ? 3.0 : 2.0) + ((arc.rank >> 10) % 3));
        const bool wantReturn=!arc.strip && (arc.rank>>16)%100<static_cast<unsigned>(control.returnChance);
        const auto guidePoint=[&](double u,double v){return Point{begin.first+u*tx+v*nx,begin.second+u*ty+v*ny};};
        const int family=(arc.rank>>19)%3;
        const double peak=.30+((arc.rank>>23)%21)/100.0;
        std::vector<Point> guide{begin,guidePoint(length*peak*.55,sign*amplitude*.65),
            guidePoint(length*peak,sign*amplitude),guidePoint(length*.82,sign*amplitude*.45),end};
        if(family==1) {
            guide[1]=guidePoint(length*.24,sign*amplitude);
            guide[2]=guidePoint(length*.62,-sign*amplitude*.85);
            guide[3]=guidePoint(length*.84,-sign*amplitude*.45);
        } else if(family==2) {
            guide[1]=guidePoint(length*.18,sign*amplitude*.25);
            guide[2]=guidePoint(length*.46,sign*amplitude);
            guide[3]=guidePoint(length*.76,sign*amplitude*.9);
        }
        if(wantReturn) {
            guide[1]=guidePoint(length*.32,sign*amplitude*.65);
            guide[2]=guidePoint(length*.17,sign*amplitude);
            guide[3]=guidePoint(length*.72,sign*amplitude*.75);
        }
        const auto distance=[](Point a,Point b){return std::hypot(a.first-b.first,a.second-b.second);};
        std::vector<Piece> path;std::vector<int> incoming;std::set<XY> occupied;
        std::set<std::tuple<int,int,int,int>> visited;
        int budget=1800,solutions=0;bool accepted=false;
        std::vector<Piece> old;for(int id:arc.ids)old.push_back(pieces[id]);
        const auto originalLine=polygonOf(old,arc.in);
        std::vector<Piece> prefix,suffix;std::vector<int> prefixIn,suffixIn;
        std::set<int> contextUsed(arc.ids.begin(),arc.ids.end());
        const auto pieceLength=[&](const Piece& p,int in) {
            const auto& a=shapes[p.slot].link.ends[in],b=shapes[p.slot].link.ends[in^1];
            return std::hypot(b.x+.5*DX[b.dir]-a.x-.5*DX[a.dir],b.y+.5*DY[b.dir]-a.y-.5*DY[a.dir]);
        };
        auto previous=next(arc.ids.front(),arc.in.front());double prefixLength=0;
        for(int k=0;k<12 && previous.first>=0 && prefixLength<10;++k) {
            const auto& p=pieces[previous.first];
            if(p.slot>control.maximumSlot || !contextUsed.insert(previous.first).second
                || !(control.contextPiece ? control.contextPiece(previous.first) : holds(p)))break;
            const int in=previous.second^1;prefixLength+=pieceLength(p,in);
            prefix.insert(prefix.begin(),p);prefixIn.insert(prefixIn.begin(),in);
            previous=next(previous.first,previous.second^1);
        }
        auto following=next(arc.ids.back(),arc.in.back()^1);double suffixLength=0;
        for(int k=0;k<12 && following.first>=0 && suffixLength<10;++k) {
            const auto& p=pieces[following.first];
            if(p.slot>control.maximumSlot || !contextUsed.insert(following.first).second
                || !(control.contextPiece ? control.contextPiece(following.first) : holds(p)))break;
            suffixLength+=pieceLength(p,following.second);suffix.push_back(p);suffixIn.push_back(following.second);
            following=next(following.first,following.second^1);
        }
        auto oldContext=prefix;auto oldContextIn=prefixIn;
        oldContext.insert(oldContext.end(),old.begin(),old.end());oldContextIn.insert(oldContextIn.end(),arc.in.begin(),arc.in.end());
        oldContext.insert(oldContext.end(),suffix.begin(),suffix.end());oldContextIn.insert(oldContextIn.end(),suffixIn.begin(),suffixIn.end());
        const auto beforeStyle=measure(oldContext,oldContextIn);
        const double beforeExcess = excess(oldContext, oldContextIn, prefix.size(), prefix.size() + old.size());
        if(control.repairStyleRuns && beforeExcess<=1e-7)continue;
        if(stats)++stats->arcs;
        const double allowedExcess=control.repairStyleRuns?(std::max)(1e-7,beforeExcess-1e-7):1e-7;
        auto prefixLine=polygonOf(prefix,prefixIn);if(prefixLine.empty())prefixLine.push_back(begin);

        std::map<std::tuple<int,int,int>,bool> placementCache;
        const auto fits=[&](int slot,int x,int y) {
            const auto key=std::make_tuple(slot,x,y);const auto cached=placementCache.find(key);
            if(cached!=placementCache.end())return cached->second;
            bool clear=true;
            for(const auto&f:shapes[slot].frames) {
                const XY at{x+f.x,y+f.y};
                if(!eligible(at,oldCells)){clear=false;break;}
                int nearest=100;for(const auto&q:oldCells)nearest=(std::min)(nearest,(std::max)(std::abs(q.first-at.first),std::abs(q.second-at.second)));
                if(nearest>(control.cliffs?5:4)){clear=false;break;}
            }
            if(clear && control.placementFits)clear=control.placementFits(slot,x,y,oldCells);
            placementCache[key]=clear;return clear;
        };
        // Geometry-only reverse reachability is an admissible pruning bound.
        // Collision, art and topology checks still apply to every forward step.
        using State=std::tuple<int,int,int,int>;
        std::map<State,int> remaining;
        std::vector<State> queue{{goal.x+DX[goal.dir],goal.y+DY[goal.dir],goal.dir^2,goal.side}};
        remaining[queue.front()]=0;
        const std::vector<int> shoreSlots{5,6,13,14,21,22,29,30,1,4,7,9,12,15,17,20,23,25,28,31,33,35,37,39};
        const auto& slots=control.slots.empty()?shoreSlots:control.slots;
        for(size_t q=0;q<queue.size();++q) {
            const int x=std::get<0>(queue[q]),y=std::get<1>(queue[q]),dir=std::get<2>(queue[q]),side=std::get<3>(queue[q]),depth=remaining[queue[q]];
            if(depth>=17)continue;
            for(int slot:slots)if(!shapes[slot].frames.empty())for(int in=0;in<2;++in) {
                const auto&a=shapes[slot].link.ends[in],b=shapes[slot].link.ends[in^1];
                if(b.dir!=(dir^2) || b.side!=side)continue;
                const int ox=x+DX[dir]-b.x,oy=y+DY[dir]-b.y;
                State state{ox+a.x,oy+a.y,a.dir,a.side};
                if(std::get<0>(state)<(std::min)(start.x,goal.x)-7 || std::get<0>(state)>(std::max)(start.x,goal.x)+7
                    || std::get<1>(state)<(std::min)(start.y,goal.y)-7 || std::get<1>(state)>(std::max)(start.y,goal.y)+7)continue;
                if(!fits(slot,ox,oy))continue;
                if(remaining.emplace(state,depth+1).second)queue.push_back(state);
            }
        }
        const auto validate=[&]() {
            if(stats)++stats->goals;
            int cornerRun=0;double lateral=0;bool backward=false,previousBack=false;int backLegs=0;
            for(size_t k=0;k<path.size();++k) {
                const auto&p=path[k];const auto&a=shapes[p.slot].link.ends[incoming[k]],b=shapes[p.slot].link.ends[incoming[k]^1];
                cornerRun=(a.dir^2)==b.dir?0:cornerRun+1;if(cornerRun>2){if(stats)++stats->corners;return false;}
                const double x=b.x+.5*DX[b.dir]-a.x-.5*DX[a.dir],y=b.y+.5*DY[b.dir]-a.y-.5*DY[a.dir];
                const bool back=x*tx+y*ty<-.45;backward|=back;backLegs+=back && !previousBack;previousBack=back;
                const double px=p.x+b.x+.5*DX[b.dir]-begin.first,py=p.y+b.y+.5*DY[b.dir]-begin.second;
                lateral=(std::max)(lateral,std::abs(px*nx+py*ny));
            }
            if(backLegs>1 || lateral<(beforeExcess>0?.4:1.0))return false;
            for(const auto at:polygonOf(path,incoming))
                if(DistanceToLine(at,originalLine)>maxDeviation)return false;
            // Compare complete context windows across both native joins.
            // A legal native alternative may retain difficult windows; it
            // must improve their geometry rather than pass an absolute cap.
            auto context=prefix;auto contextIn=prefixIn;
            context.insert(context.end(),path.begin(),path.end());contextIn.insert(contextIn.end(),incoming.begin(),incoming.end());
            context.insert(context.end(),suffix.begin(),suffix.end());contextIn.insert(contextIn.end(),suffixIn.begin(),suffixIn.end());
            if(!control.cliffs) {
                const auto types=typesOf(context);
                for(size_t k=2;k<types.size();++k)if(types[k]==types[k-1] && types[k]==types[k-2]
                    && k>=prefix.size() && k-2<prefix.size()+path.size()) {
                    if(stats)++stats->runs;return false;
                }
            }
            const auto afterStyle=measure(context,contextIn);
            const double afterExcess = excess(context, contextIn, prefix.size(), prefix.size() + path.size());
            if(afterExcess>allowedExcess){if(stats)++stats->runs;return false;}
            const double beforeMean=beforeStyle.penalty/(std::max)(1,beforeStyle.windows);
            const double afterMean=afterStyle.penalty/(std::max)(1,afterStyle.windows);
            const double beforeRatio=double(beforeStyle.monotonous)/(std::max)(1,beforeStyle.windows);
            const double afterRatio=double(afterStyle.monotonous)/(std::max)(1,afterStyle.windows);
            if(beforeExcess<1e-7 && (afterRatio>beforeRatio+.025 || (beforeStyle.monotonous>0
                && afterMean>beforeMean*.85-.015))) {
                if(stats)++stats->runs;return false;
            }
            auto polygon=originalLine;const auto line=polygonOf(path,incoming);polygon.insert(polygon.end(),line.rbegin(),line.rend());
            double l=begin.first,r=l,t=begin.second,b=t;
            for(const auto&p:polygon){l=(std::min)(l,p.first);r=(std::max)(r,p.first);t=(std::min)(t,p.second);b=(std::max)(b,p.second);}
            std::set<XY> swept;
            for(int y=static_cast<int>(std::floor(t))-1;y<=static_cast<int>(std::ceil(b))+1;++y)
            for(int x=static_cast<int>(std::floor(l))-1;x<=static_cast<int>(std::ceil(r))+1;++x)
                if(Inside(polygon,x,y))swept.emplace(x,y);
            if(++solutions>10)return false;
            if(stats)++stats->commits;
            const bool valid=commit(arc.ids,path,swept);
            if(valid && stats){stats->returns+=backward;stats->lateral+=lateral>=1.75;}
            return valid;
        };
        const auto grow=[&](auto&&self,int x,int y,int dir,int side,int phase,int cornerRun,bool stripOnly)->void {
            if(accepted || --budget<0 || --totalBudget<0 || solutions>10)return;
            if(path.size()>18)return;
            const auto reachable=remaining.find({x,y,dir,side});
            if(reachable==remaining.end() || reachable->second+path.size()>19)return;
            struct Option {Piece p;int in,phase;double rank;};std::vector<Option> options;
            for(int slot:slots)if(!shapes[slot].frames.empty())for(int in=0;in<2;++in) {
                const auto&a=shapes[slot].link.ends[in];if(a.dir!=dir || a.side!=side)continue;
                // Alternating native offsets can break a diagonal run
                // without adding a sharp turn. In a targeted repair the
                // contour score and footprint checks still own acceptance.
                if (!path.empty() && offset(slot) && offset(path.back().slot)
                    && (!control.repairStyleRuns || geometry[slot] == geometry[path.back().slot])) continue;
                if(!control.cliffs) {
                    int repeated=0;
                    for(auto prior=path.rbegin();prior!=path.rend() && geometry[prior->slot]==geometry[slot];++prior)++repeated;
                    if(repeated==static_cast<int>(path.size()))for(auto prior=prefix.rbegin();prior!=prefix.rend()
                        && geometry[prior->slot]==geometry[slot];++prior)++repeated;
                    if(repeated>=2)continue;
                }
                const auto& out=shapes[slot].link.ends[in^1];
                if(stripOnly && (out.dir!=goal.dir || a.side!=out.side || (a.dir^2)!=out.dir))continue;
                const int consecutiveTurns=(a.dir^2)==out.dir?0:cornerRun+1;if(consecutiveTurns>2)continue;
                Piece p{x-a.x,y-a.y,slot,first.base};bool clear=true;
                if(!fits(slot,p.x,p.y))continue;
                for(const auto&f:shapes[slot].frames) {
                    const XY at{p.x+f.x,p.y+f.y};
                    if(occupied.count(at)){clear=false;break;}
                }
                if(!clear)continue;
                const auto&e=shapes[slot].link.ends[in^1];const Point at{p.x+e.x+.5*DX[e.dir],p.y+e.y+.5*DY[e.dir]};
                const auto reachable=remaining.find({p.x+e.x+DX[e.dir],p.y+e.y+DY[e.dir],e.dir^2,e.side});
                if(reachable==remaining.end() || reachable->second+path.size()+1>19)continue;
                if(stripOnly && ((at.first-end.first)*DX[goal.dir]+(at.second-end.second)*DY[goal.dir])>0)continue;
                int nextPhase=phase;while(nextPhase+1<static_cast<int>(guide.size()) && distance(at,guide[nextPhase])<2.3)++nextPhase;
                auto partial=prefixLine;const auto current=polygonOf(path,incoming);
                if(!current.empty())partial.insert(partial.end(),current.begin()+1,current.end());
                partial.push_back(at);
                std::set<int> types{geometry[slot]};
                for(size_t k=path.size()>5?path.size()-5:0;k<path.size();++k)types.insert(geometry[path[k].slot]);
                const double typePenalty=(4-(std::min)(4,static_cast<int>(types.size())))*.25;
                auto partialTypes=typesOf(prefix);const auto currentTypes=typesOf(path);
                partialTypes.insert(partialTypes.end(),currentTypes.begin(),currentTypes.end());partialTypes.push_back(geometry[slot]);
                if (MapGenPathStyle::RunExcess(partial, partialTypes, control.maxDirectionRun,
                    control.maxGeometryRun, prefix.size(), size_t(-1), 0, control.cliffs, &corners) > allowedExcess) continue;
                const auto nativeTail=MapGenPathStyle::TailNativeMeasure(partial,angles,partialTypes);
                const double score=distance(at,guide[nextPhase])*3+distance(at,end)*.35+typePenalty
                    +nativeTail.penalty*9.0-nativeTail.angleCoverage*2.0
                    +(offset(slot)?(oldOffsets<2?-.7:-.15):((a.dir^2)==e.dir?.4:1.5))
                    +(!path.empty() && geometry[path.back().slot]==geometry[slot]?3:0)
                    +reachable->second*.2
                    +(MapGenHills::Hash(p.x,p.y,arc.rank+slot)%100)*.004;
                options.push_back({p,in,nextPhase,score});
            }
            std::sort(options.begin(),options.end(),[](const Option&a,const Option&b){return a.rank<b.rank;});
            for(const auto&o:options) {
                const auto&p=o.p;const auto&e=shapes[p.slot].link.ends[o.in^1];
                const auto&input=shapes[p.slot].link.ends[o.in];
                const auto state=std::make_tuple(p.x+e.x,p.y+e.y,e.dir,e.side);
                if(!visited.insert(state).second)continue;
                for(const auto&f:shapes[p.slot].frames)occupied.emplace(p.x+f.x,p.y+f.y);
                path.push_back(p);incoming.push_back(o.in);
                if(p.x+e.x==goal.x && p.y+e.y==goal.y && e.dir==goal.dir && e.side==goal.side
                    && path.size()>=(control.repairStyleRuns?3u:4u))accepted=validate();
                else self(self,p.x+e.x+DX[e.dir],p.y+e.y+DY[e.dir],e.dir^2,e.side,o.phase,
                          (input.dir^2)==e.dir?0:cornerRun+1,stripOnly);
                path.pop_back();incoming.pop_back();
                for(const auto&f:shapes[p.slot].frames)occupied.erase({p.x+f.x,p.y+f.y});visited.erase(state);
                if(accepted || budget<=0 || totalBudget<=0)break;
            }
        };
        // Long straight coasts need the same broad bends as mixed arcs.
        // Offset-only strips cannot turn through a native corner at all.
        if(totalBudget>control.totalBudget/4) {
            budget=control.arcBudget;grow(grow,start.x,start.y,start.dir,start.side,1,0,false);
        }
        if(!accepted && (start.dir^2)==goal.dir && start.side==goal.side) {
            budget=control.arcBudget/2;grow(grow,start.x,start.y,start.dir,start.side,1,0,true);
        }
        changed+=accepted;
        stripChanges+=accepted && arc.strip;
        if(stats)stats->accepted+=accepted;
    }
    return changed;
}
}
