#pragma once
#include "MapGenHillSurface.h"
#include "MapGenCliffDetails.h"
#include "MapGenPathStyle.h"
#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <utility>
#include <vector>

namespace MapGenContours
{
    using Point=std::pair<int,int>;

    inline std::vector<Point> LocalDetailPath(const std::vector<Point>& arc,uint32_t seed)
    {
        if(arc.size()!=7 && arc.size()!=9)return {};
        const auto a=arc.front(),b=arc.back();const int dx=b.first-a.first,dy=b.second-a.second;
        const bool horizontal=std::abs(dx)>=std::abs(dy);
        const int tx=horizontal?(dx>0?1:-1):0,ty=horizontal?0:(dy>0?1:-1),nx=-ty,ny=tx;
        const int u=dx*tx+dy*ty,v=dx*nx+dy*ny;
        std::vector<const std::vector<Point>*> choices;
        for(const auto& path:CliffReturnPaths())if(path.back().first==u && std::abs(path.back().second)==std::abs(v))choices.push_back(&path);
        if(choices.empty() || seed%4==0)for(const auto& motif:CliffDetailMotifs())
            if(motif.path.back().first==u && std::abs(motif.path.back().second)==std::abs(v))choices.push_back(&motif.path);
        if(choices.empty())return {};
        std::vector<Point> best;double bestScore=1e9;
        for(size_t i=0;i<choices.size();++i) {
            const auto& path=*choices[(i+(seed>>3))%choices.size()];
            const int sign=v?(v==path.back().second?1:-1):(seed&1?1:-1);
            std::vector<Point> result;
            for(const auto p:path)result.emplace_back(a.first+p.first*tx+p.second*sign*nx,a.second+p.first*ty+p.second*sign*ny);
            const auto style=MapGenPathStyle::Analyze(result);
            const double score=style.penalty/(std::max)(1,style.windows)
                +MapGenHills::Hash(static_cast<int>(i),static_cast<int>(path.size()),seed)%1000/4000.0;
            if(score<bestScore){bestScore=score;best=std::move(result);}
        }
        return best;
    }

    // Digital 45-degree lines alternate unit X/Y edges. Count their actual
    // reach as well as axial lines, independent of tile widths and end caps.
    inline int StraightReach(const std::vector<Point>& path)
    {
        if(path.empty())return 0;int result=0;
        const Point headings[8]={{1,0},{0,1},{-1,0},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};
        for(const auto h:headings)for(size_t i=1;i<path.size();++i) {
            const int x=path[i].first-path[0].first,y=path[i].second-path[0].second;
            const int stepX=path[i].first-path[i-1].first,stepY=path[i].second-path[i-1].second;
            if(stepX*h.first+stepY*h.second<0 || std::abs(x*h.second-y*h.first)>(h.first && h.second?1:0))break;
            result=(std::max)(result,(std::max)(std::abs(x),std::abs(y)));
        }
        return result;
    }

    inline bool Inside(const std::vector<Point>& polygon,double x,double y)
    {
        bool inside=false;
        for(size_t i=0,j=polygon.size()-1;i<polygon.size();j=i++) {
            const auto a=polygon[i],b=polygon[j];
            if((a.second>y)!=(b.second>y) && x<(b.first-a.first)*(y-a.second)/double(b.second-a.second)+a.first)inside=!inside;
        }
        return inside;
    }

    // A bounded path between the same endpoints. A sideways return is normal
    // for a bay. A return needs a wide mouth and shoulder so that the cliff
    // TMP footprint does not erase it when the height contour is painted.
    inline std::vector<Point> Reroute(const std::vector<Point>& arc,uint32_t seed,bool back,int range=8)
    {
        if(arc.size()<6)return {};
        const auto a=arc.front(),b=arc.back();const int dx=b.first-a.first,dy=b.second-a.second;
        const bool horizontal=std::abs(dx)>=std::abs(dy);
        const int tx=horizontal?(dx>0?1:-1):0,ty=horizontal?0:(dy>0?1:-1),nx=-ty,ny=tx;
        const int u=dx*tx+dy*ty,v=dx*nx+dy*ny;if(u<4)return {};
        if(range<2)return {};
        const int minimum=(std::max)(2,back?range*3/4:range/2);
        const int sign=(seed&1)?1:-1,depth=sign*(minimum+int((seed>>3)%(range-minimum+1)));
        std::vector<Point> result{a};std::set<Point> seen{a};bool legal=true;
        const auto walk=[&](int x,int y,int count) {
            for(int k=0;k<count && legal;++k) {
                const Point next{result.back().first+x,result.back().second+y};
                if(!seen.insert(next).second){legal=false;break;}
                int distance=1000;for(const auto p:arc)distance=(std::min)(distance,(std::max)(std::abs(p.first-next.first),std::abs(p.second-next.second)));
                if(distance>range){legal=false;break;}result.push_back(next);
            }
        };
        const auto walkTo=[&](int x,int y) {
            const int fromX=(result.back().first-a.first)*tx+(result.back().second-a.second)*ty;
            const int fromY=(result.back().first-a.first)*nx+(result.back().second-a.second)*ny;
            const int vx=x-fromX,vy=y-fromY;int px=fromX,py=fromY;
            while((px!=x || py!=y) && legal) {
                const int sx=(x>px)-(x<px),sy=(y>py)-(y<py);
                bool along=sx!=0;
                if(sx && sy) {
                    const int ex=std::abs((px+sx-fromX)*vy-(py-fromY)*vx);
                    const int ey=std::abs((px-fromX)*vy-(py+sy-fromY)*vx);
                    along=ex!=ey?ex<ey:(MapGenHills::Hash(px,py,seed)&1)!=0;
                }
                if(along){walk(sx*tx,sx*ty,1);px+=sx;}
                else {walk(sy*nx,sy*ny,1);py+=sy;}
            }
        };
        const int lead=u<8?1:2;
        walkTo(lead,0);
        if(back) {
            const int reverse=(std::min)(6,3+int((seed>>7)%4));
            walkTo(lead+1,depth/2);
            walkTo(lead-reverse,depth);
            walkTo((std::max)(lead+2,u*3/5),v/2+depth*3/4);
        } else {
            // A broad, continuously changing bend replaces repeated straight
            // spans separated by a one-cell sideways jog. Phase and skew vary
            // the large shape while unit-cell raster detail remains intact.
            const int samples=(std::max)(12,3*(u+std::abs(v)+std::abs(depth)));
            const int family=(seed>>10)%3;
            const double skew=((seed>>16)%61-30.0)/100.0;
            for(int i=1;i<samples && legal;++i) {
                const double t=static_cast<double>(i)/samples;
                double bend=family==1?std::sin(t*6.283185307179586)*0.85:std::sin(t*3.141592653589793);
                if(family==2)bend=std::pow((std::max)(0.0,bend),0.75);
                bend*=1+skew*(2*t-1);
                walkTo(static_cast<int>(std::lround(lead+(u-2*lead)*t)),
                    static_cast<int>(std::lround(v*t+depth*bend)));
            }
        }
        walkTo(u-lead,v);walkTo(u,v);
        return legal && result.back()==b?result:std::vector<Point>{};
    }

    inline std::vector<Point> OutsideRim(const std::set<Point>& cells,std::set<Point>* vertices = nullptr,
                                         bool requireSimple = false)
    {
        const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        std::map<Point,std::vector<std::pair<Point,int>>> edges;
        std::set<std::pair<Point,Point>> unused;
        for(const auto p:cells)for(int d=0;d<4;++d) {
            if(cells.count({p.first+dx[d],p.second+dy[d]}))continue;
            const Point corners[4]={{p.first,p.second},{p.first+1,p.second},{p.first+1,p.second+1},{p.first,p.second+1}};
            const auto a = corners[d], b = corners[(d+1)%4];
            if (requireSimple && edges.count(a)) return {};
            edges[a].emplace_back(b,d);
            unused.emplace(a,b);
            if (vertices) vertices->insert(a);
        }
        std::vector<Point> largest;
        int64_t largestArea = 0;
        while (!unused.empty()) {
            const auto start = unused.begin()->first;
            auto at = start;
            std::vector<Point> loop;
            int direction = -1;
            int64_t twiceArea = 0;
            do {
                const auto available = edges.find(at);
                if (available == edges.end()) break;
                int best = 4, nextDirection = -1;
                Point next{};
                for (const auto& step : available->second) {
                    if (!unused.count({at,step.first})) continue;
                    const int turn = direction < 0 ? 0 : (direction+5-step.second)%4;
                    if (turn >= best) continue;
                    best = turn;
                    nextDirection = step.second;
                    next = step.first;
                }
                if (nextDirection < 0) break;
                unused.erase({at,next});
                loop.push_back(at);
                twiceArea += int64_t(at.first)*next.second-int64_t(next.first)*at.second;
                direction = nextDirection;
                at = next;
            } while (at != start);
            if (at == start && twiceArea > largestArea) {
                largestArea = twiceArea;
                largest = std::move(loop);
            }
        }
        if (requireSimple && largest.size() != edges.size()) return {};
        return largest;
    }

    inline bool VaryCells(std::set<Point>& cells,uint32_t seed,int range=8,int editLength=20,int phase=-1,int phases=1,
                          const std::function<bool(Point,bool)>& canChange = {}, bool targetSustained = false)
    {
        if(cells.size()<20)return false;
        const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        std::set<Point> edgeVertices;
        // A proposed player crest can have internal holes. Follow its
        // exterior and let the height and starting-area proofs check the
        // full footprint. Callers that replace a whole outline require one
        // unambiguous loop.
        auto boundary = OutsideRim(cells,&edgeVertices,!targetSustained);
        if (boundary.size() < 8) return false;
        std::vector<std::pair<size_t,size_t>> spans;
        if (targetSustained) {
            std::rotate(boundary.begin(),boundary.begin()+seed%boundary.size(),boundary.end());
            MapGenPathStyle::ForEachSustainedDirection(boundary,false,[&](size_t first,size_t last,const auto&) {
                spans.emplace_back(first,last);
            });
            if (spans.empty()) return false;
        }
        const auto closedStyle=[&](std::vector<Point> path) {
            if(path.empty())return MapGenPathStyle::Stats{};
            const auto original=path;double reach=0;auto previous=path.back();
            for(size_t i=0;i<original.size() && reach<MapGenPathStyle::DirectionWindow;++i) {
                reach+=std::hypot(original[i].first-previous.first,original[i].second-previous.second);
                path.push_back(original[i]);previous=original[i];
            }
            return MapGenPathStyle::Analyze(path);
        };
        const auto beforeStyle=closedStyle(boundary);
        for(int attempt=0;attempt<8;++attempt) {
            const uint32_t rank=MapGenHills::Hash(attempt,static_cast<int>(cells.size()),seed);
            const int span=static_cast<int>(boundary.size())-6;
            const int first=phase<0?0:span*phase/phases,last=phase<0?span:span*(phase+1)/phases;
            int begin=first+rank%(std::max)(1,last-first), length=(std::min)(editLength,static_cast<int>(boundary.size())-begin-1);
            if (targetSustained) {
                // Try the detected reaches in a seeded order, switching
                // sides rather than adding noise along the same bearing.
                const auto& reach = spans[(seed+attempt/2)%spans.size()];
                begin = static_cast<int>(reach.first);
                length = (std::min)((std::max)(editLength,static_cast<int>(reach.second-reach.first)),
                    static_cast<int>(boundary.size())-begin-1);
            }
            std::vector<Point> arc(boundary.begin()+begin,boundary.begin()+begin+length+1);
            const auto choice = targetSustained ? (rank&~1u) | ((seed+attempt)&1u) : rank;
            const bool returnBend = rank%100<45 && (!targetSustained || attempt >= 4);
            const auto path=Reroute(arc,choice,returnBend,attempt<4?range:(std::min)(range,4));if(path.empty())continue;
            std::set<Point> reusable(arc.begin(),arc.end());bool clear=true;
            for(size_t k=1;k+1<path.size();++k)if(edgeVertices.count(path[k]) && !reusable.count(path[k]))clear=false;
            if(!clear)continue;
            std::vector<Point> proposedBoundary(boundary.begin(),boundary.begin()+begin);
            proposedBoundary.insert(proposedBoundary.end(),path.begin(),path.end());
            proposedBoundary.insert(proposedBoundary.end(),boundary.begin()+begin+length+1,boundary.end());
            const auto afterStyle=closedStyle(std::move(proposedBoundary));
            if(afterStyle.monotonous>beforeStyle.monotonous)continue;
            if(beforeStyle.monotonous>0 && afterStyle.monotonous==beforeStyle.monotonous
                && afterStyle.penalty>beforeStyle.penalty*.75-0.05)continue;
            auto polygon=arc;polygon.insert(polygon.end(),path.rbegin(),path.rend());
            int l=1000,t=1000,r=-1000,b=-1000;for(const auto p:polygon){l=(std::min)(l,p.first);r=(std::max)(r,p.first);t=(std::min)(t,p.second);b=(std::max)(b,p.second);}
            auto next=cells;
            for(int y=t;y<b && clear;++y)for(int x=l;x<r;++x)if(Inside(polygon,x+.5,y+.5)) {
                const Point at{x,y};
                const bool raise = !next.count(at);
                if (canChange && !canChange(at,raise)) { clear=false; break; }
                if (raise) next.insert(at);
                else next.erase(at);
            }
            if (!clear) continue;
            if(next.empty() || std::abs(static_cast<int>(next.size())-static_cast<int>(cells.size()))*100>static_cast<int>(cells.size())*15)continue;
            const auto support = [&](const std::set<Point>& surface,Point at) {
                int count = 0;
                for (int d=0;d<4;++d) count += surface.count({at.first+dx[d],at.second+dy[d]}) != 0;
                return count;
            };
            const bool supported = std::all_of(next.begin(),next.end(),[&](Point at) {
                return support(next,at) >= 2 || (targetSustained && cells.count(at) && support(cells,at) < 2);
            });
            if(!supported)continue;
            std::set<Point> remaining=next;std::vector<Point> queue{*remaining.begin()};remaining.erase(queue.front());
            for(size_t k=0;k<queue.size();++k)for(int d=0;d<4;++d){const Point at{queue[k].first+dx[d],queue[k].second+dy[d]};if(remaining.erase(at))queue.push_back(at);}
            if(!remaining.empty() || next==cells)continue;
            cells=std::move(next);return true;
        }
        return false;
    }
}
