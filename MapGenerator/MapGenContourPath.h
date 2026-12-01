#pragma once
#include "MapGenHillSurface.h"
#include "MapGenCliffDetails.h"
#include "MapGenLandformOutline.h"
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

    inline int RimOutward(Point a, Point b)
    {
        return b.first > a.first ? 0 : b.second > a.second ? 1 : b.first < a.first ? 2 : 3;
    }

    inline Point RimLandCell(Point corner, int outward)
    {
        constexpr Point land[] = {{0,0},{-1,0},{-1,-1},{0,-1}};
        return {corner.first + land[outward].first, corner.second + land[outward].second};
    }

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
    inline std::vector<Point> Reroute(const std::vector<Point>& arc,uint32_t seed,bool back,int range=8,
                                      bool changeBearing=false)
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
        const int lead=u<8 || (changeBearing && u<12) ? 1 : 2;
        if (changeBearing) {
            if (u < 9) return {};
            const auto chord = [&](int at) { return v * at / u; };
            // Give the new bearing room to continue across the shoulder.
            // A broad middle with uneven entry and exit lengths survives
            // rasterizing without putting both bends on the same row.
            const int turn = (std::min)(u - 6, 4 + static_cast<int>((seed >> 7) % 3));
            const int shoulder = turn + (std::min)(u - turn - 4, 4 + static_cast<int>((seed >> 12) % 4));
            const int leave = std::clamp(shoulder + (u - shoulder) / 2, shoulder + 2, u - 2);
            walkTo(lead, chord(lead));
            walkTo(turn, chord(turn) + depth * 2 / 3);
            walkTo(shoulder, chord(shoulder) + depth);
            walkTo(leave, chord(leave) + depth * (5 + static_cast<int>((seed >> 21) % 3)) / 8);
        } else if(back && u >= 10 && range >= 6) {
            walkTo(lead,0);
            const int reverse=2+static_cast<int>((seed>>7)%5);
            const int tip=lead+1-reverse;
            // Keep the outward half of the bend separate from its return.
            // Dropping back inward too early rasterizes across the first leg.
            walkTo(lead+1,depth/3);
            walkTo(tip,2*depth/3);
            walkTo(tip,depth);
            walkTo(lead+1,depth);
            walkTo(lead+1,depth-sign);
            walkTo((std::max)(lead+2,u*3/5),v/2+depth*3/4);
        } else if (back) {
            walkTo(lead,0);
            const int reverse = 3+static_cast<int>((seed>>7)%4);
            walkTo(lead+1,depth/2);
            walkTo(lead-reverse,depth);
            walkTo((std::max)(lead+2,u*3/5),v/2+depth*3/4);
        } else {
            walkTo(lead,0);
            // A broad, continuously changing bend replaces repeated straight
            // spans separated by a one-cell sideways jog. Phase and skew vary
            // the large shape while unit-cell raster detail remains intact.
            const int samples=(std::max)(12,3*(u+std::abs(v)+std::abs(depth)));
            const int family=(seed>>10)%3;
            const double skew=((seed>>16)%61-30.0)/100.0;
            const MapGenLandformOutline::BankProfile profile(seed);
            for(int i=1;i<samples && legal;++i) {
                const double t=static_cast<double>(i)/samples;
                double bend;
                if (u < 14) {
                    bend = family==1 ? std::sin(t*6.283185307179586)*.85 : std::sin(t*3.141592653589793);
                    if (family==2) bend = std::pow((std::max)(0.0,bend),.75);
                    bend *= 1+skew*(2*t-1);
                } else bend = profile.At(t);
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

    // Refit a rim segment by toggling the area between its two paths.
    inline std::set<Point> ReplaceContourArc(const std::set<Point>& cells, const std::vector<Point>& arc,
        const std::vector<Point>& replacement, const std::function<bool(Point, bool)>& canChange,
        bool allowExistingTips, bool fitAvailableGround = false)
    {
        auto polygon = arc;
        polygon.insert(polygon.end(), replacement.rbegin(), replacement.rend());
        int left = polygon.front().first, right = left, top = polygon.front().second, bottom = top;
        for (const auto& p : polygon) {
            left = (std::min)(left, p.first);
            right = (std::max)(right, p.first);
            top = (std::min)(top, p.second);
            bottom = (std::max)(bottom, p.second);
        }
        auto next = cells;
        int changed = 0, reserved = 0;
        for (int y = top; y < bottom; ++y) for (int x = left; x < right; ++x) {
            if (!Inside(polygon, x + .5, y + .5)) continue;
            const Point at{x, y};
            const bool raise = !next.count(at);
            if (canChange && !canChange(at, raise)) {
                if (!fitAvailableGround) return {};
                ++reserved;
                continue;
            }
            ++changed;
            if (raise) next.insert(at);
            else next.erase(at);
        }
        const int size = static_cast<int>(cells.size());
        if (next.empty() || !changed || reserved * 3 > changed
            || std::abs(static_cast<int>(next.size()) - size) * 100 > size * 15)
            return {};
        constexpr Point adjacent[] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};
        const auto support = [&](const std::set<Point>& surface, Point at) {
            int count = 0;
            for (const auto& d : adjacent) count += surface.count({at.first + d.first, at.second + d.second}) != 0;
            return count;
        };
        for (const auto& at : next) {
            if (support(next, at) < 2 && !(allowExistingTips && cells.count(at) && support(cells, at) < 2))
                return {};
        }
        auto remaining = next;
        std::vector<Point> queue{*remaining.begin()};
        remaining.erase(queue.front());
        for (size_t i = 0; i < queue.size(); ++i) for (const auto& d : adjacent) {
            const Point at{queue[i].first + d.first, queue[i].second + d.second};
            if (remaining.erase(at)) queue.push_back(at);
        }
        if (!remaining.empty()) return {};
        return next;
    }

    struct CliffHeadingBends { int reaches = 0, paths = 0, shaped = 0, raster = 0, fitted = 0; };

    // Plan bends in the height mask while both sides of its rim are free.
    // Use one contour survey; subsequent edits can only claim separate arcs.
    inline CliffHeadingBends ShapeCliffHeadings(std::set<Point>& cells, uint32_t seed, size_t minimumArea,
        const std::function<bool(Point, bool)>& canChange, int turnLimit = 3, int proposalLimit = 0)
    {
        std::set<Point> vertices;
        auto rim = OutsideRim(cells, &vertices);
        if (rim.empty()) return {};
        std::rotate(rim.begin(), rim.begin() + seed % rim.size(), rim.end());
        auto reaches = MapGenPathStyle::CliffHeadingReaches(rim,true,true);
        std::vector<MapGenPathStyle::Detail::Point> outline(rim.begin(), rim.end());
        outline.push_back(outline.front());
        MapGenPathStyle::ForEachContourDirectionRun(outline, true, [&](size_t first, size_t last, double length) {
            if (length <= MapGenPathStyle::NativeCliffDirectionLimit) return;
            reaches.push_back({first, last, length});
        });
        if (reaches.empty()) return {};
        // The provisional player sites can seed more than one height
        // component. Refit the component that owns the surveyed rim;
        // other components keep their original cells and starting room.
        const Point inside = RimLandCell(rim.front(), RimOutward(rim[0], rim[1]));
        std::set<Point> crest{inside};
        std::vector<Point> pending{inside};
        for (size_t i = 0; i < pending.size(); ++i) {
            const auto [x,y] = pending[i];
            for (const Point at : {Point{x-1,y}, Point{x+1,y}, Point{x,y-1}, Point{x,y+1}})
                if (cells.count(at) && crest.insert(at).second) pending.push_back(at);
        }
        auto other = cells;
        for (const auto at : crest) other.erase(at);
        const auto eligible = [&](Point at, bool raise) {
            return !other.count(at) && (!canChange || canChange(at, raise));
        };
        const size_t count = rim.size(), area = crest.size();
        const size_t allowance = area / 10;
        const int maximumTurns = std::clamp(1+static_cast<int>(count / 155),1,turnLimit);
        std::vector<uint8_t> edited(count);
        CliffHeadingBends result{static_cast<int>(reaches.size())};
        int considered = 0;
        for (const auto& reach : reaches) {
            if (result.fitted >= maximumTurns) break;
            if (proposalLimit && considered++ == proposalLimit) break;
            const uint32_t salt = MapGenHills::Hash(rim[reach.first % count].first, rim[reach.first % count].second, seed);
            const size_t padding = reach.length < MapGenPathStyle::CliffHeadingMinimum ? 4 : 2;
            const auto start = (reach.first + count - padding) % count;
            const size_t segments = (std::min)(count - 1, std::clamp(reach.last - reach.first + 2 * padding,
                size_t{16}, static_cast<size_t>(25 + (salt >> 24) % 8)));
            std::vector<Point> arc;
            bool overlaps = false;
            for (size_t i = 0; i <= segments; ++i) {
                const auto at = (start + i) % count;
                overlaps |= edited[at] != 0;
                arc.push_back(rim[at]);
            }
            if (overlaps) continue;
            const std::set<Point> reusable(arc.begin(), arc.end());
            const int maximumDepth = reach.medium ? 6 + (salt >> 7) % 3 : 8 + (salt >> 7) % 4;
            const auto original = MapGenPathStyle::Analyze(arc, 14);
            for (int trial = 0; trial < 6; ++trial) {
                const auto rank = (MapGenHills::Hash(trial, maximumDepth, salt) & ~1u) | ((salt + trial) & 1u);
                const auto path = Reroute(arc, rank, false, maximumDepth - 3 * (trial / 2), true);
                if (path.empty() || std::any_of(path.begin() + 1, path.end() - 1, [&](Point at) {
                    return vertices.count(at) && !reusable.count(at);
                })) continue;
                ++result.paths;
                const auto changed = MapGenPathStyle::Analyze(path, 14);
                if (changed.lateral < original.lateral + .5) continue;
                if (reach.medium) {
                    // A short indentation can have more local turns and
                    // still put the rest of this reach on the same line.
                    const auto straightLength = [](const std::vector<Point>& candidate) {
                        double length = 0;
                        for (const auto& window : MapGenPathStyle::CliffHeadingReaches(candidate,false,true))
                            length += window.length;
                        return length;
                    };
                    if (straightLength(path) >= straightLength(arc)) continue;
                }
                ++result.shaped;
                auto next = ReplaceContourArc(crest, arc, path, eligible, true, true);
                result.raster += !next.empty();
                if (next.empty() || next.size() + other.size() < minimumArea || next.size() < area - allowance
                    || next.size() > area + allowance) continue;
                crest.swap(next);
                for (size_t i = 0; i <= segments; ++i) edited[(start + i) % count] = 1;
                vertices.insert(path.begin(), path.end());
                ++result.fitted;
                break;
            }
        }
        if (result.fitted) {
            crest.merge(other);
            cells.swap(crest);
        }
        return result;
    }

    inline bool VaryCells(std::set<Point>& cells,uint32_t seed)
    {
        if(cells.size()<20)return false;
        std::set<Point> edgeVertices;
        auto boundary = OutsideRim(cells,&edgeVertices,true);
        if (boundary.size() < 8) return false;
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
            const int begin = rank % span, length = (std::min)(20, static_cast<int>(boundary.size())-begin-1);
            std::vector<Point> arc(boundary.begin()+begin,boundary.begin()+begin+length+1);
            const auto path=Reroute(arc,rank,rank%100<45,attempt<4?8:4);if(path.empty())continue;
            std::set<Point> reusable(arc.begin(),arc.end());bool clear=true;
            for(size_t k=1;k+1<path.size();++k)if(edgeVertices.count(path[k]) && !reusable.count(path[k]))clear=false;
            if(!clear)continue;
            std::vector<Point> proposedBoundary(boundary.begin(),boundary.begin()+begin);
            proposedBoundary.insert(proposedBoundary.end(),path.begin(),path.end());
            proposedBoundary.insert(proposedBoundary.end(),boundary.begin()+begin+length+1,boundary.end());
            const auto afterStyle=closedStyle(std::move(proposedBoundary));
            if(afterStyle.monotonous>beforeStyle.monotonous)continue;
            if(beforeStyle.monotonous>0 && afterStyle.monotonous==beforeStyle.monotonous
                && afterStyle.penalty>beforeStyle.penalty*.75-0.05) continue;
            auto next = ReplaceContourArc(cells, arc, path, {}, false);
            if (next.empty()) continue;
            cells=std::move(next);return true;
        }
        return false;
    }
}
