#pragma once
#include "MapGenHillSurface.h"
#include "MapGenCliffDetails.h"
#include "MapGenLandformOutline.h"
#include "MapGenMacroContour.h"
#include "MapGenPathStyle.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <optional>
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

    struct RimEdge {
        Point corner;
        int outward;
        bool operator==(const RimEdge& other) const { return corner == other.corner && outward == other.outward; }
    };

    inline RimEdge CliffRimEdge(Point land,int outward)
    {
        constexpr Point corners[]{{0,0},{1,0},{1,1},{0,1}};
        const auto [x,y] = corners[outward];
        return {{land.first+x,land.second+y},outward};
    }

    template<class OnRim>
    std::optional<RimEdge> NextCliffRimEdge(RimEdge edge,bool reverse,const OnRim& onRim)
    {
        constexpr Point forward[]{{1,0},{0,1},{-1,0},{0,-1}};
        const auto [cx,cy] = edge.corner;
        const auto [ex,ey] = forward[edge.outward];
        // At a diagonal contact keep the original high side instead of
        // jumping from one terrace rim to the other.
        for (int turn : reverse ? std::array{3,0,1} : std::array{1,0,3}) {
            const int direction = (edge.outward+turn)&3;
            const auto [dx,dy] = forward[direction];
            const RimEdge next{reverse ? Point{cx-dx,cy-dy} : Point{cx+ex,cy+ey},direction};
            if (onRim(next)) return next;
        }
        return {};
    }

    template<class OnRim>
    std::optional<RimEdge> ProjectCliffPortToRim(Point terminal,int outward,const OnRim& onRim)
    {
        // Project a native wing to the original rim with the same low side.
        constexpr int reach = 4;
        for (int distance=0;distance<=reach;++distance) for (int dx=-distance;dx<=distance;++dx) {
            const int dy = distance-std::abs(dx);
            auto edge = CliffRimEdge({terminal.first+dx,terminal.second-dy},outward);
            if (onRim(edge)) return edge;
            if (!dy) continue;
            edge = CliffRimEdge({terminal.first+dx,terminal.second+dy},outward);
            if (onRim(edge)) return edge;
        }
        // A farther projection follows the wing's own high side only.
        constexpr Point outside[]{{0,-1},{1,0},{0,1},{-1,0}};
        const auto [nx,ny] = outside[outward];
        constexpr int wideWingReach = 8;
        for (int step=reach+1;step<=wideWingReach;++step) {
            const auto edge = CliffRimEdge({terminal.first-nx*step,terminal.second-ny*step},outward);
            if (onRim(edge)) return edge;
        }
        return {};
    }

    template<class OnRim>
    bool RampCutsRimArc(RimEdge start,RimEdge finish,Point crest,
        bool reverse,int maximumLength,const OnRim& onRim)
    {
        if (start == finish) return false;
        bool containsCrest = false;
        auto edge = start;
        for (int step = 0; step <= maximumLength; ++step) {
            containsCrest |= RimLandCell(edge.corner,edge.outward) == crest;
            if (edge == finish) return containsCrest;
            const auto next = NextCliffRimEdge(edge,reverse,onRim);
            if (!next || *next == start) break;
            edge = *next;
        }
        return false;
    }

    template<class Elevation>
    bool RampTerminalsTooCloseOnRim(Point first,int firstOutward,Point last,int lastOutward,
        int crestLevel,int minimumSpacing,const Elevation& elevation)
    {
        constexpr Point outside[]{{0,-1},{1,0},{0,1},{-1,0}};
        const auto onRim = [&](RimEdge edge) {
            const auto [x,y] = RimLandCell(edge.corner,edge.outward);
            const auto [dx,dy] = outside[edge.outward];
            return elevation({x,y}) == crestLevel && elevation({x+dx,y+dy}) == crestLevel-4;
        };
        const auto start = ProjectCliffPortToRim(first,firstOutward,onRim);
        const auto end = ProjectCliffPortToRim(last,lastOutward,onRim);
        if (!start || !end) return false;
        for (bool reverse : {false,true}) {
            auto edge = *start;
            for (int length=0;length<minimumSpacing;++length) {
                if (edge == *end) return true;
                const auto next = NextCliffRimEdge(edge,reverse,onRim);
                if (!next || *next == *start) break;
                edge = *next;
            }
        }
        return false;
    }

    inline std::vector<Point> LocalDetailPath(const std::vector<Point>& arc,uint32_t seed,double gain=1.)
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
            if (gain < 1. && std::any_of(result.begin(),result.end(),[&](Point p) {
                return std::none_of(arc.begin(),arc.end(),[&](Point old) {
                    return (std::max)(std::abs(p.first-old.first),std::abs(p.second-old.second))<=4.*gain;
                });
            })) continue;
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
                                      const MapGenLandformOutline::LocalVariation* variation=nullptr,double station=0.,double gain=1.)
    {
        if(arc.size()<6 || gain==0.)return {};
        if (!variation) range = static_cast<int>(std::lround(range * gain));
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
        const int lead=u<8 || (variation && u<12) ? 1 : 2;
        if (variation) {
            if (u < 9) return {};
            // The broad sweep changes the direction of the whole bank.
            // Independent shoulders change curvature within the sweep. Both
            // are measured in physical cells after projection onto the chord.
            // Taper at the two retained ends so their existing landings fit.
            const double length=std::hypot(u,v);
            const double phase=(seed%251)*.27;
            const double span=static_cast<double>(arc.size()-1);
            const double phaseAtStart=variation->At(station).phase;
            const double rate=(.69+((seed>>9)%23)*.01)*length/span;
            const double amplitude=(std::min)(4.8,std::abs(depth)*.70);
            const MapGenLandformOutline::BankProfile sweep(seed,gain);
            for(int along=1;along<u && legal;++along) {
                const double t=double(along)/u;
                const double room=std::clamp((std::min)(t,1.-t)*length/4.,0.,1.);
                const auto local=variation->At(station+t*span);
                const double shoulder=MapGenLandformOutline::BankShoulder(phase+(local.phase-phaseAtStart)*rate,seed);
                const double offset=local.gain*.45*depth*sweep.At(t)+amplitude*room*(local.amplitude*shoulder+.58*local.course);
                walkTo(along,static_cast<int>(std::lround(v*t+offset)));
            }
            walkTo(u,v);
            return legal && result.back()==b ? result : std::vector<Point>{};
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
            const MapGenLandformOutline::BankProfile profile(seed,gain);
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

    // Only cells inside the swept polygon can change. Equal four-neighbour
    // connectivity between all unchanged boundary cells of a crop therefore
    // preserves connectivity in the entire map. Count interior components as
    // well: an isolated pond or a detached high point has no boundary cells.
    // The one-cell halo keeps all changed cells strictly inside the crop.
    inline std::vector<int> RimConnectivity(const std::vector<uint8_t>& grid,int width,int height)
    {
        std::vector<int> labels(grid.size(),-1), queue, signature;
        std::array<int,2> interior{};
        for(int start=0;start<static_cast<int>(grid.size());++start) {
            if(labels[start]>=0) continue;
            int border=-1;
            queue.assign(1,start);
            labels[start]=start;
            for(size_t i=0;i<queue.size();++i) {
                const int at=queue[i], x=at%width, y=at/width;
                if(x==0 || x+1==width || y==0 || y+1==height)
                    border=border<0 ? at : (std::min)(at,border);
                const auto offer=[&](int peer) {
                    if(labels[peer]<0 && grid[peer]==grid[at]) {labels[peer]=start;queue.push_back(peer);}
                };
                if(x>0) offer(at-1);
                if(x+1<width) offer(at+1);
                if(y>0) offer(at-width);
                if(y+1<height) offer(at+width);
            }
            if(border<0) ++interior[grid[start]];
            for(const int at:queue) labels[at]=border<0 ? start : border;
        }
        for(int y=0;y<height;++y) for(int x=0;x<width;++x)
            if(!x || !y || x+1==width || y+1==height) signature.push_back(labels[x+y*width]);
        signature.insert(signature.end(),interior.begin(),interior.end());
        return signature;
    }

    inline bool ApplyRimArc(std::set<Point>& cells,const std::vector<Point>& arc,const std::vector<Point>& path,
        const std::function<bool(Point,bool)>& editable,size_t minimum,size_t maximum)
    {
        auto polygon=arc;
        polygon.insert(polygon.end(),path.rbegin(),path.rend());
        auto [left,top]=polygon.front();
        int right=left,bottom=top;
        for(const auto& p:polygon) {
            left=(std::min)(left,p.first); right=(std::max)(right,p.first);
            top=(std::min)(top,p.second); bottom=(std::max)(bottom,p.second);
        }
        const int width=right-left+2,height=bottom-top+2;
        --left; --top;
        std::vector<uint8_t> old(width*height);
        for(int i=0;i<width*height;++i) old[i]=cells.count({left+i%width,top+i/width})!=0;
        auto draft=old;
        int delta=0,blocked=0;
        std::vector<int> changed;
        for(int y=1;y+1<height;++y) for(int x=1;x+1<width;++x) {
            const Point p{left+x,top+y};
            if(!Inside(polygon,p.first+.5,p.second+.5)) continue;
            const int at=x+y*width;
            if(editable && !editable(p,!old[at])) {++blocked; continue;}
            draft[at]^=1; delta+=draft[at] ? 1 : -1;
            changed.push_back(at);
        }
        const auto size=static_cast<int>(cells.size())+delta;
        if(changed.empty() || 3*blocked>static_cast<int>(changed.size())
            || size<static_cast<int>(minimum) || size>static_cast<int>(maximum)) return false;
        for(const int at:changed) for(const int p:{at,at-1,at+1,at-width,at+width}) {
            if(!draft[p]) continue;
            // A halo cell can have support outside the crop. Compare lost
            // support there against the original live surface on all sides.
            const int x=left+p%width,y=top+p/width;
            int before=0,after=0;
            for(const Point d:{Point{0,-1},Point{1,0},Point{0,1},Point{-1,0}}) {
                const int px=x+d.first-left,py=y+d.second-top;
                if(px>=0 && px<width && py>=0 && py<height) {
                    before+=old[px+py*width]; after+=draft[px+py*width];
                } else if(cells.count({x+d.first,y+d.second})) {++before;++after;}
            }
            if(after<2 && (!old[p] || before>=2)) return false;
        }
        if(RimConnectivity(old,width,height)!=RimConnectivity(draft,width,height)) return false;
        for(const int i:changed) {
            Point p{left+i%width,top+i/width};
            if(draft[i]) cells.insert(p); else cells.erase(p);
        }
        return true;
    }

    // Fit an allocated rim before drawing native images. A survey of the
    // actual unit edges gives a station as well as a physical fit score.
    // Rounded XY can belong to another (close, parallel) side of a neck.
    // Keeping the station associates each offer with its own side.
    inline std::vector<MapGenPathStyle::CliffHeadingReach> RankedRimReaches(const std::vector<Point>& rim,
        MapGenMacroContour::FitLimits limits = {})
    {
        struct Site { size_t center; int span; double severity; };
        const int count=static_cast<int>(rim.size());
        const std::vector<MapGenMacroContour::Point> line(rim.begin(),rim.end());
        std::vector<Site> peaks(count,Site{0,0,0});
        MapGenMacroContour::SurveyStations(line,true,[&](double,double,int span,double severity,double station) {
            if(!MapGenMacroContour::PlausibleFit(severity,span)) return;
            const size_t center=static_cast<size_t>(std::lround(station))%count;
            if(severity>peaks[center].severity)
                peaks[center]={center,span,severity};
        },limits);
        std::sort(peaks.begin(),peaks.end(),[](const Site& a,const Site& b) {
            return a.severity!=b.severity ? a.severity>b.severity : a.center<b.center;
        });
        std::vector<MapGenPathStyle::CliffHeadingReach> reaches;
        std::vector<bool> claimed(count);
        for(const auto& site:peaks) {
            if(!site.severity) break;
            if(claimed[site.center]) continue;
            // A long elbow owns both arms in the ranking. Its raster edit
            // is centered at the shared pivot and leaves room for neighbours.
            const size_t span=(std::min)(size_t(count-1),size_t(std::clamp(site.span,16,32)));
            const size_t first=(site.center+count-span/2)%count;
            reaches.push_back({first,first+span,double(site.span),false});
            for(size_t i=0;i<=span/2;++i) claimed[(site.center+count-span/4+i)%count]=true;
        }
        return reaches;
    }

    // Plan bends in the height mask while both sides of its rim are free.
    // Use one contour survey; subsequent edits can only claim separate arcs.
    inline CliffHeadingBends ShapeCliffHeadings(std::set<Point>& cells, uint32_t seed, size_t minimumArea,
        const std::function<bool(Point, bool)>& canChange, int turnLimit = 12, int proposalLimit = 0,MapGenControls::WaveRange wave=1.)
    {
        if (wave.base == 0.) return {};
        std::set<Point> vertices;
        auto rim = OutsideRim(cells, &vertices);
        if (rim.empty()) return {};
        std::rotate(rim.begin(), rim.begin() + seed % rim.size(), rim.end());
        const MapGenMacroContour::FitLimits fitLimits(wave.detail);
        auto reaches = RankedRimReaches(rim,fitLimits);
        const size_t defectCount=reaches.size();
        const size_t count=rim.size();
        const MapGenLandformOutline::LocalVariation variation(seed,static_cast<double>(count),wave);
        // In an active part of the material field, the early height mask may
        // shape a run even if it had no defect. Calm parts do not compete for
        // this work. Off-grid starts and unequal intervals avoid placing the
        // same bend every ten or twenty cells. Measured defects go first.
        for(size_t pos=seed%19;count>=45 && pos<count;) {
            const auto roll=MapGenHills::Hash(static_cast<int>(pos),17,seed);
            size_t span=19+(roll>>9)%12;
            const auto a=variation.At(double(pos)),b=variation.At(pos+.6*span);
            if(a.Activity()>.65 && b.Activity()>.6) {
                // Keep an active belt within one continuous editable arc.
                // Two unrelated short replacements have four fixed ends and
                // commonly force a brief return to the original heading.
                if(variation.At(pos+span).Activity()>.62 && variation.At(pos+span+9).Activity()>.62)
                    span+=11+(roll>>22)%10;
                reaches.push_back({pos,pos+span,double(span),true});
            }
            pos+=17+(roll>>17)%20;
        }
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
        const size_t area = crest.size();
        MapGenMacroContour::NativeChain liveRim;
        liveRim.closed=true;
        liveRim.points.assign(rim.begin(),rim.end());
        const size_t allowance = area / 10;
        const int maximumTurns = std::clamp(1+static_cast<int>(count / 32),1,turnLimit);
        std::vector<uint8_t> edited(count);
        CliffHeadingBends result{static_cast<int>(reaches.size())};
        int considered = 0;
        for (size_t n=0;n<reaches.size();++n) {
            const auto& reach=reaches[n];
            const bool optional=n>=defectCount;
            if (result.fitted >= maximumTurns) break;
            if (proposalLimit && considered++ == proposalLimit) break;
            const uint32_t salt = MapGenHills::Hash(rim[reach.first % count].first, rim[reach.first % count].second, seed);
            const double gain = variation.At(static_cast<double>(reach.first)).gain;
            // The local wave bounds deformation. Measured defects always get
            // their attempt. Optional reaches already passed the activity test.
            const size_t padding = reach.length < MapGenPathStyle::CliffHeadingMinimum ? 4 : 2;
            const auto start = (reach.first + count - padding) % count;
            const size_t maxSpan=optional ? reach.last-reach.first+2*padding : 25+(salt>>24)%8;
            const size_t segments = (std::min)(count - 1, std::clamp(reach.last - reach.first + 2 * padding,
                size_t{16}, maxSpan));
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
            const std::vector<MapGenMacroContour::Point> oldLine(arc.begin(),arc.end());
            const auto location=MapGenMacroContour::Locate(liveRim,oldLine);
            if(location.first<0) continue;
            const auto shoulders=MapGenMacroContour::Context(liveRim,location,(std::max)(40.,reach.length));
            const auto center=arc[arc.size()/2];
            const auto riskOf=[&](const std::vector<Point>& candidate) {
                const std::vector<MapGenMacroContour::Point> line(candidate.begin(),candidate.end());
                return MapGenMacroContour::MeasureEdit(shoulders,line,center,fitLimits);
            };
            const auto original=riskOf(arc);
            for (int trial = 0; trial < (optional ? 2 : 6); ++trial) {
                const auto rank = (MapGenHills::Hash(trial, maximumDepth, salt) & ~1u) | ((salt + trial) & 1u);
                const auto path = Reroute(arc, rank, false, maximumDepth - 3 * (trial / 2), &variation, static_cast<double>(start),gain);
                if (path.empty() || std::any_of(path.begin() + 1, path.end() - 1, [&](Point at) {
                    return vertices.count(at) && !reusable.count(at);
                })) continue;
                ++result.paths;
                const auto changed=riskOf(path);
                if (original.peak>0. && !changed.Improves(original)) continue;
                if (original.peak==0. && (!optional || changed.peak>0.)) continue;
                ++result.shaped;
                const size_t minimum=(std::max)(area-allowance,minimumArea-(std::min)(other.size(),minimumArea));
                if(!ApplyRimArc(crest,arc,path,eligible,minimum,area+allowance)) continue;
                MapGenMacroContour::Replace(liveRim,location,{path.begin(),path.end()});
                ++result.raster;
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

    inline bool VaryCells(std::set<Point>& cells,uint32_t seed,double gain=1.)
    {
        if(cells.size()<20 || !MapGenLandformOutline::WaveSite(seed,gain))return false;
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
            const auto path=Reroute(arc,rank,rank%100<45,attempt<4?8:4,nullptr,0.,gain);if(path.empty())continue;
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
