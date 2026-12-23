#pragma once
#include "TerrainRules/ScenarioRules.h"

#include <algorithm>
#include <map>
#include <set>
#include <vector>

namespace NewGenerator::MineralGeometry
{
inline int Squared(Point a,Point b)
{
    const auto d=a-b;
    return d.x*d.x+d.y*d.y;
}

// The price book proves a given number of pillars can be paid for.
// Their final positions belong to the complete field, not the first
// few growth rings. Equal local losses make a move price-neutral.
void Distribute(auto& field,const auto& allowed)
{
    if (field.pillars.empty()) return;
    std::set<Point> body(field.ore.begin(),field.ore.end());
    body.insert(field.pillars.begin(),field.pillars.end());
    struct Site { int price,gaps; };
    std::map<Point,Site> sites;
    std::vector<Point> interior;
    for (Point p:body) {
        int price=MapGenOre::SmoothData(9);
        for (int d=0;d<8;++d) {
            const auto q=p+GridStep(d);
            if (!body.contains(q)) { price=0; break; }
            int count=1;
            for (int k=0;k<8;++k) count+=body.contains(q+GridStep(k));
            price+=MapGenOre::SmoothData(count)-MapGenOre::SmoothData(count-1);
        }
        if (price) {
            interior.push_back(p);
            if (allowed(p)) {
                int gaps=0;
                for (int y=-2;y<=2;++y) for (int x=-2;x<=2;++x)
                    if (std::max(std::abs(x),std::abs(y))==2) gaps+=!body.contains(p+Point{x,y});
                sites.emplace(p,Site{price,gaps});
            }
        }
    }
    auto rods=field.pillars;
    const auto clear=[&](Point p,std::size_t k) {
        for (std::size_t j=0;j<rods.size();++j)
            if (j!=k && Squared(p,rods[j])<9) return false;
        return true;
    };
    for (std::size_t k=1;k<rods.size();++k) {
        int farthest=0;
        for (auto [p,site]:sites) {
            if (site.price!=sites.at(rods[k]).price || !clear(p,k)) continue;
            int d=Squared(p,rods[0]);
            for (std::size_t j=1;j<k;++j) d=std::min(d,Squared(p,rods[j]));
            if (d>farthest) { rods[k]=p; farthest=d; }
        }
    }
    // Lloyd relaxation on the discrete interior. Each move must
    // reduce its cluster energy. Like the original generator, give
    // incomplete second rings a small penalty (.08 per missing cell).
    // Charge the penalty per site, independent of the Voronoi assignment.
    const auto weight=std::int64_t(interior.size()/rods.size());
    bool moved;
    do {
        struct Cell { int x=0,y=0,n=0; };
        std::vector<Cell> clusters(rods.size());
        for (Point p:interior) {
            auto nearest=std::ranges::min_element(rods,{},[&](Point q){return Squared(p,q);});
            auto& c=clusters[nearest-rods.begin()];
            c.x+=p.x; c.y+=p.y; ++c.n;
        }
        moved=false;
        for (std::size_t k=0;k<rods.size();++k) {
            const auto c=clusters[k];
            const auto score=[&](Point p) {
                const std::int64_t dx=p.x*c.n-c.x,dy=p.y*c.n-c.y;
                return 25*(dx*dx+dy*dy)+2*weight*c.n*sites.at(p).gaps;
            };
            for (auto [p,site]:sites) if (site.price==sites.at(rods[k]).price &&
                score(p)<score(rods[k]) && clear(p,k)) {
                rods[k]=p;
                moved=true;
            }
        }
    } while (moved);
    field.pillars=std::move(rods);
    for (Point p:field.pillars) body.erase(p);
    field.ore.assign(body.begin(),body.end());
}

// All touching lots share the game's smoothing kernel. Use a common
// ledger for the contact band and pay for it from the outside edges of
// the same lots. Field identity, access, anchors and credits stay intact.
struct Contacts {
    std::map<Point,int> lots;
    std::set<Point> fixed;
    int Owner(Point p) const {
        auto it=lots.find(p);
        return it==lots.end() ? -1 : it->second;
    }
    int Count(Point p) const {
        int n=1;
        for (int d=0;d<8;++d) n+=lots.contains(p+GridStep(d));
        return n;
    }
    // Only a simple exterior point can be peeled. Its entire influence
    // must remain in the same account. A protected point can be a pillar,
    // a first-ring deposit, a seam or an anchor.
    int Discount(Point p,int id) const {
        if (fixed.contains(p) || Owner(p)!=id) return 0;
        int arms=0,links=0;
        for (int i=0;i<4;++i) if (Owner(p+Direction[i])==id) {
            ++arms;
            if (Owner(p+GridStep(i+4))==id && Owner(p+Direction[(i+1)%4])==id) ++links;
        }
        if (arms>=4 || arms-links!=1) return 0;
        int loss=MapGenOre::SmoothData(Count(p));
        for (int d=0;d<8;++d) {
            auto q=p+GridStep(d);
            const int other=Owner(q);
            if (other<0) continue;
            if (other!=id) return 0;
            const int n=Count(q);
            loss+=MapGenOre::SmoothData(n)-MapGenOre::SmoothData(n-1);
        }
        return loss;
    }
    // Two disjoint 3x3 edits have additive prices. Keep a moving
    // exterior front and close its residual price with independent cuts.
    bool Price(int id,const auto& field,int excess,std::vector<Point>& removed,
        std::vector<Point>& added,const auto& eligible) {
        std::vector<Point> edge=field.ore;
        std::ranges::sort(edge,std::greater<>(),[&](Point p){return Squared(p,field.center);});
        constexpr int maxLoss=MapGenOre::SmoothData(9)+8*2;
        while (excess>0) {
            std::vector<std::pair<Point,int>> cuts;
            for (auto p:edge) if (int loss=Discount(p,id);loss && loss<=excess) {
                cuts.emplace_back(p,loss);
                if (excess>3*maxLoss) break;
            }
            // Small smoothing credits can be less than the cheapest cut.
            // Move an exterior cell instead, charging only the difference.
            if (excess<=maxLoss) {
                for (auto p:edge) {
                    if (Owner(p)!=id) continue;
                    for (auto step:Direction) {
                        const auto q=p+step;
                        if (lots.contains(q) || fixed.contains(q) || !eligible(field,q)) continue;
                        bool clear=true;
                        for (int d=0;d<8;++d) {
                            const int other=Owner(q+GridStep(d));
                            if (other>=0 && other!=id) clear=false;
                        }
                        if (!clear) continue;
                        lots[q]=id;
                        const int gain=Discount(q,id);
                        if (gain) for (auto r:edge) if (Discount(r,id)==excess+gain) {
                            added.push_back(q);
                            removed.push_back(r);
                            lots.erase(r);
                            return true;
                        }
                        lots.erase(q);
                    }
                }
            }
            if (cuts.empty()) return false;
            const auto independent=[](Point a,Point b) {
                return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y))>2;
            };
            for (const auto& [p,a]:cuts) {
                if (a==excess) { removed.push_back(p); return true; }
                for (const auto& [q,b]:cuts) {
                    if (a+b>excess || !independent(p,q)) continue;
                    if (a+b==excess) { removed.insert(removed.end(),{p,q}); return true; }
                    for (const auto& [r,c]:cuts) if (a+b+c==excess && independent(p,r) && independent(q,r)) {
                        removed.insert(removed.end(),{p,q,r});
                        return true;
                    }
                }
            }
            const auto [p,value]=cuts.front();
            lots.erase(p);
            removed.push_back(p);
            excess-=value;
        }
        return excess==0;
    }

    void Join(auto& fields,const auto& eligible,auto& report) {
        for (int i=0;i<int(fields.size());++i) {
            const auto& f=fields[i];
            fixed.insert(f.center);
            for (Point p:f.ore) lots[p]=i;
            for (Point p:f.pillars) {
                fixed.insert(p);
                for (int d=0;d<8;++d) fixed.insert(p+GridStep(d));
            }
        }
        std::map<Point,int> fill;
        // A diagonal territory boundary reserves two successive rows
        // for eight-neighbour smoothing. The second row may belong to
        // the same account as the first. Price both as one contact.
        for (const auto& [p,id]:lots) {
            const auto& f=fields[id];
            if (!f.players || f.sharing) continue;
            for (int k=4;k<8;++k) {
                const Point step=GridStep(k),q=p+step;
                if (lots.contains(q) || fixed.contains(q) || !eligible(f,q)) continue;
                bool peer=false,clear=true;
                for (int j=0;j<8;++j) {
                    const int other=Owner(q+GridStep(j));
                    if (other<0 || other==id) continue;
                    if (!fields[other].players || fields[other].sharing) clear=false;
                    if (j<4) peer=true;
                }
                if (!peer || !clear) continue;
                for (Point r:{p+Point{step.x,0},p+Point{0,step.y}}) {
                    if (lots.contains(r) || fixed.contains(r) || !eligible(f,r)) continue;
                    bool safe=true;
                    for (int j=0;j<8;++j) {
                        const int other=Owner(r+GridStep(j));
                        if (other>=0 && other!=id && (j<4 || !fields[other].players || fields[other].sharing)) safe=false;
                    }
                    // A diagonal tip must keep its orthogonal support
                    // in the same lot. A neighbour may already own r
                    // in this simultaneous contact proposal.
                    if (!safe || (fill.contains(r) && fill.at(r)!=id) ||
                        (fill.contains(q) && fill.at(q)!=id)) continue;
                    fill.try_emplace(r,id);
                    fill.try_emplace(q,id);
                }
            }
        }
        std::vector<std::set<int>> adjacent(fields.size());
        for (const auto& [p,id]:lots) {
            const auto& f=fields[id];
            if (!f.players || f.sharing) continue;
            for (Point d:Direction) {
                const Point q=p+d;
                if (lots.contains(q) || fixed.contains(q) || fill.contains(q) || !eligible(f,q)) continue;
                bool valid=true;
                std::set<int> peers;
                for (int k=0;k<8;++k) {
                    const auto r=q+GridStep(k);
                    int other=Owner(r);
                    if (other<0 && fill.contains(r)) other=fill.at(r);
                    if (other<0 || other==id) continue;
                    const auto& g=fields[other];
                    if (!g.players || g.sharing) {valid=false; break;}
                    peers.insert(other);
                }
                if (!valid || peers.empty()) continue;
                // Only the narrow interface between pre-existing lobes.
                if (Owner(q+d)==-1 && std::ranges::none_of(Direction,[&](Point u) {
                    return peers.contains(Owner(q+u));
                })) continue;
                fill[q]=id;
            }
        }
        std::vector<std::vector<Point>> extra(fields.size()),removed(fields.size());
        for (auto [q,id]:fill) {
            // A lone tip is not a seam. Its neighbour can gain less than
            // the cheapest removable rim cell, blocking an entire strip
            // on the far side of the same field. Price only actual bands.
            bool band=false;
            for (int d=0;d<8;++d) band|=fill.contains(q+GridStep(d));
            if (!band) continue;
            for (int d=0;d<8;++d) {
                const int j=Owner(q+GridStep(d));
                if (j<0 || j==id) continue;
                adjacent[id].insert(j);
                adjacent[j].insert(id);
            }
            lots[q]=id;
            extra[id].push_back(q);
            fixed.insert(q);
            for (Point d:Direction) fixed.insert(q+d);
        }
        std::vector<bool> visited(fields.size());
        for (int i=0;i<int(fields.size());++i) {
            if (visited[i] || adjacent[i].empty()) continue;
            std::vector<int> component{i};
            visited[i]=true;
            for (std::size_t k=0;k<component.size();++k) for (int j:adjacent[component[k]])
                if (!visited[j]) { visited[j]=true; component.push_back(j); }
            bool priced=true;
            for (int j:component) {
                const auto& f=fields[j];
                // Neighbouring ore and gems share the smoothing kernel,
                // but each lot settles the difference at its own rate.
                int excess=-f.value/MineralPrice(f.gems);
                for (auto p:f.ore) excess+=MapGenOre::SmoothData(Count(p));
                for (auto p:extra[j]) excess+=MapGenOre::SmoothData(Count(p));
                priced=Price(j,f,excess,removed[j],extra[j],eligible) && priced;
            }
            for (int j:component) {
                if (report.is_open()) report<<j<<'\t'<<extra[j].size()<<'\t'<<removed[j].size()<<'\t'<<priced<<'\n';
                if (!priced) continue;
                auto& ore=fields[j].ore;
                std::erase_if(ore,[&](Point p){return std::ranges::find(removed[j],p)!=removed[j].end();});
                ore.insert(ore.end(),extra[j].begin(),extra[j].end());
            }
        }
    }
};
}
