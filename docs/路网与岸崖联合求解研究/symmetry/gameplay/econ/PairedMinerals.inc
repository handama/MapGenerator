        // Each side keeps its native walkable shelf and its own elevation.
        // Compute the clearance completely before comparing an orbit.
        for (std::size_t k=0;k<queue.size();++k) {
            const auto p=queue[k];
            const auto i=domain.Index(p);
            for (int d=0;d<8;++d) {
                const auto q=p+GridStep(d);
                if (!open(q,district[i],cells[i].elevation)) continue;
                auto& gap=clearance[domain.Index(q)];
                if (gap) continue;
                gap=clearance[i]+1;
                queue.push_back(q);
            }
        }
        std::vector<unsigned> sharing(participants);
        std::vector<Origin> poses(participants);
        std::vector<Point> offsets;
        if (island) {
            // INSERT_RELAY_ISLAND
        } else {
            const int wildRadius=int(std::sqrt(area))+14;
            const int desired=home ? int(std::sqrt(area)) : wildRadius;
            CommonGems shared;
            std::vector<std::optional<Point>> centers(participants);
            std::vector<int> available(cohort);
            using Rank=std::tuple<int,bool,int,int,int,std::uint32_t>;
            std::vector<Rank> best(cohort);
            for (Point p : queue) {
                const auto i=domain.Index(p);
                const int a=district[i];
                if (a<0 || a>=cohort) continue;
                const int b=mate(a);
                const Point q=action.Map(p);
                const auto j=domain.Index(q);
                const int gap=std::min(clearance[i],clearance[j]);
                if (!gap) continue;
                ++available[a];
                const int left=distance[a][i],right=distance[b][j];
                const int imbalance=std::abs(left-right);
                const int near=std::abs(left-desired),far=std::abs(right-desired);
                const Rank rank{std::min(radius+1,gap),cells[i].elevation==cells[j].elevation,
                    -std::max({near,far,imbalance}),-imbalance,-near-far,CoordinateHash(p.x,p.y,salt)};
                if (!centers[a] || rank>best[a]) {
                    centers[a]=p;
                    centers[b]=q;
                    best[a]=rank;
                }
                if (!contest || gap<2) continue;
                // A group is eligible only when both copies qualify independently.
                // Keep complete nearest sets, including third-party contenders.
                CommonGems l,r;
                l.Consider(a,p,i,distance,wildRadius);
                r.Consider(b,q,j,distance,wildRadius);
                if (l.offers.empty() || r.offers.empty()) continue;
                const auto& [m,ls]=*l.offers.begin();
                const auto& [other,rs]=*r.offers.begin();
                if (mirrorMask(m)!=other || ((m&other) && m!=other)) continue;
                const int spread=ls[a]->spread+rs[b]->spread;
                const int approach=ls[a]->approach+rs[b]->approach;
                const CommonGems::Offer joint{spread,approach,p};
                auto& chosen=shared.offers[m][a];
                if (chosen && *chosen<=joint) continue;
                chosen=joint;
                shared.offers[other][b]=CommonGems::Offer{spread,approach,q};
            }
            if (contest) {
                const int prior=std::ranges::count_if(fields,[](const auto& f){return !f.home && f.players==1u;});
                sharing=shared.Match(centers,MaximumWildFields-prior);
                if (std::ranges::none_of(sharing,[](unsigned mask){return mask!=0;})) return 0;
            }
            for (int a=0;a<cohort;++a) {
                const int b=mate(a);
                if (!centers[a] || !centers[b]) return 0;
                const Point p=*centers[a],q=*centers[b];
                if (q!=action.Map(p) || sharing[b]!=mirrorMask(sharing[a]))
                    throw std::runtime_error("non-equivariant shared gem group");
                const auto delta=p-objects.starts[a].at;
                const int d=std::abs(delta.x)>std::abs(delta.y) ? (delta.x>0 ? 1 : 3) : (delta.y>0 ? 2 : 0);
                const auto u=Direction[d],v=Direction[(d+1)%4];
                poses[a]={p,u,v};
                // Reflections reverse handedness. Recomputing a right-handed
                // frame on the other side would displace the asymmetric fringe.
                poses[b]={q,action.Map(p+u)-q,action.Map(p+v)-q};
                const auto i=domain.Index(p),j=domain.Index(q);
                seats<<fields.size()<<'\t'<<home<<'\t'<<(gems ? "gems" : "ore")<<'\t'<<contest<<'\t'
                     <<a<<'\t'<<b<<'\t'<<available[a]<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<q.x<<'\t'<<q.y
                     <<'\t'<<std::min(clearance[i],clearance[j])<<'\t'<<distance[a][i]<<'\t'<<distance[b][j]
                     <<'\t'<<sharing[a]<<'\n';
            }
            // INSERT_PRIVATE_GROWTH
        }
