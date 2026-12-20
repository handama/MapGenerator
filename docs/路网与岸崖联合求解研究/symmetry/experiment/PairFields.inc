        // Place each fixed-price private field where both sides can host the
        // entire deposit. The growth mask and the pillar count are immutable.
        if (privateFields && (participants==2 || participants==4) && !home && !contest) {
            struct Seat {
                Origin pose;
                int approach,radial,clearance;
            };
            std::vector<std::vector<Seat>> choices(participants);
            for (Point p : queue) {
                const auto i=domain.Index(p);
                const int a=district[i]-first;
                const auto delta=p-objects.starts[a].at;
                const int facing=std::abs(delta.x)>std::abs(delta.y) ? (delta.x>0 ? 1 : 3) : (delta.y>0 ? 2 : 0);
                const Origin pose{p,Direction[facing],Direction[(facing+1)%4]};
                int approach=NoRoute;
                bool legal=true;
                for (int n=0;n<price.count;++n) {
                    const auto q=pose(offsets[n]);
                    if (!open(q,first+a,cells[i].elevation)) { legal=false; break; }
                    if (std::ranges::find(price.pillars,offsets[n])!=price.pillars.end()) {
                        if (core(q,objects.starts[a].at,2)) { legal=false; break; }
                    } else approach=std::min(approach,distance[a][domain.Index(q)]);
                }
                if (legal && approach<NoRoute)
                    choices[a].push_back({pose,approach,std::abs(distance[a][i]-wildRadius),clearance[i]});
            }
            const SymmetryStudy::Action action(domain);
            using Loss=std::tuple<int,int,int,int,int,int,Point,Point>;
            for (int left=0;left<participants/2;++left) {
                const int right=left+participants/2;
                std::optional<Loss> selection;
                for (const auto& a : choices[left]) {
                    const auto target=action.Map(a.pose.p);
                    for (const auto& b : choices[right]) {
                        const auto delta=target-b.pose.p;
                        const int move=std::abs(delta.x)+std::abs(delta.y);
                        const int gap=std::abs(a.approach-b.approach);
                        const int worst=std::max({move,gap,a.radial,b.radial});
                        const Loss cost{worst,gap,a.radial+b.radial,move,-std::min(a.clearance,b.clearance),
                            a.approach+b.approach,a.pose.p,b.pose.p};
                        if (!selection || cost<*selection) {
                            selection=cost;
                            poses[left]=a.pose;
                            poses[right]=b.pose;
                        }
                    }
                }
                if (!selection) throw std::runtime_error("no priced private field retained");
                if (!stages.empty()) {
                    const bool firstRecord=!std::filesystem::exists(stages/"joint-fields.tsv");
                    std::ofstream log(stages/"joint-fields.tsv",std::ios::app);
                    if (firstRecord) log<<"material\tvalue\tcandidates-a\tcandidates-b\twalk-gap\tgeometry\tworst\n";
                    log<<(gems ? "gems" : "ore")<<'\t'<<price.value<<'\t'<<choices[left].size()<<'\t'
                       <<choices[right].size()<<'\t'<<std::get<1>(*selection)<<'\t'<<std::get<3>(*selection)
                       <<'\t'<<std::get<0>(*selection)<<'\n';
                }
            }
        }
