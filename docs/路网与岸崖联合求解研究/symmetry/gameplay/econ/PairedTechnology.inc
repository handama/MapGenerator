    if (n!=2 && n!=4)
        throw std::runtime_error("paired technology study expects two or four players");
    const int cohort=n/2;
    const SymmetryStudy::Action action(domain);
    const auto mirrorMask=[&](unsigned mask) {
        const unsigned low=(1u<<cohort)-1;
        return ((mask&low)<<cohort)|(mask>>cohort);
    };
    // C2 = 2*anchor + (w-1,h-1). Apply the affine action to both
    // opposite corners so the translation is counted twice. A native
    // building is never rotated or shifted to a fractional cell.
    const auto peer=[&](const Site& site) -> std::optional<Point> {
        const auto& art=TechTypes[site.type];
        const Point extent{art.width-1,art.height-1};
        const Point p2=action.Map(site.at)+action.Map(site.at+extent)-extent;
        if (p2.x%2 || p2.y%2) return {};
        return Point{p2.x/2,p2.y/2};
    };
    const auto separate=[](const Site& a,const Site& b) {
        const auto& art=TechTypes[a.type];
        return std::abs(a.at.x-b.at.x)>=art.width+2 || std::abs(a.at.y-b.at.y)>=art.height+2;
    };
    const int slots=budget.largest+budget.bonus+int(!offshore.empty());
    std::map<unsigned,int> required;
    for (const auto& team : budget.teams) for (int a : team) {
        const auto mask=1u<<a;
        required[mask]=(slots+int(team.size())-1)/int(team.size());
        offers.try_emplace(mask);
    }
    for (auto& [mask,pool] : offers) std::ranges::sort(pool);
    struct Pair { Site *first,*second; };
    std::map<unsigned,std::vector<Pair>> pairs;
    std::vector<unsigned> priority;
    for (int a=0;a<cohort;++a) {
        const unsigned mask=1u<<a,other=mirrorMask(mask);
        if (required[mask]!=required[other])
            throw std::runtime_error("technology pair has unequal team quotas");
        priority.push_back(mask);
        auto& pool=pairs[mask];
        std::map<std::pair<std::size_t,Point>,Site*> index;
        for (auto& site : offers[other]) index.emplace(std::pair{site.type,site.at},&site);
        for (auto& l : offers[mask]) {
            const auto q=peer(l);
            if (!q) continue;
            const auto found=index.find(std::pair{l.type,*q});
            if (found==index.end()) continue;
            auto& r=*found->second;
            if (!separate(l,r)) continue;
            // Same combination order and joint cost on both sides make
            // the original score/slot/exclusivity DP select the same lots.
            const auto i=domain.Index(l.door),j=domain.Index(r.door);
            const int gap=std::abs(distance[a][i]-distance[a+cohort][j]);
            l.cost=r.cost=l.cost+r.cost+3*gap;
            pool.push_back({&l,&r});
        }
        std::ranges::sort(pool,[](const Pair& a,const Pair& b) { return *a.first<*b.first; });
    }
    std::ranges::sort(priority,{},[&](unsigned m){return std::pair{pairs.at(m).size(),m};});
    std::map<unsigned,std::vector<Lot>> lots;
    struct Anchor { unsigned mask; int index,label; };
    std::vector<Anchor> anchors;
    for (int round=0;round<slots;++round) for (auto mask : priority) {
        if (round>=required[mask] || int(lots[mask].size())!=round) continue;
        const auto& pool=pairs.at(mask);
        const auto it=std::ranges::find_if(pool,[&](const Pair& p) {
            return legal(*p.first) && legal(*p.second);
        });
        if (it==pool.end()) continue;
        const int label=2*int(anchors.size())+1;
        anchors.push_back({mask,round,label});
        hold(*it->first,label);
        hold(*it->second,label+1);
        lots[mask].push_back({it->first});
        lots[mirrorMask(mask)].push_back({it->second});
    }
    const auto containsCenter=[](const Site& first,const Site& option) {
        const auto& art=TechTypes[first.type];
        const Point c=first.at+Point{(art.width-1)/2,(art.height-1)/2};
        const auto& other=TechTypes[option.type];
        const auto d=c-option.at;
        return d.x>=0 && d.x<other.width && d.y>=0 && d.y<other.height;
    };
    for (const auto& [mask,index,label] : anchors) {
        auto& l=lots[mask][index];
        auto& r=lots[mirrorMask(mask)][index];
        std::array<bool,TechTypes.size()> seen{};
        seen[l.front()->type]=true;
        for (const auto& p : pairs.at(mask)) {
            if (seen[p.first->type] || !containsCenter(*l.front(),*p.first) ||
                !containsCenter(*r.front(),*p.second) || !legal(*p.first,label) || !legal(*p.second,label+1)) continue;
            l.push_back(p.first);
            r.push_back(p.second);
            hold(*p.first,label);
            hold(*p.second,label+1);
            seen[p.first->type]=true;
        }
    }
    // A budget can accept at most one shared or offshore objective. Its
    // centre and owner set must therefore be fixed under the involution.
    const auto fixedSite=[&](const Site& s) {
        return s.players==mirrorMask(s.players) && peer(s)==s.at && legal(s);
    };
    Lot contests;
    for (const auto& [mask,pool] : offers) {
        std::array<int,TechTypes.size()> candidates{},placed{};
        for (const auto& site : pool) {
            ++candidates[site.type];
            if (std::popcount(mask)>1 && !placed[site.type] && fixedSite(site)) {
                contests.push_back(&site);
                ++placed[site.type];
            }
        }
        for (const auto& plot : lots[mask]) for (auto site : plot) ++placed[site->type];
        for (std::size_t t=0;t<TechTypes.size();++t)
            catalog<<mask<<'\t'<<TechTypes[t].name<<'\t'<<candidates[t]<<'\t'<<placed[t]<<'\n';
    }
    std::ranges::sort(offshore);
    std::set<std::pair<unsigned,std::size_t>> offered;
    for (const auto& site : offshore) {
        const auto key=std::pair{site.players,site.type};
        if (offered.contains(key) || !fixedSite(site)) continue;
        contests.push_back(&site);
        offered.insert(key);
    }
    for (int a=0;a<n;++a) budget.players.push_back(Combinations(lots[1u<<a]));
    const Grant grant=budget.Allocate(contests,salt);
    if (grant.jobs.empty()) throw std::runtime_error("no symmetric technology grant at the original quota");
    for (const auto* s : grant.jobs) {
        const auto q=peer(*s);
        if (!q || std::ranges::none_of(grant.jobs,[&](const Site* other) {
            return other->type==s->type && other->players==mirrorMask(s->players) && other->at==*q;
        })) throw std::runtime_error("unpaired technology grant");
    }
