            if (pairedLakes) {
                // The helper used by the normal planner declares each
                // water owner, relief support, shore and transition. Keep
                // the pair provisional until both declarations succeed.
                auto draft=water;
                auto surfaces=relief;
                auto banks=originalBanks;
                const auto other=imageOf(island);
                const auto upper=imageOf(high);
                if (RegionArea(map,other)!=survey.area || RegionArea(map,upper)!=survey.raised)
                    throw std::runtime_error("mapped lake island clipped by domain");
                const auto reserve=[&](std::size_t host,const Spans& base,const Spans& raised) {
                    if (const auto why=AddIsland(map,draft,rules,surfaces,banks,host,base,raised,budget,raisedBudget/2))
                        throw std::runtime_error("paired lake island "+std::to_string(host+1)+" rejected: "+why+
                            " area="+std::to_string(survey.area)+" budget="+std::to_string(budget));
                };
                reserve(id,island,high);
                reserve(1,other,upper);
                auto twin=survey;
                twin.host=2;
                twin.center=islandAction.Map(at);
                if (islandAction.op=='M' || islandAction.op=='V') std::swap(twin.width,twin.height);
                draft.islandSurvey.push_back(survey);
                draft.islandSurvey.push_back(twin);
                water=std::move(draft);
                relief=std::move(surfaces);
                originalBanks=std::move(banks);
                budget-=survey.area;
                raisedBudget-=2*survey.raised;
                room=Difference(room,island);
                continue;
            }
