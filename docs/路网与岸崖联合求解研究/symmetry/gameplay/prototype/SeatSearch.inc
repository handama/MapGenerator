            std::ranges::stable_sort(fewest,{},[&](const Candidate* a){
                return error(a,partners.at(a).front());
            });
            for (auto a : fewest) {
                for (auto b : partners.at(a)) {
                    if (!offer(a,b,true)) continue;
                    auto next=selected;
                    next.Join(a->upperRegion,a->lowerRegion);
                    next.Join(b->upperRegion,b->lowerRegion);
                    if (self(self,std::move(next))) return true;
                    release();
                    release();
                    if (remaining<0 || bestCount<=unavoidable) break;
                }
                if (remaining<0 || bestCount<=unavoidable) break;
            }
