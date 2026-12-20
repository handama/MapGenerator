    // A fork with space for its fixed image still needs a way out.
    bool CanDepart(Point p,Point u) const {
        for (int i=0;i<CliffRules::Trail().directions;++i)
            if (Forward(p,u,GridStep(i))) return true;
        return false;
    }
    bool CanBranch(const PathGraph& paths) const {
        return std::ranges::any_of(Forks(paths),[&](const auto& f){return CanDepart(f.Start(),f.step);});
    }
