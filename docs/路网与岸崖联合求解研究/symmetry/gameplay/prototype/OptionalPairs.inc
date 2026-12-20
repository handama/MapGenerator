        const auto optional=[&](const Candidate* s) {
            const auto id=s->ramp.contour;
            const auto quota=(contours[id].Edges().size()+49)/50;
            return s->ramp.shape->lanes<=PreferredRampWidth && !claims.byContour[id].empty() &&
                claims.byContour[id].size()<quota;
        };
        if (connectivity>51) for (const auto& [a,b] : links)
            if (optional(a) && optional(b)) offer(a,b,false);
        // Apply the production density cap to whole orbits. Never keep an
        // unpaired final approach when the original count would be odd.
        const auto densityLimit=2*plan.ramps.size()/3;
        const auto optionalLimit=densityLimit>requiredCount ? densityLimit-requiredCount : 0;
        const auto available=(optionalLimit*(connectivity-51)+48)/49;
        plan.ramps.resize(requiredCount+available-available%2);
