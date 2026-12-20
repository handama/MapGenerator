"""Keep decorative cliffs in pairs, including the final walking check."""

from pathlib import Path


def apply(copies, read, change):
    key = Path("Gameplay.cpp")
    code = read(key.name)
    code = change(
        code,
        "    std::vector<Site> candidates;",
        """    const SymmetryStudy::Action transform(domain);
    std::vector<Site> candidates;""",
    )
    a = code.index("        if (clearance[i]>=minRadius)")
    b = code.index("    });", a)
    code = change(
        code,
        code[a:b],
        """        const auto q=transform.Map(p);
        if (!(p<q) || !domain.Contains(q) || cells[domain.Index(q)].elevation!=cells[i].elevation) return;
        const int radius=std::min(clearance[i],clearance[domain.Index(q)]);
        if (radius>=minRadius && std::max(std::abs(q.x-p.x),std::abs(q.y-p.y))>2*radius)
            candidates.push_back({p,radius,CoordinateHash(p.x,p.y,seed^0x4c414e44u)});
""",
    )
    code = change(code, "if (int(plots.size())>=target)", "if (int(plots.size())+2>target)")
    code = change(
        code,
        """        if (pit) ++pits;
        plots.push_back({site.at,site.radius,level,pit ? -4 : 4,site.rank});""",
        """        if (pit) pits+=2;
        // Prior plots form a union of orbits, so testing one centre
        // above also certifies clearance for its image.
        for (auto p : {site.at,transform.Map(site.at)})
            plots.push_back({p,site.radius,level,pit ? -4 : 4,site.rank});""",
    )
    a = code.index("    for (std::size_t k=0;k<plots.size();++k)")
    b = code.index("        const auto& plot=plots[k];", a)
    code = change(
        code,
        code[a:b],
        """    using Changes=std::vector<std::tuple<Point,MapCell,int>>;
    struct Draft {
        Changes edits;
        std::size_t pieces{};
        int interior{};
        std::string reason;
    };
    const auto prepare=[&](std::size_t k,Draft& draft) {
""",
    )
    mark = "        contours=DescribeRegionLevels(regions,map);"
    code = change(
        code,
        mark,
        """        if (k%2) regions[1].rims=SymmetryStudy::Action(map).Images(regions[1].rims);
"""
        + mark,
    )
    a = code.index("        log<<k")
    b = code.index("        std::optional<PavingPlan>", a)
    code = change(code, code[a:b], "")
    a = code.index("        } catch (const std::runtime_error& e)", code.index("    const auto prepare="))
    b = code.index("        bool fits=", a)
    code = change(
        code,
        code[a:b],
        """        } catch (const std::runtime_error& e) {
            draft.reason=e.what();
            return;
        }
        auto& edits=draft.edits;
        auto& interior=draft.interior;
""",
    )
    a = code.index("        Point first{side*2,side*2}")
    b = code.index("        for (int y=1;y<map.Extent();++y)", code.index("        const Point pivot", a))
    code = change(
        code,
        code[a:b],
        """        // A shared guide pivot avoids introducing a translation from
        // independently rounded art bounds with unequal overhangs.
        const auto pivot=middle;
""",
    )
    a = code.index("        log<<", code.index("        const auto pivot=middle;"))
    b = code.index("\n}\n\nstd::size_t PlayableMap::PlaceDetails", a)
    code = change(
        code,
        code[a:b],
        r"""        draft.pieces=result->placements.size();
        if (!fits || interior<4) draft.reason=fits ? "insufficient interior" : "outside plot";
    };
    for (std::size_t k=0;k<plots.size();k+=2) {
        std::array<Draft,2> pair{};
        std::vector<Point> removed;
        bool ok=true;
        for (std::size_t side=0;side<2;++side) {
            auto& draft=pair[side];
            prepare(k+side,draft);
            ok&=draft.reason.empty();
            for (const auto& [p,c,z] : draft.edits) if (z!=plots[k+side].level) removed.push_back(p);
        }
        const bool accepted=ok && traffic.TryRemove(removed);
        for (std::size_t side=0;side<2;++side) {
            const auto id=k+side;
            const auto& f=plots[id];
            const auto& part=pair[side];
            log<<id<<'\t'<<f.center.x<<'\t'<<f.center.y<<'\t'<<f.radius<<'\t'<<f.level<<'\t'
               <<f.rise<<'\t'<<f.seed<<'\t'<<part.pieces<<'\t'<<part.interior<<'\t';
            if (!accepted) {
                log<<(part.reason.empty() ? (ok ? "cut off existing ground" : "peer rejected") : part.reason)<<'\n';
                continue;
            }
            for (const auto& [p,c,z] : part.edits) {
                const auto i=world.domain.Index(p);
                world.cells[i]=c;
                world.walkable[i]=z;
                world.Reserve(p);
                frames<<id<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<c.tile<<'\t'<<int(c.subTile)<<'\t'
                    <<int(c.elevation)<<'\t'<<int(c.slope)<<'\t'<<z<<'\n';
            }
            log<<"committed\n";
        }
    }""",
    )
    copies[key] = code
