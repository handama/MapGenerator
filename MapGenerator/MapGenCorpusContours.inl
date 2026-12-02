// Included alongside the native contour walker. This read-only exporter is
// used by the offline corpus checker and never participates in map generation.
namespace {
    const char* CorpusKind(Kind kind) {
        switch (kind) {
        case Kind::Shore: return "shore";
        case Kind::Cliff: return "cliff";
        case Kind::WaterCliff: return "water_cliff";
        case Kind::Ramp: return "ramp";
        case Kind::WaterBridge: return "water_bridge";
        case Kind::Waterfall: return "waterfall";
        default: return nullptr;
        }
    }

    const char* CorpusDomain(Domain domain) {
        return domain == Domain::Cliff ? "cliff" : domain == Domain::Shore ? "shore" : "body";
    }

    void WriteCorpusPort(std::ostream& out, const Port& p) {
        out << '[' << p.dir << ',' << p.side << ',' << p.datum << ",\"" << CorpusDomain(p.domain) << "\"]";
    }
}

void WriteCorpusContours(std::ostream& out, const Snapshot& scene, const Audit& audited, bool snow)
{
    // Piece IDs in diagnostics index the original anchor-sorted list. Retain
    // that indexing so paired/multipart ramp lookup still uses native owners.
    // Reject a piece once if a physical error is assigned to it; a different
    // end of that same piece cannot contribute a possibly misleading turn.
    Audit legal;
    legal.pieces = audited.pieces;
    std::vector<bool> rejected(legal.pieces.size());
    std::map<std::string,int> diagnostics;
    std::set<XY> badGround;
    for (const auto& issue : audited.issues) {
        if (!issue.hard) continue;
        ++diagnostics[issue.code];
        if (issue.piece >= 0) rejected.at(issue.piece) = true;
        if (issue.code == "cliff_ground_plane" || issue.code == "ordinary_slope_edge"
            || issue.code == "unpainted_height_edge" || issue.code == "unpainted_water_cliff_edge"
            || issue.code == "ramp_shore_clearance" || issue.code == "ordinary_slope_art"
            || issue.code == "shore_sand_in_water" || issue.code == "effective_cell_overlap")
            badGround.emplace(issue.x,issue.y);
    }
    std::map<int,int> incomplete, invalid, valid;
    for (size_t i=0; i<legal.pieces.size(); ++i) {
        auto& piece = legal.pieces[i];
        const auto& shape = scene.shapes.at(piece.tile);
        if (!CorpusKind(shape.kind)) continue;
        for (const auto& frame : shape.frames) {
            const XY at{piece.x+frame.x,piece.y+frame.y};
            // A clipped tile in a hand map may still have an interior endpoint
            // but the full silhouette and port geometry cannot be observed.
            if (!scene.cells.count(at)) piece.complete = false;
            if (badGround.count(at)) rejected[i] = true;
        }
        if (!piece.complete) ++incomplete[piece.tile];
        else if (rejected[i]) ++invalid[piece.tile];
        else ++valid[piece.tile];
        if (rejected[i]) piece.complete = false;
    }

    // A walkable path across a ramp uses the actual +2 tread centerline.
    // Broken terrain within the tread disqualifies the crossing even when
    // its two outer flanks were each successfully reconstructed.
    auto ramps = CollectRampContours(scene,legal.pieces);
    ramps.erase(std::remove_if(ramps.begin(),ramps.end(),[&](const RampContour& r) {
        return std::any_of(r.centers.begin(),r.centers.end(),[&](XY p) { return badGround.count(p); });
    }),ramps.end());
    std::map<const Placement*,const RampContour*> byFlank;
    for (const auto& r:ramps) byFlank.emplace(r.flanks.front(),&r);
    out << "{\"schema\":1,\"shore_landmark_geometry\":2,\"width\":" << scene.mapWidth << ",\"height\":" << scene.mapHeight
        << ",\"theater\":\"" << (snow ? "snow" : "temperate") << "\",\"chains\":[";
    bool firstChain = true;
    for (const auto domain : {Domain::Shore,Domain::Cliff}) {
        WalkNativeContours(scene,legal,domain,[&](const auto& line,const auto& pieces,const auto&,const auto&,bool closed) {
            if (!firstChain) out << ',';
            firstChain = false;
            out << "{\"kind\":\"" << CorpusDomain(domain) << "\",\"closed\":" << (closed ? "true":"false") << ",\"points\":[";
            for (size_t j=0; j<line.size(); ++j) {
                if (j) out << ',';
                out << '[' << line[j].first << ',' << line[j].second << ']';
            }
            out << "],\"pieces\":[";
            size_t first=0;
            for (const auto* p:pieces) {
                const auto& shape=scene.shapes.at(p->tile);
                const auto r=byFlank.find(p);
                const bool isRamp=r!=byFlank.end();
                const size_t last=first+1+(isRamp ? r->second->centers.size() : LandmarkTrace(shape).InteriorCount());
                const auto endpoint=[&](size_t vertex) {
                    const auto& point=line.at(vertex);
                    const auto matches=[&](const Port& q) {
                        return 2*point.first==2*q.x+dx[q.dir] && 2*point.second==2*q.y+dy[q.dir];
                    };
                    if (isRamp) {
                        for (const auto& port:r->second->ends) if (matches(port)) return port;
                    } else for (auto port:shape.ports) {
                        if (domain == Domain::Cliff && port.domain!=Domain::Cliff) continue;
                        if (domain == Domain::Shore && port.domain!=Domain::Shore && CliffMaterial(shape,port)!=2) continue;
                        port.x+=p->x; port.y+=p->y; port.datum+=p->datum;
                        if (matches(port)) return port;
                    }
                    throw std::logic_error("corpus contour has no matching physical endpoint");
                };
                if (first) out << ',';
                out << "{\"kind\":\"" << CorpusKind(shape.kind) << "\",\"x\":" << p->x << ",\"y\":" << p->y
                    << ",\"z\":" << p->datum << ",\"slot\":" << shape.slot << ",\"tile\":" << p->tile
                    << ",\"first\":" << first << ",\"last\":" << last << ",\"enter\":";
                WriteCorpusPort(out,endpoint(first));
                out << ",\"exit\":";
                WriteCorpusPort(out,endpoint(last));
                out << '}';
                first=last;
            }
            out << "]}";
        }, domain == Domain::Cliff ? &ramps : nullptr, domain == Domain::Shore);
    }
    out << "],\"falls\":[";
    bool firstFall=true;
    for (const auto& p:legal.pieces) {
        const auto& shape=scene.shapes.at(p.tile);
        if (!p.complete || shape.kind!=Kind::Waterfall) continue;
        if (!firstFall) out << ',';
        firstFall=false;
        out << "{\"x\":" << p.x << ",\"y\":" << p.y << ",\"z\":" << p.datum
            << ",\"tile\":" << p.tile << ",\"slot\":" << shape.slot << ",\"family\":" << shape.family << ",\"ports\":[";
        for (size_t j=0;j<shape.ports.size();++j) {
            const auto& port=shape.ports[j];
            if(j) out<<',';
            out << '[' << p.x+port.x << ',' << p.y+port.y << ',' << port.dir << ',' << port.side << ','
                << p.datum+port.datum << ",\"" << CorpusDomain(port.domain) << "\"]";
        }
        out << "]}";
    }
    out << "],\"coverage\":{";
    const auto histogram=[&](const char* name,const auto& bins) {
        out << '\"' << name << "\":{";
        bool first=true;
        for (const auto& [key,count]:bins) {
            if (!first) out << ',';
            first=false;
            out << '\"' << key << "\":" << count;
        }
        out << '}';
    };
    histogram("incomplete_by_tile",incomplete); out << ',';
    histogram("rejected_by_tile",invalid); out << ',';
    histogram("valid_by_tile",valid); out << ',';
    histogram("hard_diagnostics",diagnostics);
    out << "}}";
}
