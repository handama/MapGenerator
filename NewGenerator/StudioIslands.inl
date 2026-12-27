// archipelago() draws independent ownership envelopes. Repeat the
    // strokes before fitting an island to its native landing district.
    if (islands) {
        Random r(seed,"island partition");
        const bool single=islands==10,split=islands==11 || (!single && n==1);
        const int seats=std::max(1,players/n);
        const int parties=single?1:split?n*seats:n;
        const double arc=2*pi/n,spin=axis+(group.Reflection()?0.:(r()-.5)*arc*.55);
        const double spread=arc*(.65+.22*r());
        inlet=.061+.031*r();
        const auto root=group.Reflection()?p(0,(r()-.5)*.26):V{};
        hub=!single && (parties<4 || r()<.62);
        const double inner=hub?.28+.08*r():.08;
        const auto add=[&](int owner,Path points,std::initializer_list<double> radii,bool repeat=true) {
            for (int k=0;k<(repeat?n:1);++k) {
                const int id=owner<0?owner:single?0:split?k*seats+owner:k;
                auto& line=strokes.emplace_back(Stroke{Island,{},id});
                for (std::size_t i=0;i<points.size();++i) {
                    const auto q=image(points[i],k);
                    line.path.push_back({mid+q.x*scale,mid+q.y*scale,scale*radii.begin()[radii.size()==1?0:i]});
                }
            }
        };
        std::vector<double> angles;
        Path anchors;
        for (int j=0;j<seats;++j)
            angles.push_back(spin+((j+.5)/seats-.5)*spread+(r()-.5)*spread*.25/seats);
        for (auto a:angles) anchors.push_back(polar(a)*(split?.65+.16*r():.54+.19*r()));
        if (single || hub) {
            const int id=single?0:-2;
            const double d=single?.54+.1*r():inner;
            add(id,{root},{d},false);
            const double heading=spin+pi*(r()-.5);
            add(id,{root,root+polar(heading)*(d*.94)},{d*.55});
        }
        for (int j=0;j<seats;++j) {
            const auto a=angles[j];
            const auto at=anchors[j];
            const double radius=single?.32+.1*r():split?.36+.07*r():.40+.09*r();
            const double bend=(r()-.5)*.25;
            const auto from=single?root:polar(a)*(hub?.48:split?.51:.28);
            add(j,{from,mix(from,at,.62)+polar(a+pi/2)*bend,at},{radius*.71,radius*.86,radius});
            const auto tip=at+polar(a+pi*(r()-.5))*(radius*.69);
            add(j,{at,tip},{radius*.67,radius*.51});
            if (j && !split)
                add(j,{anchors[j-1],polar((angles[j-1]+a)*.5)*(.58+bend),at},{radius*.8});
        }
        // Keep seam and outlying strokes distinct from playable islands.
        if (split && !hub) {
            const double start=group.Reflection()?axis+pi/2:spin+arc/2;
            const double offset=.23+.09*r(),size=.29+.07*r();
            for (int k=0;k<n;++k) {
                const auto dir=polar(start+arc*k);
                add(-3,{dir*offset,dir*(offset+.14)},{size,size*.81},false);
            }
        }
        const int count=single?1+int(2*r()):r()<.52?1:0;
        for (int j=0;j<count;++j) {
            const double a=spin+arc*(j?.46:-.41)+(r()-.5)*.32;
            const auto dir=polar(a+pi/4);
            const auto at=polar(a)*((.89+.16*r())/std::max(std::abs(dir.x),std::abs(dir.y)));
            const double radius=.13+.12*r();
            add(-4,{at,at+polar(a+pi/2)*(radius*.92)},{radius,radius*.66});
        }
    }
