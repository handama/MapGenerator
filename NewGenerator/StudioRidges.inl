    // terrain.js compose(), relief-strokes and branches. Draw even the unused
    // sign, spread and anchor samples to keep both streams aligned with the lab.
    const double phase=2*pi*shape();
    const double sign=shape()>.5?1.:-1.;
    const double side=group.Reflection()?sign:1.;
    {
        const double height=.11+.2*shape();
        const double freq=pi*(1.1+1.3*shape());
        const double delta=.16+.25*shape();
        [[maybe_unused]] const double spread=.25+.22*shape();
        switch (land) {
        case 1: {
            stroke(Ridge,[&](double t){return p(1.62*t,side*(1.01+height*sin(freq*t)+.09*sin(phase+5*t)));},
                [&](double t){return .58+.135*cos(t*pi)+.09*sin(phase+t*6);});
            const double lip=.38+shape()*.24;
            stroke(Peak,[&](double t){return p(.08*t,side*(.86-lip*t));},
                [](double t){return .18+.07*cos(t*4);});
            break;
        }
        case 2: case 4: {
            const double length=.6+.85*shape();
            const double origin=.13+.49*shape();
            const bool anchor=shape()>.5;
            const auto main=[&](double t){return p(origin+.24*cos(phase+3.8*t)+(1-t)*.2,(t-.44)*length*1.64);};
            stroke(Ridge,main,[&](double t){return .14+delta*.5+.115*cos(t*5+1);});
            if (land==4) {
                stroke(Valley,[&](double t){return p((group.Reflection()?0.:.12)*sin(6*t),3*t-1.5);},
                    [&](double t){return .125+.076*cos(t*8+phase);});
            } else if (anchor) {
                const auto a=main(.3);
                stroke(Ridge,[&](double t){return mix(a,p(-.14,-.63),t);},
                    [](double t){return .195+.04*sin(t*5);});
            }
            break;
        }
        case 3: case 7: {
            const double a=(land==3?.26:.65)*(.36+shape());
            const double b=(shape()-.5)*(land==3?.6:1.34);
            const double phi=2*pi*shape();
            const int count=land==3?1:2+int(shape()*3);
            for (int j=0;j<count;++j) {
                const double u=j?shape()*.98:a;
                const double v=j?shape()*1.75-.87:b;
                const auto at=p(u,v);
                const double len=(.19+.26*shape())*(land==3?1.28:.8);
                const auto dir=polar(phi+j*1.83-pi/4);
                const double size=(land==3?.29:.146)+.09*shape();
                stroke(Ridge,[&](double t){return at+(dir*((2*t-1)*len)+dir.side()*(.125*sin(4*t)));},
                    [&](double t){return size*(1+.24*cos(7*t));});
            }
            if (land==3 && shape()<.65)
                stroke(Valley,[&](double t){return p(.27*t-.04,.16*sin(t*4));},[](double){return .14;});
            break;
        }
        case 5: {
            const double beta=.1+shape()*.63;
            const auto stem=[&](double t){return p(1.54-1.45*t,side*(beta-.95*t+height*sin(t*6)));};
            stroke(Ridge,stem,[](double t){return .19+.105*cos(t*5)+.13*(1-t);});
            const auto a=stem(.45);
            stroke(Ridge,[&](double t){return mix(a,p(.38,side*1.3),t);},
                [](double t){return .18+.055*sin(t*5);});
            break;
        }
        case 6: {
            const auto dir=shape()>.5?unit.side():unit;
            for (int j=0;j<2;++j) {
                const double v=j?.67:.08,r=j?.26:.235;
                stroke(Ridge,[&](double t){return dir*(t*3-1.5)+dir.side()*(v+height*sin(freq*t*2+phase+j));},
                    [&](double t){return r+.073*cos(6*t+j);});
            }
            break;
        }
        case 8: {
            const auto at=group.Reflection()?p(0,(shape()-.5)*.48):V{0,0};
            const double radius=.83+.36*shape();
            const double depth=.15+.17*shape();
            stroke(Ridge,[&](double t){return at+p((t-.5)*.65,.08*sin(pi*t));},
                [&](double t){return radius-.12*sin(t*pi);});
            stroke(Valley,[&](double){return at;},[&](double){return depth;});
            const int branches=1+int(shape()*std::min(3,1+players/n));
            for (int j=0;j<branches;++j) {
                const double theta=std::atan2(unit.y,unit.x)+((j+.28+.44*shape())/branches-.5)*(2*pi)/n;
                const auto dir=polar(theta);
                const double reach=radius*(.64+.74*shape());
                const double bend=(shape()-.5)*.52;
                const double lip=.07+.09*shape();
                const double tip=.04+shape()*.125;
                stroke(Valley,[&](double t){return at+(dir*(reach*t)+dir.side()*(bend*sin(pi*t)));},
                    [&](double t){return lip+(tip-lip)*t;});
            }
            break;
        }
        }
        if (land && land!=1 && shape()<.55) {
            const double u=.16+shape()*.62;
            const double v=(shape()-.5)*1.12;
            const auto tip=p(u,v);
            stroke(Peak,[&](double t){return mix(tip,p(.93,side*.87),t);},
                [](double t){return .093+.075*t;});
        }

        // Newly grown ridges are eligible hosts on the next operation.
        const auto pickSpine=[&]() -> const Path& {
            return ridges[std::size_t(branch()*double(ridges.size()))];
        };
        const auto grow=[&](int action) {
            const auto& host=pickSpine();
            const auto j=1+std::size_t(branch()*double(host.size()-2));
            const auto a=host[j],tangent=host[j+1]-host[j-1];
            const double orientation=branch()<.5?-1.:1.;
            const double dir=std::atan2(tangent.y,tangent.x)+orientation*(1.01+branch());
            const double r=.115+.15*branch();
            const double bend=(branch()-.5)*.44;
            const auto point=a+polar(dir)*(.34+.53*branch());
            if (action==2) {
                const auto lip=mix(a,point,.12+branch()*.28);
                const auto normal=polar(dir+pi/2);
                stroke(Valley,[&](double t){return mix(lip,point,t)+normal*(bend*sin(t*pi));},
                    [&](double t){return r*(.23+t*.67);});
            } else {
                auto b=point;
                if (action==3) {
                    const auto& target=pickSpine();
                    b=image(target[std::size_t(branch()*double(target.size()))],1);
                }
                const auto normal=polar(std::atan2(b.y-a.y,b.x-a.x)+pi/2);
                stroke(Ridge,[&](double t){return mix(a,b,t)+normal*(bend*sin(t*pi));},
                    [&](double t){return r*(action==3?1-.42*sin(pi*t):1.28-.65*t);});
            }
        };
        if (growth==4) {
            constexpr int first[]={1,3},next[]={1,2,2,3};
            const int count=2+int(branch()*3);
            for (int i=0;i<count;++i)
                grow(i?next[int(branch()*4)]:first[int(branch()*2)]);
        } else if (growth) grow(growth);
    }
