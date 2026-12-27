    // terrain.js compose(), hydro-strokes. Angles here already include the
    // studio-to-map rotation, including both absolute choices for reach.
    {
        constexpr double tau=2*pi;
        const bool mirror=group.Reflection();
        const double sway=.08+.26*flow();
        const double shift=flow()*tau;
        const double lean=flow()-.5;
        constexpr double turns[]={0,0,pi/2,pi/4,-pi/4};
        const double turn=turns[int(flow()*5)];
        const auto waterFrame=[](double angle,double u,double v) {
            return polar(angle)*u+polar(angle+pi/2)*v;
        };
        const auto channelPoint=[&](double u,double v){return waterFrame(axis+turn,u,v);};
        const double riverWidth=.045+flow()*.055;

        switch (wet) {
        case Bay: case Sea: {
            const double angle=wet==Bay?axis:axis+turn;
            const double start=wet==Bay?(mirror?.04:.29)+flow()*(mirror?.58:.35):.63+flow()*.22;
            const double coast=land==1 && wet==Bay?-side:side;
            const auto bay=[&](double t) {
                return waterFrame(angle,lean*t+.12*sin(4*t+shift),coast*(start+(1.5-start)*t));
            };
            stroke(Stream,bay,[&](double t) {
                const double wider=cos(5*t+shift)*.65+.5;
                return (.125+.09*wider+t*.42)*sqrt(2./n);
            });
            if (wet==Bay && flow()<.7)
                stroke(Stream,[&](double t){return mix(bay(.23),p(.71,coast*.42),t);},
                    [](double t){return .15-.1*t;});
            break;
        }
        case Reaches: case Lakes: {
            if (wet==Reaches && waterOrder==2 && scale>=45.) {
                // Two separate valleys. Set the ends against the same
                // diamond as the four-arm drawing, before aspect stretch.
                // Under reflection the courses run along the mirror line.
                Random ends(seed,"reach-endings");
                const int mouths=int(ends()*3);
                const auto along=polar(mirror ? axis+pi/2 : axis);
                // Leave a central dry strip and two outside home rows.
                // Keep the maximum drift below a channel half-width.
                const double gap=.22+.04*flow();
                const auto origin=along.side()*gap;
                const double radius=.09;
                const double pad=radius+(ShoreClearance+MinimumPlateauSection)/scale;
                const auto extent=[&](V dir,bool open) {
                    double edge=2.;
                    for (int sign:{-1,1}) {
                        const double slope=dir.x+sign*dir.y;
                        if (std::abs(slope)<1.e-8) continue;
                        edge=std::min(edge,(std::copysign(std::numbers::sqrt2,slope)-
                            origin.x-sign*origin.y)/slope);
                    }
                    return open ? edge+pad : std::max(.18,edge-pad-.15*flow());
                };
                const double left=extent(along*(-1.),mouths==2);
                const double right=extent(along,mouths>=1);
                stroke(Stream,[&](double t) {
                    return origin+along*((left+right)*t-left)+
                        along.side()*(.18*sway*sin(t*pi)*sin(2*pi*t+shift));
                },[&](double t){return radius*(1.+.26*sin(7*t+shift));});
                break;
            }
            const double offset=.23+.27*flow();
            const int limit=wet==Reaches?1:2+int(flow()*2);
            const double factor=wet==Lakes?sqrt(4./(limit*n)):sqrt(2./n);
            // The studio draws reach for non-mirrored lakes too.
            const double headings[]={-pi/2,0,axis};
            const double reach=mirror?axis:headings[int(flow()*3)];
            for (int j=0;j<limit;++j) {
                const double v=j?flow()*1.7-.85:offset;
                const double u=j?.15+.75*flow():wet==Reaches?.37+.22*flow():lean*.64;
                const double len=factor*(wet==Reaches?.45+flow()*.23:.12+.16*flow());
                const double radius=factor*(wet==Reaches?.084+.058*flow():.105+flow()*.122);
                const double angle=wet==Reaches?reach:axis+tau*flow();
                const auto at=waterFrame(wet==Reaches?reach:axis,u,v);
                stroke(Stream,[&](double t){return at+waterFrame(angle,(2*t-1)*len,.1*sin(t*5+shift));},
                    [&](double t){return radius*(1+.37*sin(t*7+shift));});
            }
            break;
        }
        case Through: case Fork: {
            const auto trunk=[&](double t){return channelPoint(1.64*t-1.45,lean*.5+sway*sin(t*7+shift));};
            stroke(Stream,trunk,[&](double t){return riverWidth*(1+.29*cos(shift+t*9));});
            if (wet==Fork) {
                const auto root=trunk(.48+flow()*.24);
                const auto to=channelPoint(-.5+lean,side*1.53);
                stroke(Stream,[&](double t){return mix(root,to,t)+channelPoint(sway*sin(pi*t),0);},
                    [&](double t){return riverWidth*(.95-.45*t);});
            }
            break;
        }
        case Loop: {
            const double rx=.45+.2*flow();
            const double ry=.28+.2*flow();
            stroke(Stream,[&](double t){return p(rx*cos(tau*t),ry*sin(tau*t)+.09*cos(tau*t*3));},
                [&](double t){return .074+.04*cos(tau*t*3+shift);});
            break;
        }
        case Split: {
            const double length=.36+.32*flow();
            const double halfWidth=(.12+.08*flow())*sqrt(2./n);
            const double offset=mirror?(flow()-.5)*.48:0;
            const auto centreline=[&](double u){return p(u,offset+sway*(mirror?cos(4*u):sin(4*u))*.55);};
            const double reach=n>2?1.55:1.6;
            const auto arm=[&](double t){return n>2?t*reach:(2*t-1)*reach;};
            const auto half=[&](double u){return halfWidth*(1+.23*cos(6*u+shift));};
            stroke(Stream,[&](double t){return centreline(arm(t));},[&](double t) {
                const double u=arm(t);
                return half(u)+.115-.16*std::clamp((std::abs(u)-length)/.43,0.,1.);
            });
            stroke(Bar,[&](double t){return centreline(arm(t)*length/reach);},
                [&](double t){return half(arm(t)*length/reach);});
            break;
        }
        case Arcs: {
            const int count=1+int(flow()*std::min(3,players/n+1));
            const double arcSpan=tau/(count*n);
            const double radius=.42+.21*flow();
            const double arcPhase=mirror?axis-pi/2:axis+shift;
            for (int j=0;j<count;++j) {
                const double aperture=.48+.3*flow();
                const double depth=.055+.046*flow();
                const double slope=(flow()-.5)*.18;
                stroke(Stream,[&](double t) {
                    const double angle=arcPhase+arcSpan*(j+.5+(t-.5)*aperture);
                    return polar(angle)*(radius+slope*(2*t-1)+.054*sin(t*pi));
                },[&](double t){return depth*(1-.33*cos(tau*t));});
            }
            break;
        }
        default: break;
        }
    }
