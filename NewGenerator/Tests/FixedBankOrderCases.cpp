// Count intervals along paired banks, not pixel distances. A deck can
// join two distinct open arcs or return to one bay or one closed rim.
#include "GroundBridge.h"
#include "PassageOrder.h"
#include <iostream>
using namespace NewGenerator;

namespace {
using T=MapSymmetry::Transform;
struct Score {
    int positives=0,valid=0,negatives=0,refused=0;
};
void Cases(Score& score,T transform,int shape,int fixed)
{
    const int n=transform==T::Rotate ? 4 : 2;
    const MapSymmetry action{transform,n,360,{180,180}};
    std::vector<RegionSpan> water;
    for (int y=56;y<144;++y) water.push_back({y,176,184});
    const auto loop=OutlineRegionSpans(water,false);
    if (loop.size()!=1) throw std::logic_error("bad model");
    std::vector<Contour> base;
    // Split at one or both tips of the original shore. Neither the
    // position of the seam nor an appended relief prefix is part of the
    // correspondence used to prepare the model.
    auto edges=loop.front().Edges();
    const auto top=std::ranges::find_if(edges,[](RimEdge e) {return e.high.y==55;});
    if (top==edges.end()) throw std::logic_error("missing short end");
    std::rotate(edges.begin(),top,edges.end());
    if (shape==0) {
        for (int x:{175,184}) {
            std::vector<RimEdge> arc;
            for (auto e:edges) if (e.high.x==x) arc.push_back(e);
            base.emplace_back(0,false,std::move(arc),1);
        }
    } else {
        if (shape==1) std::erase_if(edges,[](RimEdge e){return e.high.y==55;});
        base.emplace_back(0,shape==2,std::move(edges),1);
    }
    std::vector<Contour> banks;
    for (int k=0;k<n;++k) for (const auto& rim:base) {
        auto image=action.Image(rim,k);
        image.waterRegion=k+1;
        banks.push_back(std::move(image));
    }
    // The main and shore-only views do not have matching contour IDs.
    std::ranges::reverse(banks);
    if (fixed==2) banks.insert(banks.begin(),Contour(4,false,{{{179,180},0}}));
    const auto crossing=[&](int k,int y) {
        PassageOrder::Deck result{};
        for (int end:{0,1}) {
            const auto p=action.Map({end ? 184 : 175,y},k);
            bool found=false;
            for (std::size_t i=0;i<banks.size();++i) {
                const auto& edges=banks[i].Edges();
                const auto it=std::ranges::find(edges,p,&RimEdge::high);
                if (it==edges.end()) continue;
                result[end]={i,int(it-edges.begin()),0};
                found=true;
            }
            if (!found) throw std::logic_error("no physical model deck");
        }
        return result;
    };
    PathBridges built;
    for (int j=1;j<=fixed;++j) for (int k=0;k<n;++k) {
        const int y=58+20*j;
        const auto at=[&](int x) {return action.Map({x,y},k);};
        const auto a=at(172),b=at(187);
        PathBridge bridge{BridgeSpan{std::min(a,b),std::max(a,b),0}};
        bridge.symmetryGroup=j;
        for (int end:{0,1}) {
            PathIntersection hit{};
            // Stale indexes must not decide the current interval.
            hit.contour=999;
            hit.edge=777;
            hit.from=at(end ? 183 : 175);
            hit.to=at(end ? 184 : 176);
            hit.fromOwner=end ? k+1 : 0;
            hit.toOwner=end ? 0 : k+1;
            bridge.banks.push_back(hit);
        }
        built.spans.push_back(std::move(bridge));
    }
    std::reverse(built.spans.begin(),built.spans.end());
    PassageOrder order(action,banks,{},fixed==2 ? PassageOrder::Domain::WithRelief : PassageOrder::Domain::ShoresOnly);
    order.BindGroundCrossings(built);
    // Exhaust all assignments of new mouths to gaps. Corresponding
    // coordinates may drift within a gap, but never cross a fixed deck.
    int tuples=1;
    for (int k=0;k<n;++k) tuples*=fixed+1;
    for (int test=0;test<tuples;++test) {
        auto word=test;
        std::vector<PassageOrder::Deck> mouths;
        bool aligned=true;
        for (int k=0;k<n;++k) {
            const int gap=word%(fixed+1);
            word/=fixed+1;
            aligned&=gap==test%(fixed+1);
            mouths.push_back(crossing(k,65+gap*20+2*k));
        }
        auto copy=order;
        const bool accepted=copy.Insert(mouths);
        if (aligned) {
            ++score.positives;
            score.valid+=accepted;
        } else {
            ++score.negatives;
            score.refused+=!accepted;
        }
    }
}
}

int main()
{
    int failed=0;
    for (int shape=0;shape<3;++shape) {
        Score result;
        for (auto act:{T::Center,T::MirrorXY,T::Rotate})
            for (int count:{1,2,3}) Cases(result,act,shape,count);
        std::cout<<"banks "<<shape<<" valid "<<result.valid<<"/"<<result.positives
            <<" refused "<<result.refused<<"/"<<result.negatives<<'\n';
        failed+=result.valid!=result.positives || result.refused!=result.negatives;
    }
    return failed;
}
