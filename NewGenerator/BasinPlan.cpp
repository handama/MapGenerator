#include "BasinPlan.h"
#include "RiverCourse.h"

#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <stdexcept>

namespace NewGenerator
{
BasinRecipe BasinRecipe::Read(const std::filesystem::path& path)
{
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open basin plan");
    std::map<std::string,int> values;
    for (std::string line;std::getline(in,line);) {
        if (auto pos=line.find('#');pos!=line.npos) line.resize(pos);
        std::istringstream row(line);
        std::string key,extra;
        if (!(row>>key)) continue;
        int value;
        if (!(row>>value) || row>>extra || !values.emplace(key,value).second)
            throw std::runtime_error("bad or duplicate basin parameter: "+key);
    }
    const auto get=[&](const char* key,int lo,int hi) {
        auto node=values.extract(key);
        if (!node || node.mapped()<lo || node.mapped()>hi)
            throw std::runtime_error(std::string("missing or invalid basin parameter: ")+key);
        return node.mapped();
    };
    BasinRecipe r{get("axis",0,1)==0,get("setback",18,100),get("bend",-30,30),
        get("throat",2,24),get("lip",4,20)};
    if (values.contains("crossing")) r.crossing=get("crossing",10,80);
    if (values.contains("bankHomes")) r.bankHomes=get("bankHomes",0,1)!=0;
    if (values.contains("bypasses")) r.bypasses=get("bypasses",0,2);
    if (values.contains("poolRadius")) r.poolRadius=get("poolRadius",0,r.setback-ShoreClearance);
    if (values.contains("barRadius")) r.barRadius=get("barRadius",0,r.poolRadius-ShoreClearance);
    if (!values.empty()) throw std::runtime_error("unknown basin parameter: "+values.begin()->first);
    return r;
}

void BasinRecipe::Save(const std::filesystem::path& path) const
{
    std::ofstream out(path);
    out<<"axis "<<(alongX ? 0 : 1)<<"\nsetback "<<setback<<"\nbend "<<bend
        <<"\nthroat "<<throat<<"\nlip "<<lip<<"\ncrossing "<<crossing<<"\nbankHomes "<<bankHomes
        <<"\nbypasses "<<bypasses<<'\n';
    if (poolRadius) out<<"poolRadius "<<poolRadius<<'\n';
    if (barRadius) out<<"barRadius "<<barRadius<<'\n';
    if (!out) throw std::runtime_error("cannot save basin plan");
}

std::optional<BasinRecipe> BasinRecipe::Choose(const HeightField& map,int area,int players,
    int connectivity,int cliffs,std::uint32_t seed,bool requested)
{
    const int span=std::min(map.Width(),map.Height());
    const auto key=CoordinateHash(players,span,seed^0x666c6f77u);
    // Two upper terraces must fit the ordinary dry-land budget. Reserve
    // room for a road landing on each shoulder before offering this plan.
    if (map.symmetry.transform!=MapSymmetry::Transform::Center || connectivity<WaterPlan::FullConnectivity ||
        span<144 || cliffs<60 || area<6*span || area>36*span || players<2 || players%2) return {};
    if (!requested && 31LL*(map.Height()*(2*map.Width()-1)-area)*cliffs/10000 <
        2*span*(2*11+2*ShoreClearance)) return {};
    const int offset=span*(12+int((key>>4)%9))/100;
    const int bend=(key&8 ? -1 : 1)*(10+int((key>>10)%16));
    BasinRecipe recipe{bool(key&4),std::max(18,offset),bend,
        (key>>15)%3 ? 3 : 6+int((key>>18)%7),std::clamp(area/(2*span),5,9),
        20+int((key>>21)%37),bool(key&0x20000000u) || players>2,int((key>>16)%3)};
    // Pay for a receiving pool from the same water budget as both
    // reaches. Do not spend the width needed at either waterfall lip.
    const int spare=area-2*span*4;
    if (spare>0 && key%3) {
        const int radius=std::min(recipe.setback-ShoreClearance,int(std::sqrt(spare/std::numbers::pi)));
        if (radius>=2*ShoreClearance) recipe.poolRadius=radius;
        if (radius>=3*ShoreClearance && (key&2)) recipe.barRadius=radius-2*ShoreClearance;
    }
    return recipe;
}

BasinSection DrawBasin(const HeightField& map,const BasinRecipe& recipe,
    int target,std::uint32_t seed,WaterBody& channel)
{
    const int span=std::min(map.Width(),map.Height()),lip=recipe.setback;
    const int mid=map.symmetry.sum/2;
    const auto xy=[&](double station,double offset) {
        const double u=mid+.5+station,v=mid+.5+offset;
        return recipe.alongX ? GuidePosition{u,v} : GuidePosition{v,u};
    };
    const auto smooth=[](double t) {
        t=std::clamp(t,0.,1.);
        return t*t*(3-2*t);
    };
    const double turn=span*recipe.bend/100.;
    const double run=span-std::abs(turn);
    if (lip+4*ShoreClearance>=run) throw std::runtime_error("basin setback leaves no upper approach");
    // Locate the second sill before bending either bank. Both drops
    // need a straight approach and the crossing stays between them.
    const int length=int(run)-lip;
    const int rise=std::max(2*length/3,length*recipe.crossing/100+3*ShoreClearance);
    const int upper=recipe.poolRadius && length-rise>=3*ShoreClearance ? lip+rise : 0;
    const auto phase=std::numbers::pi*(seed%512)/256.;
    const auto progress=[&](double d) {
        return std::clamp((d-lip-ShoreClearance)/(run-lip-ShoreClearance),0.,1.);
    };
    const auto meander=[&](double t) {
        return turn*smooth(t)+std::abs(turn)*.55*std::sin(2*std::numbers::pi*t)*smooth(t*4);
    };
    const double upperOffset=meander(progress(upper));
    struct Sample { GuidePosition at; double fixed,weight; };
    std::vector<Sample> line;
    double fixed=0,weight=0;
    for (int s=-span;s<=span;++s) {
        const double d=std::abs(s);
        // A level sill separates the changing cross sections of the
        // pool and upper river. Only the free reaches carry bank noise.
        const double freeBank=upper ? smooth((std::abs(d-upper)-ShoreClearance)/ShoreClearance) : 1.;
        const double t=progress(d);
        const double open=smooth(t*4)*freeBank;
        const double pool=smooth((d-lip*.35)/(lip*.65-ShoreClearance));
        const double sweep=std::lerp(upperOffset,meander(t),freeBank);
        const double local=std::sin(s*.102+phase)+.5*std::sin(s*.233-phase);
        auto at=xy(s,(s<0 ? -sweep : sweep)+local*open);
        double base=(1-open)*std::lerp(double(recipe.throat),double(recipe.lip),pool);
        if (d<recipe.poolRadius)
            base=std::max(base,2*std::sqrt(recipe.poolRadius*recipe.poolRadius-d*d));
        const double gain=open*(1+.19*std::sin(t*3*std::numbers::pi+phase)+.06*local);
        line.push_back({at,base,gain});
        if (map.Contains(at.Cell())) { fixed+=base; weight+=gain; }
    }
    // Scale only the unconstrained sections. The requested ford and
    // both falls retain their widths under a change of water budget.
    std::vector<Contour> bar;
    if (recipe.barRadius) {
        bar=PlanCentralRims(map,int(std::numbers::pi*recipe.barRadius*recipe.barRadius),
            ShoreClearance,seed,false);
        target+=RegionArea(map,MapInterior(map,bar));
    }
    const double scale=std::max(4.,(target-fixed)/std::max(1.,weight));
    std::vector<GuideSection> sections;
    channel.kind=WaterKind::River;
    for (const auto& sample : line) {
        const auto [p,base,gain]=sample;
        const int width=std::max(2,int(std::lround(base+scale*gain)));
        const auto across=recipe.alongX ? GuidePosition{0,1} : GuidePosition{1,0};
        const auto a=p-across*(width*.5),b=p+across*(width*.5);
        sections.push_back({a,b,width});
        channel.bankWidths.push_back({a.Cell(),width});
        channel.bankWidths.push_back({b.Cell(),width});
        if (map.Contains(p.Cell())) channel.course.push_back(p.Cell());
    }
    channel.rims=SectionRims(map,sections,seed,false);
    ConnectMouthEdges(map,channel.rims);
    Point sink=xy(0,0).Cell();
    if (!bar.empty()) {
        channel.rims=CombineRegionRims(channel.rims,bar,RimOperation::Subtract,false);
        const int orbit=(recipe.barRadius+recipe.poolRadius)/2;
        for (auto& p:channel.course) {
            const int along=(recipe.alongX ? p.x : p.y)-mid;
            if (std::abs(along)>=orbit) continue;
            const int across=int(std::lround(std::sqrt(double(orbit*orbit-along*along))));
            p=xy(along,across).Cell();
        }
        sink=xy(0,orbit).Cell();
    }
    for (auto p : {channel.course.front(),channel.course.back()}) channel.openMouths.emplace(p,p);
    BasinSection basin{sink,{xy(-lip,0).Cell(),xy(lip,0).Cell()}};
    if (upper) basin.upstream=std::array{line[span-upper].at.Cell(),line[span+upper].at.Cell()};
    return basin;
}
}
