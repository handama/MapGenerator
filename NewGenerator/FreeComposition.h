#pragma once
#include "HeightField.h"
#include "InlandWater.h"
#include <array>
#include <string_view>

namespace NewGenerator
{
// Normalized strokes from the free-composition studio, in map coordinates.
// These are continuous influences on the shared noise sampler. They never
// carry a tile, a water bit, or a cell height.
struct FreeComposition {
    enum Layer { Ridge, Peak, Valley, Stream, Bar, Island, Count };
    enum Water { Dry, Bay, Reaches, Through, Lakes, Sea, Loop, Fork, Split, Arcs, Inflow, Islands, Watershed };
    struct Knot { double x,y,r; };
    struct Stroke { Layer layer; std::vector<Knot> path; int owner=-1; };
    std::vector<Stroke> strokes;
    int land=0,growth=0,hydro=0,tiers=0;
    Point dimensions{};
    int coastMode=0;
    double inlet=0;
    bool hub=false;
    Water wet=Dry;
    InlandWater drainage=InlandWater::None;
    int waterOrder=0; // subgroup used by water guides only
    double scale=1,grain=1,setback=0;
    // An axis is a preference in the continuous composition, never an
    // occupied walk, a painted surface or an already selected piece.
    struct Passage {
        double x,y,dx,dy,width;
        bool arterial;
        double reach=0.; // finite between planned terminals, zero for a through axis
    };
    std::vector<Passage> passages;
    double perimeter=0.;
    double armPitch=0.; // signed angular change per unit of log radius
    bool narrowDivide=false;
    int streamStride=1;
    int centralArms=0;
    // Optional large-scale emphasis. A proposal, never an occupancy.
    std::string_view landmark="none";
    int reliefCopies=1,waterCopies=1; // complete orbits per ordinary studio stroke
    std::string_view reliefRepeat="none",waterRepeat="none";
    int frameOrder=0; // upper shelves on a continuous raised perimeter
    bool upperBanks=false;
    int descentLevels=0; // common inter-cliff terraces must remain circuits
    double shoreContact=0.;
    bool estuary=false;
    // A common upper surface can be cut by several valleys. The cuts
    // survive without water, and a dry remnant can stand on the floor.
    struct ValleyRelief {
        std::vector<Contour> cuts,remnant;
        bool divided=false;
        // An elevation choice, resolved against actual river levels
        // once the waterfall survey has allocated its upper shelves.
        bool channel=false;
    } valley;
    std::vector<std::vector<Contour>> divides; // outer to inner, one guide per turn
    // A single level set can bound both banks. The water quota is
    // measured between them, independently of the land in the middle.
    struct BasinProfile {
        int innerArea=0, sides=0;
        double limit=0.,angle=0.;
        bool paired=false;
    } pool;
    std::vector<Contour> PoolRims(const MapDomain&,int area,std::uint32_t seed) const;
    int tangentExit=0;
    void PlanPassages(const HeightField&,const struct StartPlan&,int highways,int waterArea);
    void PlanRiverCrossings(const HeightField&,const struct WaterPlan&,int highways);
    std::vector<RegionSpan> ValleyFloor(const HeightField&,const WaterPlan&) const;
    double PassageDistance(Point p,bool water) const;
    std::vector<std::pair<Point,Point>> HighwayChords(const MapDomain&) const;
    std::array<double,Count> Envelope(double x,double y,bool water,bool relief) const;
    std::string_view roads,resources;
    static constexpr std::string_view lands[]={"open","edge","ridges","massif","valleys","capes","terraces","ranges","incised"};
    static constexpr std::string_view waters[]={"dry","bay","reaches","through","lakes","sea","loop","fork","split","arcs","inflow","islands","watershed"};
    static constexpr std::string_view growths[]={"plain","spur","notch","join","compound"};
    static constexpr std::string_view operations[]={"original","pool","branch","bar","cutback"};
    void Draw(const HeightField&,std::uint32_t seed,int cliffs,int water,int wave,int players,
        int islands,bool inward,bool forceInward,double dirX,double dirY,bool catchment=false,double homeRadius=0.);
    double Score(Point p,bool water,int tier=0) const;
    void Save(const std::filesystem::path&) const;
    int Relief(HeightField&,int density,std::uint32_t seed,int waterArea,
        std::vector<RegionGuide>&,const ContactPlanner&);
    int GrowRanges(HeightField&,int density,std::uint32_t seed,int waterArea,
        std::vector<RegionGuide>&,const ContactPlanner&,ContactPlanner::Spans shore,
        bool belt,std::vector<std::size_t> parents={});
    using Band=ContactPlanner::Face;
    using Bands=std::vector<Band>;
    struct BandSurvey {
        bool water;
        int tier,target,room=0,selected=0,spaced=0,grouped=0;
        struct Face {
            Point first;
            int area,visible,overlap,next,output;
        };
        std::vector<Face> faces;
    };
    std::vector<BandSurvey> surveys;
    void SaveSurveys(const std::filesystem::path&) const;
    Bands Boundaries(const HeightField&,std::uint32_t seed,int area,bool water,int tier,
        const std::function<bool(Point)>& eligible,const std::vector<Contour>* parent=nullptr,bool open=false,
        int density=0,std::span<const Point> riverBanks={});
};
}
