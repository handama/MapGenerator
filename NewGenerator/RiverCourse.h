#pragma once

#include "WaterPlan.h"

#include <span>

namespace NewGenerator
{
// Cross sections are continuous map coordinates, with cell centres at
// (x+.5,y+.5). A ribbon can enclose either a dry arc or a wet reach.
struct GuidePosition {
    double x,y;
    GuidePosition operator+(GuidePosition q) const { return {x+q.x,y+q.y}; }
    GuidePosition operator-(GuidePosition q) const { return {x-q.x,y-q.y}; }
    GuidePosition operator*(double k) const { return {x*k,y*k}; }
    Point Cell() const;
};
struct GuideSection { GuidePosition left,right; int width; };
std::vector<Contour> SectionRims(const HeightField& map,std::span<const GuideSection> sections,
    std::uint32_t seed,bool insideOnRight,std::vector<RegionSpan>* margins=nullptr);
enum class ValleyProfile { Local, Outlet, Reversible, Headwater, Estuary, CentralPool, UpperPool };
// The endpoints are outside the frame. Resample by arc length before
// measuring the banks so a bend does not absorb an extra water quota.
WaterBody SurveyRiverPath(const HeightField& map,std::span<const GuidePosition> path,
    int area,std::uint32_t seed);
enum class RiverDestination { Boundary, Basin, ThroughJunction };
// A guided reach may run between two external banks or spring on land.
// The same longitudinal walk and bank survey serve either origin.
WaterBody PlanRiverReach(const HeightField& map,int width,std::uint32_t seed,Point source,Point mouth,
    std::span<const Point> via={},int area=0,ValleyProfile profile=ValleyProfile::Local,
    RiverDestination destination=RiverDestination::Boundary,std::vector<RegionSpan>* margins=nullptr);
double SpringBend(double length,int width);
WaterBody PlanSpringRiver(const HeightField& map,int width,std::uint32_t seed,Point source,Point mouth);
WaterBody PlanWindingRiver(const HeightField& boundary,int width,int water,bool surveyLongBend,
    std::uint32_t seed,int edge,int terminalLength=0);
WaterBody PlanWindingTributary(const HeightField& boundary,int width,std::uint32_t seed,
    Point inlet,Point target,std::span<const Point> trunk,std::span<const Point> via={},int area=0,
    ValleyProfile profile=ValleyProfile::Local);
}
