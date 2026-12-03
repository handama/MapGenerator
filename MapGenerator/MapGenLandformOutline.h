#pragma once
#include "MapGenHillSurface.h"
#include "MapGenControls.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace MapGenLandformOutline
{
    using Silhouette = std::vector<std::pair<int,int>>;

    // Compare the occupied crest, independent of location, rotation and
    // reflection. Preserve its scale: a genuinely larger island is a
    // different footprint. A small centroid shift must not hide a copy.
    inline bool RepeatsSilhouette(const Silhouette& shape, const Silhouette& prior)
    {
        const auto smaller = (std::min)(shape.size(), prior.size());
        const auto larger = (std::max)(shape.size(), prior.size());
        if (smaller < 8 || 100 * smaller < 76 * larger) return false;
        const auto centroid = [](const Silhouette& points) {
            std::pair<double,double> center{};
            for (const auto [x,y] : points) { center.first += x; center.second += y; }
            return std::pair{center.first / points.size(), center.second / points.size()};
        };
        const auto [cx,cy] = centroid(shape);
        const auto [px,py] = centroid(prior);
        const std::set<std::pair<int,int>> occupied(prior.begin(),prior.end());
        for (bool swap : {false,true}) for (int sx : {-1,1}) for (int sy : {-1,1}) {
            const double tx = px - sx * (swap ? cy : cx), ty = py - sy * (swap ? cx : cy);
            for (int dx : {static_cast<int>(std::floor(tx)),static_cast<int>(std::ceil(tx))})
                for (int dy : {static_cast<int>(std::floor(ty)),static_cast<int>(std::ceil(ty))}) {
                    size_t overlap = 0;
                    for (const auto [x,y] : shape)
                        overlap += occupied.count({sx * (swap ? y : x) + dx,sy * (swap ? x : y) + dy});
                    if (100 * overlap >= 76 * (shape.size() + prior.size() - overlap)) return true;
                }
        }
        return false;
    }

    // A shape made of grid edits cannot be scaled fractionally in every
    // cell. Keep a stable fraction of optional sites as the rate is lowered.
    inline bool WaveSite(uint32_t rank, double wave)
    {
        return (rank >> 16) < wave * 65536.;
    }

    // Draw two independent multipliers every 20 map cells. Smooth their
    // transitions and integrate the frequency so the noise phase never
    // jumps when the rate changes. All stations are measured before noise.
    class LocalVariation
    {
    public:
        static constexpr double Spacing = 20.;
        // gain is the local slider value after family mapping. The second
        // phase integrates that gain for broad bends, independent of the
        // pre-existing small-scale frequency noise.
        struct Sample {
            double amplitude=0., frequency=0., phase=0., gain=1., gainPhase=0.;
            double course = 0.; // Signed lateral displacement of the continuing bank.
            double legacyWave = 0.; // Part of the native contour offered the full-wave guide.
            // Relative activity selects the kind of native bend. The absolute
            // displacement still uses gain, including the CLI family limits.
            double Activity() const { return gain>0. ? std::sqrt(amplitude*frequency)/gain : 0.; }
        };

        explicit LocalVariation(uint32_t seed, double loopLength = 0., MapGenControls::WaveRange wave = 1.)
            : seed_(seed), loopLength_(loopLength), wave_(wave), last_(static_cast<int>(std::ceil(loopLength / Spacing))) {}

        Sample At(double station) const
        {
            if (wave_.base == 0.) return {0.,0.,0.,0.,0.};
            const double lap = last_ ? std::floor(station / loopLength_) : 0.;
            const double at = station - lap * loopLength_;
            int segment = static_cast<int>(std::floor(at / Spacing));
            if (last_) segment = (std::min)(segment, last_ - 1);
            const auto a = Knot(segment), b = Knot(segment + 1);
            const double width = last_ && segment == last_ - 1 ? loopLength_ - segment * Spacing : Spacing;
            const double along = at - segment * Spacing;
            const double transition = (std::min)(width, Transition);
            // Most of each reach keeps its sampled value. Only the last
            // few cells ease into the next reach, retaining quiet spans.
            const double t = std::clamp((along - width + transition) / transition, 0., 1.);
            const double fade = t * t * (3. - 2. * t);
            const double integral = t * t * t * (1. - .5 * t);
            const auto blend = [fade](double a, double b) { return a + (b-a)*fade; };
            const auto advance = [&](double a, double b) { return a*along + transition*(b-a)*integral; };
            const auto pulse=Accent(a,width,along);
            auto phase = a.phase + advance(a.frequency,b.frequency) + (a.gain-a.frequency)*pulse.integral;
            auto gainPhase = a.gainPhase + advance(a.gain,b.gain);
            if (lap) {
                const auto end = Knot(last_);
                phase += lap * end.phase;
                gainPhase += lap * end.gainPhase;
            }
            const double fraction=along/width;
            const double drift=fraction*fraction*(3.-2.*fraction);
            // A short burst can carry the bank to its next material offset.
            // Some of the motion continues outside the burst, so its two
            // shoulders need not resume on the same line or run parallel.
            const double progress=width>Transition ? drift+(pulse.step-drift)*a.shiftShare : drift;
            return {blend(a.amplitude,b.amplitude)+(a.gain-a.amplitude)*pulse.height,
                blend(a.frequency,b.frequency)+(a.gain-a.frequency)*pulse.height,
                phase,blend(a.gain,b.gain),gainPhase,a.course+(b.course-a.course)*progress,blend(a.legacyWave,b.legacyWave)};
        }

    private:
        static constexpr double Transition = 4.;

        struct KnotSample : Sample {
            double accentWidth=0., accentPosition=0., strength=0., shiftShare=0.;
        };
        struct Pulse { double height, integral, step; };

        // The pulse fits in the flat part of a gain interval, keeping the
        // slider within its original range. Integrate the same smooth quartic
        // used for the instantaneous frequency. This keeps phases continuous
        // on closed coasts, at negative river stations and across short laps.
        static Pulse Accent(const KnotSample& knot,double width,double along) {
            const double room=(std::max)(0.,width-Transition);
            const double span=(std::min)(knot.accentWidth,room);
            if(span<=0.) return {};
            const double t=std::clamp((along-(room-span)*knot.accentPosition)/span,0.,1.);
            const double square=t*t, edge=t*(1.-t);
            return {knot.strength*16.*edge*edge,
                knot.strength*span*16.*square*t*(1./3.-.5*t+square*.2),
                square*(3.-2.*t)};
        }

        KnotSample Draw(int index) const
        {
            // Use the first multiplier at the closing port of a loop.
            if (last_ && index == last_) index = 0;
            const auto draw = [&](uint32_t salt) { return (MapGenHills::Hash(index, 0, seed_ ^ salt) >> 16) / 65535.; };
            const double gain = wave_.Sample(draw(0x83D4F17u));
            // A shared activity draw lets both amplitude and rate stay high
            // across neighbouring reaches. Independent details keep them from
            // rising and falling in lockstep. Individual reaches can also
            // depart from their neighbours. There is no alternating schedule.
            const int groupSize=2+static_cast<int>((seed_>>8)%3);
            const int group=static_cast<int>(std::floor((index+int(seed_%groupSize))/double(groupSize)));
            const double region=(MapGenHills::Hash(group,19,seed_^0x68057u)>>16)/65535.;
            const double rawActivity=draw(0x9715u)<.34 ? draw(0x6A23u) : region;
            // Bias the existing seeded distribution while retaining its order
            // and both ends. A lively map still has patches of calm terrain.
            const double activity=(std::min)(1.,rawActivity+wave_.detail*rawActivity*(1.-rawActivity));
            const double low=activity<.28 ? .04 : activity>.65 ? .70 : .24;
            const double high=activity<.28 ? .27 : activity>.65 ? 1. : .80;
            KnotSample k;
            k.gain=gain;
            k.amplitude=gain*(low+(high-low)*draw(0xF20166Du));
            k.frequency=gain*(low+(high-low)*draw(0x2CA4B7u));
            k.course=gain*(2.*draw(0x9A9Du)-1.);
            // Select complete stretches on the same arclength ruler used
            // for gain and activity. A run of equal draws can extend the
            // same treatment into the next interval. The midpoint has no
            // special offers and retains its existing contour.
            k.legacyWave=draw(0x58EC3u)<wave_.detail*(.34+.24*rawActivity) ? 1. : 0.;
            const double accentChance=(rawActivity<.28 ? .46 : .27)+.20*wave_.detail;
            if(draw(0xAD37u)<accentChance) {
                // Keep the same seeded locations at the midpoint. Higher
                // settings admit more accents and concentrate their turns.
                k.accentWidth=(5.+6.*draw(0x7C47u))*(1.-.15*wave_.detail);
                k.accentPosition=draw(0xCC91u);
                k.strength=.65+.35*draw(0x991Fu);
                k.shiftShare=.35+.48*draw(0x6F31u);
            }
            return k;
        }

        KnotSample Knot(int index) const
        {
            const int direction = index < 0 ? -1 : 1;
            auto& knots = index < 0 ? behind_ : ahead_;
            if (knots.empty()) knots.push_back(Draw(0));
            const auto target = static_cast<size_t>(std::abs(index));
            while (knots.size() <= target) {
                const int next = static_cast<int>(knots.size()) * direction;
                auto sample = Draw(next);
                const double width = last_ && next == last_ ? loopLength_ - (next - 1) * Spacing : Spacing;
                const double start = direction > 0 ? knots.back().frequency : sample.frequency;
                const double end = direction > 0 ? sample.frequency : knots.back().frequency;
                const auto& left=direction>0 ? knots.back() : sample;
                const double advance = width * start + .5 * (std::min)(width,Transition) * (end - start)
                    +(left.gain-left.frequency)*Accent(left,width,width).integral;
                sample.phase = knots.back().phase + direction * advance;
                const double from = direction > 0 ? knots.back().gain : sample.gain;
                const double to = direction > 0 ? sample.gain : knots.back().gain;
                sample.gainPhase = knots.back().gainPhase + direction*(width*from + .5*(std::min)(width,Transition)*(to-from));
                knots.push_back(sample);
            }
            return knots[target];
        }

        uint32_t seed_;
        double loopLength_;
        MapGenControls::WaveRange wave_;
        int last_;
        // Each generator draft owns its table. Populate only the 20-cell
        // knots it reaches, including negative material coordinates.
        mutable std::vector<KnotSample> ahead_, behind_;
    };

    // Continuous displacement in map cells. Close knots can make a lively
    // reach. Consecutive knots can stay on the same side, so the next bend
    // need not repeat the previous one in mirror image.
    inline double BankShoulder(double station,uint32_t seed)
    {
        const auto knot=[&](int id) {
            const unsigned h=MapGenHills::Hash(id,0,seed);
            const double x=5.5*id + (static_cast<int>(h%39)-19)*.1;
            const double height=.44+((h>>8)%19)*.031;
            const bool positive=(id%2==0) != ((h>>24)<43u);
            return std::pair<double,double>{x, positive ? height : -height};
        };
        int id=static_cast<int>(std::floor((station-1.6)/5.5));
        auto a=knot(id), b=knot(id+1);
        if(station>b.first) { a=b; b=knot(id+2); }
        const double t=(station-a.first)/(b.first-a.first);
        return a.second+(b.second-a.second)*t*t*(3-2*t);
    }

    inline double BankNoise(double x, double y, uint32_t seed, double wave = 1.)
    {
        if (wave == 0.) return 0.;
        x *= wave;
        y *= wave;
        return wave * (.72*MapGenHills::Noise(x,y,seed)
            + .28*MapGenHills::Noise(2.17*x+2.3,2.17*y-.7,seed ^ 0x5B0A1u));
    }

    // A shoreline conflict has one physical clearance and a larger
    // preferred setback. Sample the latter on the scale of the terrain
    // sharing that coast, independently of the native tile variation.
    inline double PreferredBankGap(int x, int y, double width, double clearance, uint32_t seed)
    {
        const double period = std::clamp(width*.70,12.,44.);
        const double shift = std::clamp(.52+1.18*BankNoise(x/period+.47,y/period-.62,seed),0.,1.);
        return clearance + std::clamp(width*.30,0.,20.-clearance)*shift;
    }

    // Lower scores are preferred by a connected land or water grower. Sample
    // the continuous field before allocating area or composing native tiles.
    // The three channels are seeded independently and each has two octaves.
    class OutlineField
    {
    public:
        OutlineField(double width, double height, double bearing, int family, uint32_t seed)
            : cs_(std::cos(bearing)), sn_(std::sin(bearing))
        {
            const double limit = (std::min)(width, height);
            const double aspect = (family == 1 || family == 6 ? .62 : .76) + ((seed >> 20) % 22) / 100.;
            along_ = limit * (.91 + ((seed >> 10) % 11) / 100.);
            across_ = along_ * aspect;
            const uint32_t key = MapGenHills::Hash(family,4,seed);
            const double massifScale = .82 + (key & 31u) / 100.;
            const double erosionScale = 1.02 + ((key >> 5) & 63u) / 100.;
            const double ridgeScale = .85 + ((key >> 11) & 63u) / 100.;
            const double erosionBias = ((key >> 17) & 31u) / 100. - .12;
            const double ridgeBias = ((key >> 22) & 31u) / 100. - .15;
            double extentX = 1., extentY = 1.;
            for (int row = 0; row < Grid; ++row) for (int column = 0; column < Grid; ++column) {
                const double u = (column - Center) / StepsPerUnit;
                const double v = (row - Center) / StepsPerUnit;
                const double mass = Octaves(massifScale*u+.37,massifScale*v-.63,key ^ 0x4FD61u);
                const double erosion = Ease((Octaves(erosionScale*u-.31,erosionScale*v+.73,
                    key ^ 0x59D19u) + erosionBias) / .48);
                const double foldedRidge = 1. - Ease(std::abs(Octaves(ridgeScale*v+.61,
                    ridgeScale*u+.29,key ^ 0x3EB17u) + ridgeBias) / .42);
                // An eroded region suppresses the ridge and can open a
                // valley across a high score in the mass channel. The same
                // ridge can form a shoulder, a connection or a saddle.
                const double preference = .96 + 1.85*mass + (.90-.67*erosion)*(foldedRidge-.42)
                    - .69*erosion*(1.14-.68*foldedRidge);
                // A gradual size penalty keeps the shape in its search
                // window. Cut its contour only after composing all three fields.
                const double score = 1. + u*u + v*v - preference;
                scores_[row*Grid+column] = static_cast<float>(score);
                if (score > 1.) continue;
                const double x = along_*u, y = across_*v;
                extentX = (std::max)(extentX, std::abs(x*cs_ - y*sn_));
                extentY = (std::max)(extentY, std::abs(x*sn_ + y*cs_));
            }
            const double scale = (std::min)({1.,width/extentX,height/extentY});
            along_ *= scale;
            across_ *= scale;
        }

        double Score(double x, double y, double shoulder) const {
            const double u = (x*cs_ + y*sn_) / along_;
            const double v = (y*cs_ - x*sn_) / across_;
            const double column = std::clamp(Center+u*StepsPerUnit,0.,Grid-1.);
            const double row = std::clamp(Center+v*StepsPerUnit,0.,Grid-1.);
            const int ix = (std::min)(Grid-2,static_cast<int>(column));
            const int iy = (std::min)(Grid-2,static_cast<int>(row));
            const auto interpolate = [](double from, double to, double t) { return from+(to-from)*t; };
            const double top = interpolate(scores_[iy*Grid+ix],scores_[iy*Grid+ix+1],column-ix);
            const double bottom = interpolate(scores_[(iy+1)*Grid+ix],scores_[(iy+1)*Grid+ix+1],column-ix);
            const double edgeU = (column-Center)/StepsPerUnit, edgeV = (row-Center)/StepsPerUnit;
            // Outside the cached field continue the size penalty. Existing
            // contour detail can move the cutoff by a few physical cells.
            return interpolate(top,bottom,row-iy) + (u*u-edgeU*edgeU) + (v*v-edgeV*edgeV) - 1.85*shoulder/across_;
        }

    private:
        static constexpr int Grid = 25;
        static constexpr int Center = (Grid-1)/2;
        static constexpr double StepsPerUnit = 8.;

        static double Ease(double value) {
            const double t = std::clamp(value,0.,1.);
            return t*t*(3.-2.*t);
        }
        static double Octaves(double u, double v, uint32_t seed) {
            return .76*MapGenHills::Noise(u,v,seed)
                + .24*MapGenHills::Noise(2.*u+.41,2.*v-.77,seed ^ 0xC2793u);
        }
        double cs_, sn_, along_, across_;
        std::array<float,Grid*Grid> scores_{};
    };

    struct RiverSection { int cells; double left; };

    // Radius on each bank of an already planned river. Its center remains
    // open, so branch, bridge and waterfall planners survey the same course
    // that the carver stamped. A shared long wave moves the channel sideways;
    // independent shoulders change its width without mirrored banks.
    class RiverBanks
    {
    public:
        explicit RiverBanks(uint32_t seed, MapGenControls::WaveRange wave = 1.)
            : seed_(seed), wave_(wave), left_(seed ^ LeftSalt, 0., wave), right_(seed ^ RightSalt, 0., wave) {}

        RiverSection At(int cells, int station, bool soften = true) const
        {
            const double half = (cells - 1) * .5;
            const double taper = std::clamp(station / 10., 0., 1.);
            const double room = (std::min)(5.5, (std::max)(0., half - 1.25)) * taper;
            if (room == 0. || wave_.base == 0.) return {cells, half};
            const auto center = left_.At(station);
            const double drift = .55 * center.gain * BankNoise(center.gainPhase / 26. + .571*wave_.base, 1.73*wave_.base, seed_);
            const auto shoulder = [&](uint32_t lane, const LocalVariation& variation) {
                const auto local = variation.At(station);
                const double position = (soften ? local.phase : local.gainPhase) * (.72 + ((lane >> 20) % 27) * .01);
                return wave_.ShoulderDisplacement(local.Activity()) *
                    ((soften ? local.amplitude : .5*(local.gain+local.amplitude)) *
                    BankShoulder(position + (lane % 643) * .09, lane) + .46*local.course);
            };
            const double left = half + room * std::clamp(drift + .68 * shoulder(seed_ ^ LeftSalt, left_), -1., 1.);
            const double right = half + room * std::clamp(-drift + .68 * shoulder(seed_ ^ RightSalt, right_), -1., 1.);
            const int width = (std::max)(1, static_cast<int>(std::lround(left + right + 1)));
            return {width, .5 * (width - 1 + left - right)};
        }

    private:
        static constexpr uint32_t LeftSalt = 0x58A17u, RightSalt = 0x1C5B9u;
        uint32_t seed_;
        MapGenControls::WaveRange wave_;
        LocalVariation left_, right_;
    };

    // Bend the material coordinates of a whole island or massif. Each shear
    // shifts one coordinate by a function of the other. It has an exact inverse
    // and a unit Jacobian, even when adjacent bends point in opposite directions.
    // Consequently the continuous field can move a neck without cutting it;
    // the caller still proves connectivity and room after rasterization.
    class LandformWarp
    {
    public:
        LandformWarp(double span, double maximumStation, uint32_t seed, MapGenControls::WaveRange wave = 1.)
        {
            if (wave.base == 0.) return;
            const double room = std::clamp((span - 3.) / 16., 0., 1.);
            const double broad = room * std::clamp(span * .24, 2., 12.);
            const double middle = room * 4.6;
            const double angle = (seed % 6283) * .001;
            cosine_ = std::cos(angle);
            sine_ = std::sin(angle);
            // The first shift can change the station of the second, and the
            // second that of the third. Include their maximum excursions.
            extent_ = static_cast<int>(std::ceil(maximumStation + 3 * (broad + middle*wave.ShoulderDisplacement(1.)))) + 3;
            for (size_t i = 0; i < lanes_.size(); ++i) {
                const uint32_t salt = MapGenHills::Hash(static_cast<int>(i), 13, seed);
                const LocalVariation variation(salt, 0., wave);
                const double phase = (salt % 817) * .117;
                const double reach = std::clamp(span * .76, 16., 43.) + ((salt >> 12) % 6);
                const double rate = .76 + ((salt >> 20) % 17) * .01;
                auto& samples = lanes_[i];
                samples.reserve(2 * extent_ + 1);
                for (int station = -extent_; station <= extent_; ++station) {
                    const auto local = variation.At(station);
                    const double longBend = MapGenHills::Noise(local.gainPhase / reach + phase, .417, salt);
                    const double nearBend = BankShoulder(local.phase * rate + phase, salt);
                    samples.push_back(static_cast<float>((i == 2 ? .61 : 1.) *
                        (local.gain * broad * longBend + middle * wave.ShoulderDisplacement(local.Activity())
                        * (local.amplitude * nearBend + .62*local.course))));
                }
            }
            // Keep a site's surveyed center on its original supporting land.
            const auto origin = Warp(0., 0.);
            originX_ = origin.first;
            originY_ = origin.second;
        }

        std::pair<double,double> At(double x, double y) const
        {
            if (!extent_) return {x, y};
            const auto p = Warp(x, y);
            return {p.first - originX_, p.second - originY_};
        }

    private:
        double Offset(size_t lane, double station) const
        {
            const double at = std::clamp(station + extent_, 0., 2. * extent_ - 1.);
            const int i = static_cast<int>(at);
            const auto& samples = lanes_[lane];
            return samples[i] + (at - i) * (samples[i + 1] - samples[i]);
        }

        std::pair<double,double> Warp(double x, double y) const
        {
            double u = cosine_ * x + sine_ * y;
            double v = cosine_ * y - sine_ * x;
            u += Offset(0, v);
            v += Offset(1, u);
            u += Offset(2, v);
            return {cosine_ * u - sine_ * v, sine_ * u + cosine_ * v};
        }

        std::array<std::vector<float>,3> lanes_;
        int extent_ = 0;
        double cosine_ = 1., sine_ = 0., originX_ = 0., originY_ = 0.;
    };

    // A contour feature has two independent shoulders and an off-center
    // deepest point. Its caller sets the width and depth from the available
    // bank, and can leave a short engineered mouth outside the interval.
    struct BankProfile
    {
        explicit BankProfile(uint32_t seed, double wave = 1.)
            : peak(.5+wave*((.31+((seed>>7)%39)*.01)-.5)), entry(seed%3), exit((seed>>3)%3), salt(seed), wave(wave)
        {}

        double At(double position) const
        {
            if (position <= 0.0 || position >= 1.0) return 0.0;
            const bool before = position < peak;
            const double t = before ? position / peak : (1.0 - position) / (1.0 - peak);
            const double shoulder = t * t * (3.0 - 2.0 * t);
            double room;
            switch (before ? entry : exit) {
            case 0: room = shoulder*shoulder; break;
            case 1: room = shoulder; break;
            default: room = shoulder*(2.0-shoulder); break;
            }
            // The taper joins the old ends. Coherent noise decides where
            // the body is full, pinched or offset within that room.
            if (wave != 1.) room = shoulder + wave * (room - shoulder);
            const double sample = BankNoise(position*(1.9+((salt>>22)%11)*.14),.61,salt,wave);
            return room*std::clamp(.97+sample*1.38,.48,1.22);
        }

        double peak;
        unsigned entry, exit;
        uint32_t salt;
        double wave;
    };

    // Maximal solid rectangles suffice: expanding either rectangle inside
    // the island can only improve its coverage. Work in tile coordinates
    // so the result does not depend on the isometric projection.
    inline bool FitsTwoRectangles(const std::vector<std::pair<int,int>>& cells,
                                  int left, int top, int width, int height, int tolerance = 0)
    {
        if (cells.empty()) return true;
        struct Rect {
            int left, top, right, bottom;
            int Area() const { return (right-left+1)*(bottom-top+1); }
        };
        const int target = static_cast<int>(cells.size()) - tolerance;
        std::vector<uint8_t> filled(width*height);
        for (const auto [x,y] : cells) filled[x-left+(y-top)*width] = 1;
        const auto rowFits = [&](int row,int x,int end) {
            return row >= 0 && row < height && std::all_of(filled.begin()+row*width+x,
                filled.begin()+row*width+end,[](uint8_t cell) { return cell != 0; });
        };
        std::vector<Rect> rectangles;
        for (int first = 0; first < height; ++first) {
            std::vector<uint8_t> columns(width,1);
            for (int last = first; last < height; ++last) {
                bool occupied = false;
                for (int x = 0; x < width; ++x) {
                    columns[x] &= filled[last*width+x];
                    occupied |= columns[x] != 0;
                }
                if (!occupied) break;
                for (int end = 0; end < width;) {
                    if (!columns[end]) { ++end; continue; }
                    const int x = end++;
                    while (end < width && columns[end]) ++end;
                    if (rowFits(first-1,x,end) || rowFits(last+1,x,end)) continue;
                    const Rect box{x,first,end-1,last};
                    if (box.Area() >= target) return true;
                    for (const auto& other : rectangles) {
                        const int w = (std::min)(box.right,other.right) - (std::max)(x,other.left) + 1;
                        const int h = (std::min)(last,other.bottom) - (std::max)(first,other.top) + 1;
                        const int overlap = (std::max)(0,w)*(std::max)(0,h);
                        if (box.Area()+other.Area()-overlap >= target) return true;
                    }
                    rectangles.push_back(box);
                }
            }
        }
        return false;
    }

    // An open, tapered stroke attached to a contour. After crossing the
    // rim it can sweep along the bank or turn back toward it.
    struct Bend
    {
        struct Knot { double u, v, radius; };
        std::array<Knot, 4> knots;
        size_t count;
        double grain = 0.0;
        double grainRate = 1.0;
        uint32_t salt = 0;

        Bend(double depth, double halfWidth, uint32_t seed, double wave = 1.)
        {
            const double sign = seed & 1 ? 1.0 : -1.0;
            const double elbow = wave * (((seed >> 4) % 9) * .16 - .64);
            const double reach = wave * (1.25 + ((seed >> 12) % 8) * .16) * halfWidth;
            const double taper = .69 + ((seed >> 20) % 7) * .045;
            const double tipDepth = depth - halfWidth * taper;
            const bool hook = wave > 0. && depth >= 8.0 && (seed >> 24) % 3 != 0;
            knots = {{{-sign * elbow * halfWidth, -halfWidth * 1.25, halfWidth * 1.08},
                      {sign * elbow * halfWidth, tipDepth * .76, halfWidth},
                      {sign * reach, tipDepth, halfWidth * taper},
                      {sign * (reach + halfWidth * .63), tipDepth - halfWidth * .57, halfWidth * .70}}};
            count = hook ? knots.size() : knots.size() - 1;
            if (wave > 0. && depth >= 9.0 && halfWidth >= 3.0) {
                // Keep the attachment at the original contour. Independent
                // noise in the interior moves the axis and changes both
                // reach and thickness before testing any map cells.
                for (size_t i = 1; i < count; ++i) {
                    auto& point = knots[i];
                    const double step = static_cast<double>(i)/(count-1);
                    point.u += 2.1*halfWidth*BankNoise(step*1.67,.44,seed ^ 0x198Du,wave);
                    point.v += .56*depth*BankNoise(step*1.67,1.78,seed ^ 0xA71Fu,wave);
                    point.radius *= 1.0+.67*BankNoise(step*1.67,.92,seed ^ 0xC096u,wave);
                    point.radius = (std::min)(point.radius,.80*depth);
                    point.v = std::clamp(point.v,0.0,depth-point.radius);
                }
                grain = wave * (std::min)(2.6,.28*halfWidth+.09*depth);
                grainRate = wave;
                salt = seed ^ 0x14BA7u;
            }
        }

        double Extent() const
        {
            double reach = 0;
            for (size_t i = 0; i < count; ++i)
                reach = (std::max)(reach, std::hypot(knots[i].u, knots[i].v) + knots[i].radius);
            return reach+grain;
        }

        double Distance(double u, double v) const
        {
            double distance = 1e6;
            for (size_t i = 1; i < count; ++i) {
                const auto& from = knots[i - 1];
                const auto& to = knots[i];
                const double x = u - from.u, y = v - from.v;
                const double du = to.u - from.u, dv = to.v - from.v;
                const double length = du * du + dv * dv;
                const double t = length > 0. ? std::clamp((x * du + y * dv) / length, 0.0, 1.0) : 0.;
                const double width = from.radius + t * (to.radius - from.radius);
                distance = (std::min)(distance, std::hypot(x - t * du, y - t * dv) - width);
            }
            // Sample the contour itself only close to the shaped rim.
            // Interior cells do not need either noise evaluation.
            if (grain && std::abs(distance) < 1.5*grain) {
                const double blend = (std::min)(1.0,3.0-2.0*std::abs(distance)/grain);
                distance += blend*grain*BankNoise(grainRate*u/5.25,grainRate*v/5.25,salt);
            }
            return distance;
        }
    };

    // Positions and wavelengths are expressed in cells. The longer fold
    // remains legible on a wide shore, while the shorter features keep it
    // from becoming a stretched copy of a small shoreline.
    inline double BankDetail(double along, double across, double strength, uint32_t seed,
        const LocalVariation& variation)
    {
        const auto local = variation.At(along);
        return strength * 3.4 * (local.amplitude * BankNoise(local.phase / 6., across / 6., seed)+.48*local.course);
    }

    using XY = std::pair<int,int>;

    template<class Wet, class Dry, class Rank>
    std::vector<XY> PlanRiverBankPools(const std::vector<const std::vector<XY>*>& courses,
        const std::vector<XY>& crossings, int width, int crossingHalfReach, int minimumReach,
        uint32_t seed, const Wet& wet, const Dry& dry, const Rank& hash, int bankDrift = 0,
        bool broadBends = false,double gain = 1.)
    {
        if (gain == 0.) return {};
        struct Reach {
            bool alongX;
            int bank, outward, first, last, crossingEnd;
            std::vector<int> bankByStation;

            int BankAt(int along) const { return bankByStation.empty() ? bank : bankByStation[along-first]; }
        };
        std::vector<Reach> reaches;
        std::set<std::tuple<bool,int,int,int>> surveyed;
        const auto at = [](bool alongX, int along, int across) {
            return alongX ? XY{along,across} : XY{across,along};
        };
        const auto surveyReach = [&](bool alongX, int bank, int outward, int first, int last,
                                      const std::vector<int>& banks) {
            const int length = last-first+1;
            if (length < minimumReach) return;
            const auto bankAt = [&](int step) { return banks.empty() ? bank : banks[step-first]; };
            const auto record = [&](int begin, int end, int crossingEnd) {
                Reach reach{alongX,bank,outward,begin,end,crossingEnd,{}};
                if (!banks.empty()) reach.bankByStation.assign(banks.begin()+begin-first,banks.begin()+end-first+1);
                reaches.push_back(std::move(reach));
            };
            if (length < 30 || width < 8 || crossings.empty()) {
                record(first,last,0);
                return;
            }
            const auto protectedStation = [&](int step) {
                return std::any_of(crossings.begin(),crossings.end(),[&](XY crossing) {
                    const int along = alongX ? crossing.first : crossing.second;
                    const int across = alongX ? crossing.second : crossing.first;
                    return std::abs(step-along) <= crossingHalfReach+2 && std::abs(bankAt(step)-across) <= width/2+8;
                });
            };
            // The transverse bridge only needs its straight landing and
            // two adjacent native shore cells. Only split long reaches
            // with room for a distinct pool outside that interval.
            for (int begin = first; begin <= last;) {
                while (begin <= last && protectedStation(begin)) ++begin;
                int end = begin;
                while (end <= last && !protectedStation(end)) ++end;
                if (end-begin >= 8) {
                    const int crossingEnd = end <= last ? 1 : (begin > first ? -1 : 0);
                    record(begin,end-1,crossingEnd);
                }
                begin = end+1;
            }
        };
        const auto follow = [&](const std::vector<XY>& course) {
            for (size_t i = 6; i + 6 < course.size(); i += 2) {
                const auto [x,y] = course[i];
                const auto [ax,ay] = course[i-6];
                const auto [bx,by] = course[i+6];
                const bool alongX = std::abs(bx-ax) >= std::abs(by-ay);
                const int along = alongX ? x : y, across = alongX ? y : x;
                if (!wet({x,y})) continue;
                for (int outward : {-1,1}) {
                    int depth = 0;
                    while (depth < 24 && wet(at(alongX,along,across+(depth+1)*outward))) ++depth;
                    if (depth < 2 || depth == 24) continue;
                    const int bank = across + depth*outward;
                    if (surveyed.count({alongX,bank,outward,along})) continue;
                    const auto edge = [&](int step, int outer) {
                        return wet(at(alongX,step,outer)) && wet(at(alongX,step,outer-2*outward))
                            && dry(at(alongX,step,outer+outward));
                    };
                    if (!edge(along,bank)) continue;
                    int first = along, last = along;
                    std::vector<int> banks;
                    if (bankDrift) {
                        const auto extend = [&](int& from, int direction, std::vector<int>& offsets) {
                            int previous = bank;
                            for (;;) {
                                const int next = from+direction;
                                std::optional<int> outer;
                                for (const int change : {0,-outward,outward}) {
                                    const int candidate = previous+change;
                                    if (std::abs(candidate-bank) <= bankDrift && edge(next,candidate)) {
                                        outer = candidate;
                                        break;
                                    }
                                }
                                if (!outer) break;
                                previous = *outer;
                                offsets.push_back(previous);
                                from = next;
                            }
                        };
                        // Follow a gently stepping bank one row at a time.
                        // A sharp turn or a missing dry collar ends this reach.
                        extend(first,-1,banks);
                        std::reverse(banks.begin(),banks.end());
                        banks.push_back(bank);
                        extend(last,1,banks);
                    } else {
                        while (edge(first-1,bank)) --first;
                        while (edge(last+1,bank)) ++last;
                    }
                    for (int step = first; step <= last; ++step)
                        surveyed.emplace(alongX,banks.empty() ? bank : banks[step-first],outward,step);
                    surveyReach(alongX,bank,outward,first,last,banks);
                }
            }
        };
        size_t stations = 0;
        for (const auto* course : courses) {
            stations += course->size();
            follow(*course);
        }
        std::stable_sort(reaches.begin(),reaches.end(),[](const Reach& a, const Reach& b) {
            return a.last-a.first > b.last-b.first;
        });

        // A few broad, shallow pools interrupt long raw banks before TMP
        // fitting. Keep both shoulders and the required crossing approaches
        // dry. Plan every pool against the same bed before applying any.
        const bool wideNetwork = (broadBends || stations >= 240) && width >= 8;
        const size_t allowance = (std::max)(size_t{30},stations*width/(broadBends ? 12 : wideNetwork ? 34 : 48));
        std::set<XY> planned;
        for (const auto& reach : reaches) {
            const auto& [alongX,bank,outward,first,last,crossingEnd,bankByStation] = reach;
            const int length = last-first+1;
            const auto roll = hash(bank,first,seed ^ (alongX ? 0x83D23u : 0xB350Eu));
            if (!WaveSite(roll,gain)) continue;
            const bool reverse = (roll>>5)&1;
            // Long merged banks need uneven shoulders. Taking exactly
            // two steps per depth gives the native fitter the same offset
            // tile several times in a row.
            constexpr std::array<std::array<int,3>,2> shoulderSteps{{{{2,5,6}},{{3,4,6}}}};
            const auto& breaks = shoulderSteps[(roll>>12)&1];
            const auto surveyPool = [&](int opening, int depth, bool broad) -> std::vector<XY> {
                const int start = crossingEnd > 0 ? last-opening : crossingEnd < 0 ? first+1
                    : first+(length-opening)/2+static_cast<int>(roll%3)-1;
                const int end = start+opening-1;
                const BankProfile profile(roll,gain);
                std::vector<XY> pool;
                for (int step = start; step <= end; ++step) {
                    const int rise = reverse ? end-step : step-start;
                    const int fall = opening-1-rise;
                    const int taper = minimumReach >= 24 ? 1+static_cast<int>(std::count_if(breaks.begin(),breaks.end(),
                        [fall](int step) { return fall >= step; })) : (fall+2)/2;
                    const int nominalExtension = broad
                        ? static_cast<int>(std::lround(depth*profile.At(static_cast<double>(rise)/(opening-1))))
                        : (std::min)({depth,rise+1,taper});
                    const int extension = static_cast<int>(std::lround(gain*nominalExtension));
                    if (!extension) continue;
                    for (int offset = 1; offset <= extension+4; ++offset) {
                        const auto point = at(alongX,step,reach.BankAt(step)+offset*outward);
                        const bool nearCrossing = !crossingEnd && std::any_of(crossings.begin(),crossings.end(),[&](XY crossing) {
                            return std::abs(crossing.first-point.first) <= 9 && std::abs(crossing.second-point.second) <= 9;
                        });
                        if (!dry(point) || planned.count(point) || nearCrossing) return {};
                        if (offset <= extension) pool.push_back(point);
                    }
                }
                if (planned.size()+pool.size() > allowance) return {};
                return pool;
            };
            // The wide pool gets one survey on a long bank with dry room.
            // A narrow approach still gets its original smaller collar.
            if (wideNetwork && !crossingEnd && length >= (broadBends ? 26 : 36)) {
                const int opening = (std::min)(length-8,17+static_cast<int>((roll>>8)%11));
                const int depth = (broadBends ? 5 : 4)+static_cast<int>((roll>>20)%3);
                const auto pool = surveyPool(opening,depth,true);
                if (!pool.empty()) {
                    planned.insert(pool.begin(),pool.end());
                    continue;
                }
            }
            const int opening = crossingEnd ? std::clamp(length-2,6,12) : std::clamp(length/2,9,14);
            const auto pool = surveyPool(opening,3+static_cast<int>((roll>>4)&1),false);
            planned.insert(pool.begin(),pool.end());
        }
        return {planned.begin(),planned.end()};
    }
}
