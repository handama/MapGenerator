#pragma once
#include "MapGenLandformOutline.h"
#include "MapGenHillSurface.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <utility>
#include <vector>

namespace MapGenLakes {
class Bank {
    struct Fold {
        double x, y, nx, ny, reach;
        bool bay;
        MapGenLandformOutline::Bend shape;
    };
    std::vector<Fold> folds_;
    double datum_ = 0.0, strength_ = 0.0;
    unsigned seed_ = 0;
    std::optional<MapGenLandformOutline::LandformWarp> warp_;
    std::optional<MapGenLandformOutline::LocalVariation> detail_;

public:
    template<class Field>
    void Fit(int area, unsigned seed, const Field& field, MapGenControls::WaveRange wave = 1.) {
        constexpr double Pi = 3.141592653589793;
        const double radius = std::sqrt(area / Pi);
        folds_.clear();
        warp_.reset();
        detail_.reset();
        strength_ = std::clamp((radius - 9.0) / 9.0, 0.0, 1.0);
        if (strength_ < .27 || wave.base == 0.) return;
        seed_ = seed;
        detail_.emplace(seed,0.,wave);
        // The basin and its individual folds share a coordinate system.
        // Warp the completed distance field during sampling, so an entire
        // cape and both of its shoulders can move together. Frontier growth
        // still owns the wet volume, allowed ground and spill connections.
        warp_.emplace(radius, 4 * radius, seed ^ 0x5941u,wave);

        const auto ray = [&](double nx, double ny, double level) {
            double lo = 0, hi = 4.0 * radius;
            for (int i = 0; i < 11; ++i) {
                const double mid = (lo + hi) * .5;
                if (field(mid * nx, mid * ny) <= level) lo = mid;
                else hi = mid;
            }
            return (lo + hi) * .5;
        };
        // Estimate the contour enclosing the target area so folds straddle
        // its bank, even on the long arms of an asymmetric lake.
        constexpr int Rays = 32;
        std::array<std::pair<double, double>, Rays> normals;
        for (int i = 0; i < Rays; ++i) {
            const double angle = 2 * Pi * i / Rays;
            normals[i] = {std::cos(angle), std::sin(angle)};
        }
        double lo = field(0, 0), hi = radius;
        for (int i = 0; i < 10; ++i) {
            const double middle = (lo + hi) * .5;
            double volume = 0;
            for (const auto& n : normals) {
                const double reach = ray(n.first, n.second, middle);
                volume += reach * reach;
            }
            if (volume * Pi / Rays < area) lo = middle;
            else hi = middle;
        }
        datum_ = (lo + hi) * .5;

        const double room = std::clamp((radius-20.0)/22.0,0.0,1.0);
        const int count = std::clamp(static_cast<int>(2 * Pi * radius / (24.0+8.0*room)), 2, 24);
        const double phase = 2 * Pi * (seed % 101) / 101;
        for (int i = 0; i < count; ++i) {
            const auto rank = MapGenHills::Hash(i, count, seed);
            const double angle = phase + 2 * Pi * (i + .22 * (rank % 13) / 12.0) / count;
            const double gain = detail_->At(radius*angle).gain;
            if (!MapGenLandformOutline::WaveSite(rank,gain)) continue;
            const double nx = std::cos(angle), ny = std::sin(angle);
            const double reach = ray(nx, ny, datum_);
            const double x = nx * reach, y = ny * reach;
            const double dx = field(x + 1, y) - field(x - 1, y);
            const double dy = field(x, y + 1) - field(x, y - 1);
            const double normal = std::hypot(dx, dy);
            if (normal < .01) continue;
            const bool bay = (i + seed) % 3 != 1;
            const double depth = gain * (6.7 + ((rank >> 8) % 6)) * (.66 + .34 * strength_)
                * (1.0+room*(.16+.045*((rank>>22)%8)));
            const double width = (2.9 + ((rank >> 16) % 6) * .21) * (.79 + .21 * strength_)
                * (1.0+room*(.18+.05*((rank>>5)%7)));
            if (depth < 2.) continue;
            const MapGenLandformOutline::Bend shape(depth,width,rank,gain);
            folds_.push_back({x,y,dx/normal,dy/normal,(std::max)(17.0,shape.Extent()+1.0),bay,shape});
        }
    }

    template<class Field>
    double Distance(double x, double y, const Field& field) const {
        if (warp_) {
            const auto point = warp_->At(x, y);
            x = point.first;
            y = point.second;
        }
        const double base = field(x, y);
        if (folds_.empty()) return base;
        double distance = base - datum_;
        for (const auto& fold : folds_) {
            const double dx = x - fold.x, dy = y - fold.y;
            if (std::abs(dx) > fold.reach || std::abs(dy) > fold.reach) continue;
            const double u = -dx * fold.ny + dy * fold.nx;
            const double v = (dx * fold.nx + dy * fold.ny) * (fold.bay ? -1 : 1);
            const double change = fold.shape.Distance(u, v);
            distance = fold.bay ? (std::max)(distance, -change) : (std::min)(distance, change);
        }
        return datum_ + distance + MapGenLandformOutline::BankDetail(x, y, strength_, seed_, *detail_);
    }
};

// Broad seas use several edge lobes. Leave these open-water lobes on their
// existing profile, so the basin field only changes actual lakes.
struct SeaLobe {
    struct Arm { double x, y, radius; };
    std::vector<Arm> arms;
    double radius, cosine, sine;
    unsigned seed;
    double gain;
    SeaLobe(int area, unsigned salt, MapGenControls::WaveRange wave)
        : radius(std::sqrt(area / 3.141592653589793)), seed(salt), gain(wave.base) {
        const double angle = (salt % 6283) * .001;
        cosine = std::cos(angle); sine = std::sin(angle);
        const auto add = [&](double x, double y, double r) { arms.push_back({x, y, r}); };
        switch ((salt >> 13) % 6) {
        case 0: add(-1.55, -.15, .42); add(1.65, .3, .55); break;
        case 1: add(-1.25, 0, .48); add(1.4, .15, .42); add(.1, -1.35, .4); add(-.15, 1.15, .55); break;
        case 2: add(-1.2, -.25, .85); add(1.35, .3, .8); break;
        case 3: add(-1.35, -.25, .5); add(.8, -1.3, .6); add(.65, 1.25, .46); break;
        case 4: add(-1.25, -.65, .52); add(1.2, .75, .7); add(-.5, 1.1, .4); break;
        default: add(-.85, -1.15, .7); add(1.35, -.25, .48); add(.45, 1.1, .72); break;
        }
    }

    double ProfileDistance(double dx, double dy) const {
        const double x = (dx * cosine + dy * sine) / radius;
        const double y = (-dx * sine + dy * cosine) / radius;
        const double center = .28;
        double best = std::hypot(x, y) - center;
        for (const auto& arm : arms) {
            const double t = (std::max)(0., (std::min)(1., (x * arm.x + y * arm.y) / (arm.x * arm.x + arm.y * arm.y)));
            best = (std::min)(best, std::hypot(x - t * arm.x, y - t * arm.y)
                - center - (arm.radius - center) * t);
        }
        // Broad variations change the bays without making one-cell spikes.
        const double phase = (seed >> 20) * .017;
        return radius * (best + gain * .09 * std::sin(x * 2.1 * gain + phase) * std::sin(y * 2.7 * gain - phase));
    }

};

struct Shape {
    double radius;
    MapGenLandformOutline::OutlineField basin;
    Bank bank;

    Shape(int area, unsigned seed, bool sculpt, MapGenControls::WaveRange wave)
        : radius(std::sqrt(area / 3.141592653589793)),
          basin(1.6*radius,1.6*radius,(seed % 6283)*.001,(seed >> 13) % 8,seed)
    {
        if (sculpt) bank.Fit(area, seed, [&](double x, double y) { return ProfileDistance(x, y); },wave);
    }

    double ProfileDistance(double dx, double dy) const {
        // Convert the dimensionless basin score to the same scale as the
        // shoreline folds and frontier priorities. Its cutoff is chosen
        // by the water budget and connected growth,  not by a fixed radius.
        return .6*radius*basin.Score(dx,dy,0.);
    }

    double Distance(int dx, int dy) const {
        return bank.Distance(dx, dy, [&](double x, double y) { return ProfileDistance(x, y); });
    }
};
}
