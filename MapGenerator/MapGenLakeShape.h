#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace MapGenLakes {
// A connected skeleton supplies the large-scale shape. Frontier noise alone
// only roughens a circle, regardless of the lake's requested area.
struct Shape {
    struct Arm { double x, y, radius; };
    std::vector<Arm> arms;
    double radius, cosine, sine;
    unsigned seed;

    Shape(int area, unsigned salt) : radius(std::sqrt(area / 3.141592653589793)), seed(salt) {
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

    double Distance(int dx, int dy) const {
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
        return radius * (best + .09 * std::sin(x * 2.1 + phase) * std::sin(y * 2.7 - phase));
    }
};
}
