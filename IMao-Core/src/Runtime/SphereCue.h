#pragma once
#include "DirectionCue.h"

namespace DirectionHud {
// The horizontal plane is fixed to the world. Only yaw follows the camera.
// Keep distances independent of angle smoothing and the old arrow's 75 m gate.
struct SphereCue {
    Cue angles;
    double horizontal = 0;
    std::optional<double> deltaZ;
    bool trusted = false;
    bool bearing = false;

    double Distance() const {
        return trusted ? std::hypot(horizontal, *deltaZ) : horizontal;
    }
};

namespace Attitude {
// Use the horizontal fix, not slant range or camera pitch. Smoothstep has
// zero slope at the edges, so small position errors at 5 m stay invisible.
inline float VerticalBlend(const SphereCue& cue) {
    if (!cue.trusted || !cue.deltaZ || cue.horizontal>=5.) return 0;
    const double height=std::abs(*cue.deltaZ);
    if (height<2. || height<=cue.horizontal) return 0;
    const auto smooth=[](double t) {
        t=std::clamp(t,0.,1.);
        return t*t*(3.-2.*t);
    };
    // A shallow approach should retain the bearing. The angle gate
    // opens from 45 to 60 degrees above/below the horizontal plane.
    const double angle=std::atan2(height,cue.horizontal);
    return float(smooth((5.-cue.horizontal)/2.)*smooth((angle-45*rad)/(15*rad)));
}

// Let movement drive the dissolve, but never leave two glyphs on top of
// each other when stopped. A small dead band absorbs position noise.
struct VerticalFade {
    float anchor=0,opacity=0;
    double dwell=0;
    bool vertical=false;
    float Update(const SphereCue& cue,double seconds) {
        const float mix=VerticalBlend(cue);
        if (mix==0 || !(seconds>=0 && seconds<=.4)) {
            anchor=opacity=mix;
            dwell=0;
            vertical=mix>=.5f;
            return opacity;
        }
        if (std::abs(mix-anchor)>.08f) {
            anchor=mix;
            dwell=0;
        } else dwell+=seconds;
        if (mix>=.5f) vertical=true;
        if (mix<.35f) vertical=false;
        const float goal=dwell<.14 ? mix : float(vertical);
        const float step=float(seconds/.22);
        opacity+=std::clamp(goal-opacity,-step,step);
        return opacity;
    }
};
} // namespace Attitude

inline std::optional<SphereCue> ResolveSphere(double east, double south, std::optional<double> heading,
                                               MarkerElevation target, std::optional<int> playerZ) {
    SphereCue c;
    c.horizontal = std::hypot(east, south);
    if (!std::isfinite(c.horizontal) || c.horizontal > 100000) return {};
    if (playerZ && target.Usable()) {
        const double dz = target.centimeters * .01 - *playerZ;
        c.trusted = target.match == MarkerElevation::Match::Near;
        // Approximate matches may flag a different floor, but can't supply exact metres.
        if (c.trusted || std::abs(dz) >= 12) c.deltaZ = dz;
    }
    const double dz = c.deltaZ.value_or(0);
    if (std::abs(dz) >= 2) {
        c.angles.pitch = std::atan2(dz, c.horizontal);
        c.angles.vertical = dz > 0 ? 1 : -1;
    }
    if (c.horizontal < 2.5) {
        c.angles.verticalOnly = true;
        if (c.angles.vertical) {
            c.angles.pitch = c.angles.vertical * std::numbers::pi / 2;
            c.bearing = true;
        }
    } else if (heading && std::isfinite(*heading)) {
        c.angles.yaw = std::remainder(std::atan2(east,-south) - *heading * rad, 2*std::numbers::pi);
        c.bearing = true;
    }
    return c;
}
}
