#pragma once
#include "DirectionCue.h"
#include "AnchorAlignment.h"

namespace DirectionHud {
// The horizontal plane is fixed to the world. Only yaw follows the camera.
// Keep distances independent of angle smoothing and the old arrow's 75 m gate.
struct SphereCue {
    Cue angles;
    double horizontal = 0;
    std::optional<double> deltaZ;
    bool trusted = false;
    bool bearing = false;
    float bearingOpacity = 1;

    double Distance() const {
        return trusted ? std::hypot(horizontal, *deltaZ) : horizontal;
    }
};

namespace Attitude {
// Heading continuity is display-only. Never write predictions back as
// measurements, extend their observation time or carry them to a new route.
struct SphereHeading {
    using Time=AnchorHeading::Time;
    struct Sample {
        std::optional<double> angle;
        float opacity=1;
    };
    AnchorHeading last{};
    double rate=0,previousRate=0;
    bool haveRate=false;

    Sample Update(AnchorHeading direct,AnchorHeading worker,Time now) {
        using namespace std::chrono_literals;
        const auto chosen=ProjectionHeading(worker,direct,now);
        if (chosen.Fresh(now) && std::isfinite(chosen.angle) &&
            chosen.at>last.at && chosen.observed>=last.observed) {
            const auto dt=chosen.at-last.at;
            if (last.at!=Time{} && dt>=5ms && dt<=110ms && !chosen.conflict) {
                const double v=std::remainder(chosen.angle-last.angle,360.)/
                               std::chrono::duration<double>(dt).count();
                // Two agreeing deltas are required before coasting through a turn.
                rate=haveRate && std::abs(v-previousRate)<75 && std::abs(v)<=720
                    ? .5*(v+previousRate) : 0.;
                previousRate=v;
                haveRate=true;
            } else {
                rate=0;
                haveRate=false;
            }
            last=chosen;
        }
        if (last.at==Time{} || now<last.at || now-last.observed>=320ms) {
            *this={};
            return {};
        }
        const auto age=now-last.observed;
        const double gap=std::chrono::duration<double>(now-last.at).count();
        // Extrapolate by at most 120 ms / 45 degrees. A worker estimate
        // already includes optical motion, so never compound it.
        const double coast=last.at==last.observed && !last.conflict
            ? std::clamp(rate*std::min(gap,.12),-45.,45.) : 0.;
        const float t=std::clamp(std::chrono::duration<float>(age-120ms).count()/.20f,0.f,1.f);
        return {std::remainder(last.angle+coast,360.),1.f-t*t*(3.f-2.f*t)};
    }
};

// Use the horizontal fix, not slant range or camera pitch. Smoothstep has
// zero slope at the edges, so small position errors at the outer limit stay invisible.
inline constexpr double verticalRange=10.;
inline float VerticalBlend(const SphereCue& cue,double range=verticalRange) {
    if (!cue.trusted || !cue.deltaZ || cue.horizontal>=range) return 0;
    const double height=std::abs(*cue.deltaZ);
    if (height<2. || height<=cue.horizontal) return 0;
    const auto smooth=[](double t) {
        t=std::clamp(t,0.,1.);
        return t*t*(3.-2.*t);
    };
    // A shallow approach should retain the bearing. The angle gate
    // opens from 45 to 60 degrees above/below the horizontal plane.
    const double angle=std::atan2(height,cue.horizontal);
    return float(smooth((range-cue.horizontal)/2.)*smooth((angle-45*rad)/(15*rad)));
}

// Let movement drive the dissolve, but never leave two glyphs on top of
// each other when stopped. A small dead band absorbs position noise.
struct VerticalFade {
    float anchor=0,opacity=0;
    double dwell=0;
    bool vertical=false;
    float Update(const SphereCue& cue,double seconds,double range=verticalRange) {
        const float mix=VerticalBlend(cue,range);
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
