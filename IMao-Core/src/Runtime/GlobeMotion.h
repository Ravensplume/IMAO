#pragma once
#include "SphereCue.h"

namespace DirectionHud::Attitude {

// Only the drawing pose is filtered. Keep the captured heading, height,
// range, anchor pose and the 320 ms observation deadline independent.
class GlobeMotion {
    using Time=AnchorHeading::Time;
    Time previous{},pitchAt{},catchUpUntil{};
    double yaw=0,elevation=0,pitch=0;
    double lastInput=0,turnStrength=0;
    bool valid=false;

    // A small error is typically detector noise. Shorten the time constant
    // as angular error grows; do not integrate momentum after a reversal.
    static double step(double error,double dt,double slow,double fast) {
        const double t=std::clamp((std::abs(error)/rad-1.5)/13.,0.,1.);
        const double tau=slow+(fast-slow)*t*t*(3-2*t);
        return error*(-std::expm1(-dt/tau));
    }
public:
    std::optional<double> Update(SphereCue& cue,std::optional<double> camera,Time now) {
        using namespace std::chrono_literals;
        const double dt=std::chrono::duration<double>(now-previous).count();
        const bool reset=previous==Time{} || dt<0 || dt>.15;
        previous=now;
        if(reset) {pitchAt={}; pitch=0;}
        if (!cue.bearing || !valid || reset || cue.angles.verticalOnly) {
            catchUpUntil={};
            lastInput=cue.angles.yaw;
            turnStrength=0;
            yaw=cue.angles.yaw;
            elevation=cue.angles.pitch;
        } else {
            const double error=std::remainder(cue.angles.yaw-yaw,2*std::numbers::pi);
            // Finish a decisive turn promptly instead of easing its last
            // few degrees at the low speed used to suppress idle noise.
            if(std::abs(error)>25*rad) catchUpUntil=now+65ms;
            const double speed=std::abs(std::remainder(cue.angles.yaw-lastInput,2*std::numbers::pi))/
                               (rad*std::max(.005,dt));
            lastInput=cue.angles.yaw;
            const double drive=std::clamp((speed-120.)/220.,0.,1.);
            turnStrength=std::max(drive*drive*(3-2*drive),turnStrength*std::exp(-dt/.065));
            const double slow=now<catchUpUntil ? .015 : .078-.058*turnStrength;
            yaw=std::remainder(yaw+step(error,dt,slow,.015),2*std::numbers::pi);
            elevation+=step(cue.angles.pitch-elevation,dt,.088,.027);
            cue.angles.yaw=yaw;
            cue.angles.pitch=elevation;
        }
        valid=cue.bearing && !cue.angles.verticalOnly;
        if (!cue.deltaZ) camera.reset();
        if(camera && std::isfinite(*camera) && std::abs(*camera)<70) {
            const double wanted=*camera*rad;
            if(reset) pitch=wanted;
            else pitch+=step(wanted-pitch,dt,.095,.028);
            pitchAt=now;
        } else if(pitchAt!=Time{} && now-pitchAt>120ms) {
            pitch*=std::exp(-dt/.065);
            if(std::abs(pitch)<.2*rad || now-pitchAt>520ms) {pitchAt={};pitch=0;}
        }
        if(pitchAt==Time{}) return {};
        return pitch/rad;
    }
};
} // namespace DirectionHud::Attitude
