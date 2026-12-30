#pragma once
#include "ImguiDraw/Routes/SphereGlyph.h"

// V16's two-line, gold vertical indicator, retained for its original
// colour/geometry tests. Shared bearing and fade functions stay live.
namespace DirectionHud::Attitude::Version16 {
template<class P>
void DrawVertical(P& p,Layout l,int direction) {
    const float s=l.scale;
    const auto at=[&](float x,float h) {
        return Point{l.center.x+x*s,l.center.y-h*s*direction};
    };
    for(float h:{-10.f,10.f}) for(float side:{-1.f,1.f}) {
        const auto a=at(0,h+11),b=at(20*side,h-2),d=at(0,h),e=at(20*side,h-13);
        p.Line(a,b,0x130f0b,245,4*s);
        p.Line(d,e,0x130f0b,245,4*s);
        p.Triangle(a,b,e,W::gold.lit,255);
        p.Triangle(a,e,d,W::gold.face,255);
    }
}


template<class P>
void Paint(P& p,Layout l,const SphereCue& cue,std::optional<double> pitchDegrees,
           std::optional<float> fade=std::nullopt) {
    const bool tracked=cue.deltaZ && pitchDegrees && std::isfinite(*pitchDegrees) && std::abs(*pitchDegrees)<70;
    const Frame frame(cue.angles.yaw,cue.angles.pitch,tracked ? *pitchDegrees*rad : 0);
    const Display g{l};
    const float s=l.scale;
    DrawGlobe(p,l,frame);
    const float blend=fade ? *fade : VerticalBlend(cue);
    if (cue.bearing && blend<1) {
        Faded<P> arrow{p,1-blend};
        DrawVector(arrow,l,frame);
    } else if (!cue.bearing && blend==0) {
        p.Rim(l.center,3.5f*s,pearl,180,1.2f*s);
    }
    if (blend>0) {
        Faded<P> marks{p,blend};
        DrawVertical(marks,l,*cue.deltaZ>0 ? 1:-1);
    }
    const auto d=Describe(cue,blend);
    p.Readout(g.at(0,69),d.range,16*s,pearl,114*s);
    p.Readout(g.at(0,86),d.detail,13*s,gold,123*s);
    if(!tracked && cue.bearing && cue.deltaZ && blend<.5f)
        p.Readout(g.at(0,-65),DisplayLanguage::Choose("水平参考","LEVEL REF"),10*s,pearl,84*s);
}
} // namespace DirectionHud::Attitude::Version16
