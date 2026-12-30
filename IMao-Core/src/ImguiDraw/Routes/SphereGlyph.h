#pragma once
#include "DirectionGlyph.h"
#include "WaypointArrow.h"
#include "../../Runtime/SphereCue.h"
#include "../../Runtime/UiLanguage.h"
#include <array>

namespace DirectionHud::Attitude {

// Camera-space coordinates in metres or dial units. Positive depth means
// away from the observer, not down the screen. The camera has zero roll.
struct Vec {
    float x,y,z;
    Vec operator+(Vec b) const { return {x+b.x,y+b.y,z+b.z}; }
    Vec operator*(float k) const { return {x*k,y*k,z*k}; }
    float dot(Vec b) const { return x*b.x+y*b.y+z*b.z; }
};
struct Frame {
    Vec axis,right,up;
    float pitchCos,pitchSin;
    Frame(double bearing,double elevation,double cameraPitch) {
        const float sy=float(std::sin(bearing)), cy=float(std::cos(bearing));
        const float se=float(std::sin(elevation)), ce=float(std::cos(elevation));
        pitchCos=float(std::cos(cameraPitch));
        pitchSin=float(std::sin(cameraPitch));
        axis=view({sy*ce,se,cy*ce});
        right=view({cy,0,-sy});
        up=view({-sy*se,ce,-cy*se});
    }
    Vec view(Vec v) const {
        return {v.x,v.y*pitchCos-v.z*pitchSin,v.y*pitchSin+v.z*pitchCos};
    }
};

// Keep the actual elevation for the instrument, including when the old
// arrow would snap to the vertical or suppress a small height change.
inline std::optional<SphereCue> Resolve(double east,double south,std::optional<double> yaw,
                                         MarkerElevation target,std::optional<int> z) {
    auto cue=ResolveSphere(east,south,yaw,target,z);
    if (!cue) return {};
    auto& a=cue->angles;
    if (cue->deltaZ) {
        const double dz=*cue->deltaZ;
        if (cue->horizontal<.5 && std::abs(dz)<.5) {
            cue->bearing=false;
            return cue;
        }
        a.pitch=std::atan2(dz,cue->horizontal);
        a.vertical=dz>=.5?1:dz<=-.5?-1:0;
        a.verticalOnly=cue->horizontal<.5;
        if (a.verticalOnly) {
            cue->bearing=true;
            a.yaw=0;
            a.pitch=std::copysign(std::numbers::pi/2,dz);
        } else {
            cue->bearing=yaw && std::isfinite(*yaw);
            if (cue->bearing)
                a.yaw=std::remainder(std::atan2(east,-south)-*yaw*rad,2*std::numbers::pi);
        }
    }
    return cue;
}

constexpr float radius=55;
constexpr unsigned ink=0x100f10, pearl=0xfffdf6, gold=0xffd451;
inline float area(Point a,Point b,Point c) {
    return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);
}
struct Display {
    Layout layout;
    Point at(float x,float y) const {
        return {layout.center.x+x*layout.scale,layout.center.y+y*layout.scale};
    }
};

// Use the original V12 plate. Orthographic camera coordinates allow exact
// V12 side views while front/rear remain genuine end-on views.
namespace W=WaypointArrow;
struct Plate {
    static constexpr bool spatial=true;
    float x,y;
    Vec axis,width,normal;
    float centerOffset=0;
    explicit Plate(const Frame& f):x(f.axis.x),y(f.axis.z),axis(f.axis) {
        const float r=std::hypot(axis.x,axis.y);
        // Keep the end face centred as the axial projection vanishes.
        const float t=std::min(1.f,r/.40f);
        const float blend=1.f-t*t*(3.f-2.f*t);
        centerOffset=2.f*blend;
        if(r<.00001f) {
            width={axis.z>0 ? 1.f:-1.f,0,0}; normal={0,1,0};
            return;
        }
        const Vec across{axis.y/r,-axis.x/r,0};
        const Vec face{axis.z*axis.x/r,axis.z*axis.y/r,-r};
        const float bank=std::asin(.613f*axis.x);
        const float angle=bank+blend*(std::atan2(axis.x,std::abs(axis.y))-bank);
        const float roll=std::sin(angle);
        const float c=std::cos(angle);
        width=across*c+face*roll;
        normal=face*c+across*(-roll);
    }
    bool showTop() const {return normal.z<-.00001f;}
    bool toward() const {return axis.z<0;}
    bool wall(Point a,Point b,Point c,Point d) const {
        return area(a,b,c)+area(a,c,d)<-.0001f;
    }
    Point project(float side,float along,float height) const {
        const auto q=width*side+axis*along+normal*(height+centerOffset);
        return {q.x,-q.y};
    }
};

// Keep the plate from spinning about its own axis as its tip crosses
// the line of sight. Only bank is limited, never the pointing direction.
struct GlobeBank {
    Vec previous{};
    Plate Update(const Frame& frame,float dt) {
        Plate p(frame);
        const auto w=p.width,n=p.normal;
        const float r=std::hypot(p.axis.x,p.axis.y);
        constexpr float pi=std::numbers::pi_v<float>;
        // The two wings are symmetric. Pick the closest of the two rolls
        // and use screen horizontal at the singular end-on pose.
        const float endWeight=std::clamp((.36f-r)/.28f,0.f,1.f);
        const float target=endWeight*endWeight*(3-2*endWeight)*
                           std::remainder(std::atan2(n.x,w.x),pi);
        const float a=previous.dot(w),b=previous.dot(n);
        float angle=target;
        if(dt>0 && dt<.15f && a*a+b*b>.01f) {
            const float from=std::atan2(b,a);
            const float error=std::remainder(target-from,pi);
            const float limit=dt*float(420*rad);
            angle=from+std::clamp(error*(-std::expm1(-dt/.038f)),-limit,limit);
        }
        const float c=std::cos(angle),s=std::sin(angle);
        p.width=w*c+n*s;
        p.normal=n*c+w*(-s);
        if(p.normal.z>0) {
            p.normal=p.normal*(-1);
            p.width=p.width*(-1);
        }
        p.centerOffset=std::max(p.centerOffset,2.f*std::max(0.f,1.f+8*p.normal.z));
        previous=p.width;
        return p;
    }
};

template<class P>
void DrawVector(P& p,Layout layout,const Frame& frame) {
    W::Draw(p,layout,Plate(frame),W::gold);
}

// Curves lie on a sphere in the same camera frame as the pointer.
// Only the near half of the graticule is visible. No dial ticks or panels.
template<class P>
void DrawGlobe(P& p,Layout l,const Frame& frame) {
    const Display g{l};
    const float s=l.scale;
    p.Disc(l.center,radius*s,0x0b1015,111);
    p.Rim(l.center,radius*s,0x070b10,148,2.6f*s);
    p.Rim(l.center,radius*s,0xf1f2ed,184,1.05f*s);
    static const auto circle=[] {
        std::array<Point,97> points{};
        for(int i=0;i<=96;++i) {
            const double a=i*std::numbers::pi/48;
            points[i]={float(std::sin(a)),float(std::cos(a))};
        }
        return points;
    }();
    const auto grid=[&](auto sample,bool horizon) {
        Vec a=sample(circle[0]);
        const auto screen=[&](Vec v) {
            const float r=51.f/(1+v.z*.20f);
            return g.at(r*v.x,-r*v.y);
        };
        for(int i=1;i<=96;++i) {
            const Vec b=sample(circle[i]);
            if (a.z<=-.20f || b.z<=-.20f) {
                const auto clip=[](Vec v,Vec w) {
                    if(v.z<=-.20f) return v;
                    const float t=(-.20f-v.z)/(w.z-v.z);
                    return v*(1-t)+w*t;
                };
                const Point u=screen(clip(a,b)),v=screen(clip(b,a));
                if (std::abs(u.x-v.x)+std::abs(u.y-v.y)>.01f)
                    p.Line(u,v,pearl,horizon?108:56,(horizon?1.f:.76f)*s);
            }
            a=b;
        }
    };
    for (int i:{-1,0,1}) {
        const float k=i*.5f,r=i==0?1.f:.8660254f;
        grid([&](Point a){return frame.view({r*a.x,k,r*a.y});},i==0);
        grid([&](Point a){return frame.view({k*a.y,a.x,r*a.y});},false);
    }
    for(float side:{-1.f,1.f}) {
        p.Line(g.at(58*side,0),g.at(53*side,0),ink,176,3.2f*s);
        p.Line(g.at(58*side,0),g.at(53*side,0),pearl,230,1.4f*s);
    }
}

// Opacity wrapper shared by the fading globe and both glyphs.
template<class P>
struct Faded {
    P& p;
    float opacity;
    int alpha(int a) const { return int(a*opacity+.5f); }
    void Line(Point a,Point b,unsigned rgb,int o,float w) {p.Line(a,b,rgb,alpha(o),w);}
    void Caption(Point a,const std::string& text,float s,unsigned rgb,float o) {
        p.Caption(a,text,s,rgb,o*opacity);
    }
    void Readout(Point a,const std::string& text,float size,unsigned rgb,float width,float o) {
        p.Readout(a,text,size,rgb,width,o*opacity);
    }
    void Disc(Point a,float r,unsigned rgb,int o) {p.Disc(a,r,rgb,alpha(o));}
    void Rim(Point a,float r,unsigned rgb,int o,float w) {p.Rim(a,r,rgb,alpha(o),w);}
    template<size_t N>
    void Path(const std::array<Point,N>& pts,unsigned rgb,int o,float w) {p.Path(pts,rgb,alpha(o),w);}
    void Triangle(Point a,Point b,Point c,unsigned rgb,int o) {p.Triangle(a,b,c,rgb,alpha(o));}
};

// The ellipse marks the ground and stays fixed beneath both chevrons.
struct VerticalColors {unsigned light,mid,side,rim;};
constexpr VerticalColors verticalGold{0xffedac,0xffb437,0xc46a16,0xffd273};

template<class Painter>
void DrawVertical(Painter& p, Layout layout, int vertical, VerticalColors col) {
    const float s=layout.scale;
    const Display g{layout};
    // Mirror around the centre of the chevron pair, 3 units above
    // the dial centre, to preserve the gap to the ground in both poses.
    const auto at=[&](float x,float y) {
        return g.at(x,-3.f-(y+3.f)*vertical);
    };
    static const auto ring=[] {
        std::array<Point,41> points{};
        for (int i=0;i<=40;++i) {
            const double a=i*std::numbers::pi/20;
            points[i]={float(31*std::cos(a)),float(6*std::sin(a))};
        }
        return points;
    }();
    for (int half:{0,20}) {
        std::array<Point,21> arc;
        for (int i=0;i<=20;++i) {
            const auto a=ring[half+i];
            arc[i]=g.at(a.x,34+a.y);
        }
        p.Path(arc,col.rim,half==0?226:130,1.75f*s);
    }
    for (float y:{-6.f,16.f}) {
        const Point outer=at(0,y+8),inner=at(0,y-5);
        for (float side:{-1.f,1.f}) {
            const Point a=at(side*25,y-11),b=at(side*25,y-24);
            const unsigned face=side<0 ? col.light : col.mid;
            p.Line(outer,a,0x08101a,230,4*s);
            p.Line(inner,b,0x08101a,230,4*s);
            p.Triangle(outer,a,b,face,255);
            p.Triangle(outer,b,inner,face,255);
            p.Line(outer,a,col.rim,255,1.4f*s);
            p.Line(inner,b,col.side,255,1.3f*s);
        }
    }
}

inline std::string VerticalCaption(const SphereCue& cue) {
    using DisplayLanguage::Choose;
    const auto dz=std::lround(*cue.deltaZ);
    std::string label=dz>0 ? Choose("正上方 ","Above ") : Choose("正下方 ","Below ");
    label+=std::to_string(std::lround(cue.Distance()))+"m";
    label+=dz>0 ? "  +" : "  ";
    return label+std::to_string(dz)+"m";
}

inline std::string Sector(const SphereCue& cue) {
    using DisplayLanguage::Choose;
    if (!cue.bearing) return cue.angles.verticalOnly?Choose("附近","Nearby"):Choose("定位中","Seeking");
    if (cue.angles.verticalOnly) return cue.angles.vertical>0?Choose("正上方","Above"):Choose("正下方","Below");
    if (cue.bearingOpacity<.7f) return Choose("方位暂估","Estimated");
    const auto zone=int(std::lround(std::remainder(cue.angles.yaw,2*std::numbers::pi)/(45*rad)));
    switch(zone) {
        case 0: return Choose("前方","Ahead");
        case 1: return Choose("右前方","Ahead R");
        case -1: return Choose("左前方","Ahead L");
        case 2: return Choose("右侧","Right");
        case -2: return Choose("左侧","Left");
        case 3: return Choose("右后方","Behind R");
        case -3: return Choose("左后方","Behind L");
        default: return Choose("身后","Behind");
    }
}

struct Data {std::string range,detail;};
inline Data Describe(const SphereCue& cue,float blend) {
    using DisplayLanguage::Choose;
    Data d;
    d.range=std::to_string(std::lround(cue.Distance()))+" m";
    d.detail=blend>=.5f ? (*cue.deltaZ>0 ? Choose("正上方","Above") : Choose("正下方","Below"))
                        : Sector(cue);
    if (cue.trusted) {
        const auto n=std::lround(*cue.deltaZ);
        if (n!=0) d.detail+=std::string(n>0?"  +":"  ")+std::to_string(n)+" m";
        else d.detail+=Choose("  同高","  Level");
    } else {
        d.range=Choose("平距 ","Flat ")+d.range;
        if(cue.deltaZ) d.detail+=*cue.deltaZ>0?Choose("  可能偏高","  Likely up"):Choose("  可能偏低","  Likely down");
        else d.detail+=Choose("  高度未知","  No height");
    }
    return d;
}

template<class P>
void Paint(P& p,Layout l,const SphereCue& cue,std::optional<double> pitchDegrees,
           std::optional<float> fade=std::nullopt,GlobeBank* bank=nullptr,float dt=0) {
    // GlobeMotion already gates new pitch samples on reliable height.
    // During a brief height gap only its easing back to level may remain.
    const bool tracked=pitchDegrees && std::isfinite(*pitchDegrees) && std::abs(*pitchDegrees)<70;
    const Frame frame(cue.angles.yaw,cue.angles.pitch,tracked ? *pitchDegrees*rad : 0);
    const Display g{l};
    const float s=l.scale;
    const float blend=fade ? *fade : VerticalBlend(cue);
    if (bank && (!cue.bearing || blend>=1)) *bank={};
    if (blend<1) {
        Faded<P> regular{p,1-blend};
        DrawGlobe(regular,l,frame);
        if (cue.bearing) {
            Faded<P> pointer{p,(1-blend)*cue.bearingOpacity};
            if (bank) W::Draw(pointer,l,bank->Update(frame,dt),W::gold);
            else DrawVector(pointer,l,frame);
        }
        if (!cue.bearing || cue.bearingOpacity<1) {
            const float strength=cue.bearing ? 1-cue.bearingOpacity : 1.f;
            regular.Rim(l.center,3.5f*s,pearl,int(180*strength),1.2f*s);
        }
    }
    if (blend>0) {
        Faded<P> marks{p,blend};
        const bool up=*cue.deltaZ>0;
        marks.Disc(l.center,radius*s,0x101926,120);
        marks.Rim(l.center,radius*s,0x101926,188,2.6f*s);
        marks.Rim(l.center,radius*s,pearl,152,1.f*s);
        DrawVertical(marks,l,up ? 1:-1,verticalGold);
        if (blend>=.5f) {
            p.Caption(g.at(0,72),VerticalCaption(cue),s,verticalGold.rim,std::min(1.f,.45f+2*(blend-.5f)));
            return;
        }
    }
    const auto d=Describe(cue,blend);
    const float opacity=std::min(1.f,.45f+2*(.5f-blend));
    p.Readout(g.at(0,69),d.range,16*s,pearl,114*s,opacity);
    p.Readout(g.at(0,86),d.detail,13*s,gold,123*s,opacity);
    if(!tracked && cue.bearing && cue.deltaZ)
        p.Readout(g.at(0,-65),DisplayLanguage::Choose("水平参考","LEVEL REF"),10*s,pearl,84*s,opacity);
}

template<class P>
void PaintOverlay(P& painter,Layout l,const SphereCue& cue,std::optional<double> pitch,
                  std::optional<float> fade=std::nullopt,GlobeBank* bank=nullptr,float dt=0) {
    Faded<P> overlay{painter,.90f};
    Paint(overlay,l,cue,pitch,fade,bank,dt);
}
} // namespace DirectionHud::Attitude
