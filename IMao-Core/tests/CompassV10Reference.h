#pragma once
#include "ImguiDraw/Routes/DirectionGlyph.h"
#include "Runtime/SphereCue.h"
#include "Runtime/UiLanguage.h"

// Screen-space V10 reference. Kept for the pre-flight regression cases only.
namespace DirectionHud {
// Camera looks down on a level dial. The pivot is the origin of the arrow
// mesh, not the tail of a line. Rotate in local pitch first, then world yaw.
struct CompassView {
    static constexpr float eye=228.f;
    static constexpr double tilt=38*rad;
    static constexpr float radius=55.f, length=50.f;
    float sy,cy,sp,cp;
    float st=float(std::sin(tilt)),ct=float(std::cos(tilt));
    explicit CompassView(const Cue& a) : sy(float(std::sin(a.yaw))),cy(float(std::cos(a.yaw))),
        sp(float(std::sin(a.pitch))),cp(float(std::cos(a.pitch))) {}

    // The dial is viewed from a fixed angle. Elevation is encoded both as
    // vertical travel across the horizon and as a smaller rotation of the nose.
    // Do not tilt the horizon to cancel that rotation when facing backwards.
    CompassView Readable() const {
        auto v=*this;
        v.st=float(std::sin(50*rad)); v.ct=float(std::cos(50*rad));
        const float lean=float(18*rad)*sp;
        v.sp=std::sin(lean);
        v.cp=std::cos(lean);
        return v;
    }
    struct Vertex { float x,y,z; }; // screen right, screen up, towards viewer
    Vertex Rotate(float side,float along,float height) const {
        const float f=cp*along-sp*height, up=sp*along+cp*height;
        const float forward=cy*f-sy*side;
        return {cy*side+sy*f, st*forward+ct*up,
                -ct*forward+st*up};
    }
    static Point Screen(Vertex v) {
        const float k=eye/(eye-v.z);
        return {v.x*k,-v.y*k};
    }
    Point operator()(float side,float along,float height) const {
        return Screen(Rotate(side,along,height));
    }
    // The half nearest the eye is drawn last. No depth buffer is available
    // in the overlay. Each half is convex, so screen winding culls hidden faces.
    int NearWing() const { return sy>=0 ? 1 : -1; }
    Point Azimuth() const { return {sy*radius,-cy*radius}; }
};

struct SphereProjection {
    Point tip, foot;
    double forward;
};
inline SphereProjection ProjectSphere(const CompassView& v) {
    const auto tip=v.Rotate(0,CompassView::length,0);
    const double fwd=v.cy*v.cp;
    return {CompassView::Screen(tip),
            CompassView::Screen({tip.x,float(CompassView::length*v.st*fwd),
                                 float(-CompassView::length*v.ct*fwd)}),fwd};
}
inline SphereProjection ProjectSphere(const SphereCue& cue) {
    return ProjectSphere(CompassView(cue.angles));
}

inline constexpr float rearBoundary=-.035f;

inline std::string SphereReadout(const SphereCue& cue, double forward) {
    using DisplayLanguage::Choose;
    std::string text;
    if (!cue.bearing) {
        if (!cue.angles.verticalOnly) text = Choose("朝向未知 ", "No bearing ");
    } else if (cue.angles.verticalOnly) {
        if (cue.trusted) text = cue.angles.vertical > 0 ? Choose("正上方 ", "Above ") : Choose("正下方 ", "Below ");
    } else if (forward < rearBoundary) {
        if (cue.trusted && cue.angles.vertical>0) text = Choose("后上方 ", "Behind / above ");
        else if (cue.trusted && cue.angles.vertical<0) text = Choose("后下方 ", "Behind / below ");
        else text = Choose("身后 ", "Behind ");
    } else if (forward > .035) {
        if (cue.trusted && cue.angles.vertical>0) text = Choose("前上方 ", "Ahead / above ");
        else if (cue.trusted && cue.angles.vertical<0) text = Choose("前下方 ", "Ahead / below ");
        else text = Choose("前方 ", "Ahead ");
    } else {
        const bool left=cue.angles.yaw<0;
        if (cue.trusted && cue.angles.vertical>0)
            text=left ? Choose("左上方 ", "Left / above ") : Choose("右上方 ", "Right / above ");
        else if (cue.trusted && cue.angles.vertical<0)
            text=left ? Choose("左下方 ", "Left / below ") : Choose("右下方 ", "Right / below ");
        else text=left ? Choose("左侧 ", "Left ") : Choose("右侧 ", "Right ");
    }
    if (!cue.trusted) text += Choose("平距 ", "Flat ");
    text += std::to_string(std::lround(cue.Distance()))+"m";
    if (cue.trusted) {
        const auto dz=std::lround(*cue.deltaZ);
        text += dz > 0 ? "  +" : "  ";
        text += std::to_string(dz)+"m";
    } else if (cue.deltaZ) {
        text += *cue.deltaZ > 0 ? Choose("  可能在上方", "  Likely above") : Choose("  可能在下方", "  Likely below");
    }
    return text;
}

namespace Compass {
struct Palette { unsigned light, mid, side, back, dark, rim; };
// One material for every elevation. Only the lighting varies by facet.
inline constexpr Palette Colors(const SphereCue&) {
    return {0xffedac,0xffb437,0xc46a16,0x885019,0x482716,0xffd273};
}
inline unsigned Mix(unsigned a, unsigned b, float t) {
    auto channel=[&](unsigned n){
        const float x=float((a>>n)&255), y=float((b>>n)&255);
        return unsigned(x+(y-x)*t+.5f)<<n;
    };
    return channel(16)|channel(8)|channel(0);
}
inline float Area(Point a,Point b,Point c) {
    return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);
}

// Local +Y is the bearing. Pitch changes perspective and thickness, not
// the screen quadrant: project the long axis exactly along (sin yaw,-cos yaw).
// A wing can never swap places with the nose, including on a steep slope.
struct ArrowPose {
    float sy,cy,sp,cp,sr,cr;
    explicit ArrowPose(const CompassView& view) : sy(view.sy),cy(view.cy) {
        const float pitch=float(rad)*(-31*cy+24*view.sp);
        const float roll=float(28*rad)*sy;
        sp=std::sin(pitch); cp=std::cos(pitch);
        sr=std::sin(roll); cr=std::cos(roll);
    }
    Point project(float x,float y,float z) const {
        const float side=x*cr-z*sr, up=x*sr+z*cr;
        const float length=y*cp-up*sp, depth=y*sp+up*cp;
        const float k=300.f/(300.f-depth);
        return {k*(cy*side+sy*length),k*(sy*side-cy*length)};
    }
};

// V8 planform with a flat, uninterrupted top. Both bevels run from
// the underside of the neck to the same outside edges as the top face.
// Nothing stands above z=0; the two sloping edges have zero thickness.
inline constexpr float shoulderY=4;
inline constexpr std::array<Point,4> bladeBase{{{31,0},{-31,0},{-13,-14},{13,-14}}};
inline constexpr std::array<Point,4> shaftBase{{{13,0},{-13,0},{-13,-14},{13,-14}}};

template<class Painter>
void DrawArrow(Painter& p, Layout layout, const ArrowPose& pose, Palette col) {
    const float s=layout.scale;
    constexpr unsigned ink=0x071321, white=0xffffff;
    const auto at=[&](float x,float y,float z) {
        const auto v=pose.project(x,y,z);
        return Point{layout.center.x+s*v.x,layout.center.y+s*v.y};
    };
    const auto line=[&](Point a,Point b,unsigned c,float w) {
        p.Line(a,b,c,255,w*s);
    };
    const auto quad=[&](Point a,Point b,Point c,Point d,unsigned color) {
        p.Triangle(a,b,c,color,255);
        p.Triangle(a,c,d,color,255);
    };
    const Point tip=at(0,48,0);
    std::array<Point,4> base, neck, heel;
    for (int i=0;i<4;i++) {
        base[i]=at(bladeBase[i].x,shoulderY,bladeBase[i].y);
        neck[i]=at(shaftBase[i].x,shoulderY,shaftBase[i].y);
        heel[i]=at(shaftBase[i].x,-37,shaftBase[i].y);
    }
    // Fixed light from the upper left, evaluated in the rotating local frame.
    const float across=-.72f*pose.cy-.56f*pose.sy;
    const float along=-.72f*pose.sy+.56f*pose.cy;
    const float up=.41f*pose.cp-along*pose.sp;
    const float lx=across*pose.cr+up*pose.sr;
    const float lz=up*pose.cr-across*pose.sr;
    const auto shaft=[&] {
        constexpr std::array<Point,4> normals{{{0,1},{-1,0},{0,-1},{1,0}}};
        if (pose.sp<0) {
            quad(heel[0],heel[1],heel[2],heel[3],col.back);
            for(int i=0;i<4;i++) line(heel[i],heel[(i+1)%4],ink,2.4f);
        }
        for (int i=0;i<4;++i) {
            const int j=(i+1)%4;
            const Point a=neck[i],b=heel[i],c=heel[j],d=neck[j];
            if (Area(a,b,c)<=0) continue;
            const float value=.5f+.5f*(normals[i].x*lx+normals[i].y*lz);
            const unsigned color=Mix(col.back,col.mid,value);
            line(a,b,ink,3.f); line(c,d,ink,3.f); line(b,c,ink,3.f);
            quad(a,b,c,d,color);
            line(a,c,color,.9f);
            if (i==0) {
                const auto m=at(0,shoulderY,0),e=at(0,-37,0);
                const float fill=.5f+.43f*pose.cy+.25f*pose.sy;
                quad(a,b,e,m,Mix(col.side,col.mid,.70f-.46f*fill));
                quad(m,e,c,d,Mix(col.side,col.mid,.24f+.46f*fill));
                line(m,e,col.rim,1.f);
            }
            // Keep the stem rectangular, with a narrow bevel on each edge.
            const auto inset=[](Point from,Point to) {
                return Point{from.x+.12f*(to.x-from.x),from.y+.12f*(to.y-from.y)};
            };
            quad(a,b,inset(b,c),inset(a,d),Mix(color,col.light,.60f));
            quad(c,d,inset(d,a),inset(c,b),Mix(color,col.dark,.55f));
            line(b,c,col.side,1.4f);
            line(a,d,col.dark,1.6f);
        }
    };
    const bool seeBack=pose.sp*300.f<shoulderY;
    const auto blade=[&] {
        if (seeBack) {
            quad(base[0],base[1],base[2],base[3],col.back);
            for (int i=0;i<4;++i) line(base[i],base[(i+1)%4],ink,2.8f);
        }
        const auto cut=[&](Point pnt) {
            return Point{tip.x+.32f*(pnt.x-tip.x),tip.y+.32f*(pnt.y-tip.y)};
        };
        // A single shared tip and edge per side, including the white cap.
        const auto panel=[&](Point a,Point b,unsigned color) {
            const Point u=cut(a),v=cut(b);
            quad(u,a,b,v,color);
            line(u,b,color,.95f);
            p.Triangle(tip,u,v,white,255);
            line(u,v,col.dark,1.5f);
        };
        for (int pass=0;pass<2;++pass) for (int i=1;i<4;++i) {
            const Point a=base[i],b=base[(i+1)%4];
            if (Area(tip,a,b)<=0) continue;
            if (!pass) {
                line(a,b,ink,3.4f);
                line(tip,a,ink,3.4f);
                line(tip,b,ink,3.4f);
                continue;
            }
            panel(a,b,i==2 ? col.dark : Mix(col.back,col.side,.6f));
        }
        const Point mid=at(0,shoulderY,0);
        const float light=.5f+.5f*(.86f*pose.cy+.5f*pose.sy);
        line(tip,base[0],ink,4.f);
        line(tip,base[1],ink,4.f);
        line(base[0],base[1],ink,3.f);
        for (int i:{0,1}) {
            const Point wing=base[i];
            const float f=i==0 ? 1-light : light;
            const unsigned color=f<.5f ? Mix(col.side,col.mid,.54f+.92f*f)
                                       : Mix(col.mid,col.light,(f-.5f)*1.72f);
            panel(wing,mid,color);
            // The bright strip is painted on the blade, not a raised rim.
            const Point inset=at(i==0 ? 26.f : -26.f,shoulderY,0);
            quad(cut(wing),wing,inset,cut(inset),Mix(col.rim,col.light,f));
            line(cut(wing),cut(inset),col.dark,1.5f);
            line(cut(wing),wing,col.light,1.1f);
            line(tip,cut(wing),white,1.f);
            line(wing,mid,col.back,1.2f);
        }
        line(cut(mid),mid,col.light,1.2f);
        line(tip,cut(mid),white,.95f);
    };
    if (seeBack) { blade(); shaft(); }
    else { shaft(); blade(); }
}

// A bearing on the rim never turns end-on. As the 3D nose recedes toward
// the pivot, make that secondary cue easier to read without moving its axis.
struct BearingMark { Point tip,left,notch,right; };
inline BearingMark Bearing(const CompassView& view,float fade) {
    const float h=7+5*fade, w=5+3*fade;
    const auto point=[&](float distance,float side) {
        return Point{view.sy*distance+view.cy*side,-view.cy*distance+view.sy*side};
    };
    const float apex=CompassView::radius+5;
    return {point(apex,0),point(apex-h,-w),point(apex-h*.74f,0),point(apex-h,w)};
}

// A folded arrow rotating on the horizontal dial is reserved for targets
// with a bearing. A purely vertical cue has no compass ticks or azimuth.
template<class Painter>
void DrawVertical(Painter& p, Layout layout, int vertical, Palette col) {
    const float s=layout.scale;
    const auto at=[&](float x,float y) {
        return Point{layout.center.x+x*s,layout.center.y-y*vertical*s};
    };
    // An elliptical landing ring at the destination end of the column.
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
            arc[i]=at(a.x,34+a.y);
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

// Use a fixed turn symbol rather than choosing a turn side when yaw crosses
// +/-180 degrees. The marker on the rim continues to show the exact bearing.
template<class Painter>
void DrawRearBadge(Painter& p, Layout layout, float alpha) {
    const float s=layout.scale;
    const auto at=[&](float x,float y) {
        return Point{layout.center.x+x*s,layout.center.y+(y-56)*s};
    };
    constexpr unsigned ivory=0xfff9e6;
    const int opacity=int(alpha*255);
    p.Disc(at(0,0),14*s,0x0b1524,opacity);
    p.Rim(at(0,0),13.5f*s,ivory,int(alpha*210),1.25f*s);
    static const auto arc=[] {
        std::array<Point,17> points{};
        for (int i=0;i<=16;++i) {
            const double a=i*std::numbers::pi/16;
            points[i]={float(5.2*std::cos(a)),float(-1.5-5.2*std::sin(a))};
        }
        return points;
    }();
    std::array<Point,19> turn;
    turn.front()=at(5.2f,7);
    for (int i=0;i<=16;++i) turn[i+1]=at(arc[i].x,arc[i].y);
    turn.back()=at(-5.2f,2.6f);
    p.Path(turn,ivory,opacity,2.7f*s);
    p.Triangle(at(-10,1.4f),at(-.4f,1.4f),at(-5.2f,8),ivory,opacity);
}
} // namespace Compass

template<class Painter>
void PaintSphere(Painter& p, Layout layout, const SphereCue& cue) {
    const float s=layout.scale;
    const auto at=[&](float x,float y){return Point{layout.center.x+x*s,layout.center.y+y*s};};
    constexpr unsigned ink=0x101926, ice=0xb5f1ff;
    const auto colors=Compass::Colors(cue);
    const CompassView view(cue.angles);
    constexpr float radius=CompassView::radius;
    p.Disc(layout.center,radius*s,ink,120);
    p.Rim(layout.center,radius*s,ink,188,2.6f*s);
    p.Rim(layout.center,radius*s,ice,152,1.f*s);
    if (cue.bearing && cue.angles.verticalOnly) {
        Compass::DrawVertical(p,layout,cue.angles.vertical,colors);
        p.Caption(at(0,72),SphereReadout(cue,0),s,colors.rim);
        return;
    }
    if (cue.bearing) {
        Compass::DrawArrow(p,layout,Compass::ArrowPose(view),colors);
        const float rear=std::clamp((rearBoundary-view.cy)/.24f,0.f,1.f);
        if (rear>0) Compass::DrawRearBadge(p,layout,rear);
        // Independent bearing survives foreshortening, e.g. looking down
        // the nose toward a cave. Directly above/below has no planar bearing.
        {
            // Highlight a short section of the rim so the bearing reads as a
            // direction around the player, distinct from a change in height.
            static const auto arc=[] {
                std::array<Point,25> points;
                for (int i=-12;i<=12;++i) {
                    const double a=i*2.5*rad;
                    points[i+12]={float(radius*std::sin(a)),float(radius*std::cos(a))};
                }
                return points;
            }();
            std::array<Point,25> band;
            for (int i=0;i<25;++i) {
                const auto [x,y]=arc[i];
                band[i]=at(view.sy*y+view.cy*x,-view.cy*y+view.sy*x);
            }
            p.Path(band,ink,220,4.6f*s);
            p.Path(band,colors.rim,250,2.4f*s);
        }
    } else {
        p.Disc(layout.center,2.3f*s,0xfff9e6,220);
    }
    p.Caption(at(0,72),SphereReadout(cue,view.cy),s,colors.rim);
}
}
