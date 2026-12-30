#pragma once
#include "ImguiDraw/Routes/DirectionGlyph.h"
#include "Runtime/SphereCue.h"
#include "Runtime/UiLanguage.h"
#include <array>

namespace DirectionHud::Floating {
// A fixed oblique view keeps the arrow legible at all heights. Only the
// horizontal bearing rotates the mesh. Height belongs to the second line.
struct Material { unsigned edge, lit, face, shade, side, dark; };
inline constexpr Material gold{0xfff6bf,0xffe963,0xffca16,0xf49a08,0xbe6208,0x68310e};

struct Pose {
    float x,y;
    explicit Pose(double yaw):x(float(std::sin(yaw))),y(float(std::cos(yaw))) {}
    Point project(float across,float along,float height=0) const {
        return {y*across+x*along,.79f*(x*across-y*along)-.613f*height};
    }
};
inline unsigned Mix(unsigned a,unsigned b,float t) {
    const auto part=[&](unsigned n) {
        float x=float((a>>n)&255),y=float((b>>n)&255);
        return unsigned(x+(y-x)*t+.5f)<<n;
    };
    return part(16)|part(8)|part(0);
}

template<class P>
void Arrow(P& p,Layout l,double yaw,Material m) {
    constexpr unsigned ink=0x130f0b;
    const Pose pose(yaw);
    const float s=l.scale;
    auto at=[&](float x,float y,float z=0.f) {
        auto q=pose.project(x,y,z);
        return Point{l.center.x+s*q.x,l.center.y+s*q.y};
    };
    auto line=[&](Point a,Point b,unsigned color,float w,int opacity=255) {
        p.Line(a,b,color,opacity,w*s);
        if (color==ink && w>=3) {
            p.Disc(a,w*s*.5f,color,opacity);
            p.Disc(b,w*s*.5f,color,opacity);
        }
    };
    auto tri=[&](Point a,Point b,Point c,unsigned color){p.Triangle(a,b,c,color,255);};
    auto quad=[&](Point a,Point b,Point c,Point d,unsigned color) {
        tri(a,b,c,color);tri(a,c,d,color);line(a,c,color,.85f);
    };
    constexpr std::array<Point,7> outline{{
        {0,42},{30,3},{12,3},{12,-33},{-12,-33},{-12,3},{-30,3}
    }};
    std::array<Point,7> top,base;
    for(size_t i=0;i<outline.size();++i) {
        const auto a=outline[i];
        top[i]=at(a.x,a.y,3);
        // Bevel the underside of the tip to keep the shadow clear of
        // the range line when the arrow faces directly back.
        base[i]=at(a.x,i==0 ? 37.f : a.y,-7);
    }
    for (int pass=0;pass<2;++pass) for(size_t i=0;i<outline.size();++i) {
        const auto j=(i+1)%outline.size();
        const auto a=top[i],b=top[j],c=base[j],d=base[i];
        if (!pass) line(a,b,ink,3.4f,236);
        if (b.x>=a.x) continue;
        if (!pass) {
            line(c,d,ink,3.4f,230);line(a,d,ink,3.4f,230);line(b,c,ink,3.4f,230);
        } else {
            const float k=.55f-.40f*(b.y-a.y)/std::hypot(b.x-a.x,b.y-a.y);
            const auto side=Mix(m.dark,m.side,k);
            quad(a,b,c,d,side);
            if(i==0 || j==0) {
                const auto u=i==0?a:b, v=i==0?d:c;
                auto cut=[](Point start,Point end){
                    return Point{start.x+.30f*(end.x-start.x),start.y+.30f*(end.y-start.y)};
                };
                const auto e=cut(u,i==0?b:a),f=cut(v,i==0?c:d);
                quad(u,e,f,v,0xbccad2);line(e,f,ink,1.1f);
            }
        }
    }
    // A broad, continuous yellow surface. The dark side and pale leading
    // edge stay separate in bright skies and in shaded environments.
    const Point tip=top[0],joint=at(0,3,3),heel=at(0,-33,3);
    for (int i:{0,1}) {
        const auto wing=top[i?1:6],neck=top[i?2:5],end=top[i?3:4];
        const float shine=.5f+(i?-1.f:1.f)*(.34f*pose.y+.16f*pose.x);
        const auto shaft=Mix(m.shade,m.face,.35f+.65f*shine);
        quad(joint,neck,end,heel,shaft);
        const auto innerTop=at(i?9.f:-9.f,3,3), innerEnd=at(i?9.f:-9.f,-30,3);
        quad(neck,end,innerEnd,innerTop,Mix(shaft,m.edge,.10f+.7f*shine));
        tri(heel,end,innerEnd,Mix(m.side,shaft,.4f));
        line(neck,end,Mix(shaft,m.edge,.54f),1.f);
        line(end,heel,m.side,1.2f);
        const Point seam=at(i?9.f:-9.f,30.3f,3),center=at(0,30.3f,3);
        const Point inside=at(i?24.5f:-24.5f,6,3);
        quad(seam,wing,joint,center,Mix(m.face,m.lit,shine));
        tri(seam,wing,inside,Mix(m.lit,m.edge,.23f+.68f*shine));
        tri(wing,inside,joint,Mix(m.shade,m.face,.2f+.44f*shine));
        tri(tip,seam,center,0xffffff);
        line(wing,seam,m.edge,1.2f);
        line(seam,tip,0xffffff,.85f);
        line(seam,center,m.dark,1.25f);
        line(wing,neck,m.edge,1.3f);
    }
    line(joint,heel,m.face,1.f);
    line(joint,at(0,30.3f,3),m.lit,.9f);
    line(tip,at(0,30.3f,3),0xffffff,1);
}

struct Readout { std::string distance,detail; };
inline Readout Describe(const SphereCue& c) {
    using DisplayLanguage::Choose;
    Readout t;
    if (!c.trusted) t.distance=Choose("平距 ","Flat ");
    t.distance+=std::to_string(std::lround(c.Distance()))+" m";
    if (!c.bearing && !c.angles.verticalOnly) t.detail=Choose("朝向未知","No bearing");
    else if (c.angles.verticalOnly && !c.angles.vertical)
        t.detail=c.trusted ? Choose("附近","Nearby") : Choose("高度未知","No height");
    else if (c.bearing && !c.angles.verticalOnly && std::cos(c.angles.yaw)<-.15)
        t.detail=Choose("身后","Behind");
    if (c.angles.vertical && c.deltaZ) {
        if (!t.detail.empty()) t.detail+="  ";
        if (!c.trusted) t.detail+=c.angles.vertical>0 ? Choose("可能在上方","Likely above") : Choose("可能在下方","Likely below");
        else {
            t.detail+=c.angles.vertical>0 ? Choose("上方 ","Above ") : Choose("下方 ","Below ");
            t.detail+=std::to_string(std::lround(std::abs(*c.deltaZ)))+" m";
        }
    }
    return t;
}
template<class P>
void Paint(P& p,Layout l,const SphereCue& c,Material m=gold) {
    const float s=l.scale;
    if (c.bearing && !c.angles.verticalOnly) Arrow(p,l,c.angles.yaw,m);
    if (c.bearing && c.angles.verticalOnly) {
        // With no reliable horizontal bearing the stacked marks are unambiguous.
        const auto at=[&](float x,float h){return Point{l.center.x+x*s,l.center.y-h*s*c.angles.vertical};};
        for(float h:{-10.f,10.f}) for(float side:{-1.f,1.f}) {
            auto a=at(0,h+11),b=at(20*side,h-2),d=at(0,h),e=at(20*side,h-13);
            p.Line(a,b,0x130f0b,245,4*s);p.Line(d,e,0x130f0b,245,4*s);
            p.Triangle(a,b,e,m.lit,255);p.Triangle(a,e,d,m.face,255);
        }
    }
    const auto text=Describe(c);
    p.Readout({l.center.x,l.center.y+46*s},text.distance,16*s,0xffffff,108*s);
    if (!text.detail.empty())
        p.Readout({l.center.x,l.center.y+62.5f*s},text.detail,12.5f*s,m.edge,118*s);
}
} // namespace DirectionHud::Floating
