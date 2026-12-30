#pragma once
#include "DirectionGlyph.h"
#include "../../Runtime/SphereCue.h"
#include "../../Runtime/UiLanguage.h"
#include <array>

namespace DirectionHud::WaypointArrow {
// A fixed oblique view keeps the arrow legible at all heights. Only the
// horizontal bearing rotates the mesh. Height belongs to the second line.
struct Material { unsigned edge, lit, face, shade, side, dark; };
inline constexpr Material gold{0xfff6bf,0xffe963,0xffca16,0xf49a08,0xbe6208,0x68310e};

inline constexpr std::array<Point,7> outline{{
    {0,42},{30,3},{12,3},{12,-33},{-12,-33},{-12,3},{-30,3}
}};
inline constexpr float capFraction=.30f;

struct Pose {
    static constexpr bool spatial=false;
    bool wall(Point a,Point b,Point,Point) const { return b.x<a.x; }
    bool showTop() const {return true;}
    bool toward() const {return false;}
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

// V12's seven vertices, lighting, bevels and white nose are shared by
// both projections. Only the pose and hidden-surface handling differ.
template<class P,class Projection>
void Draw(P& p,Layout l,const Projection& pose,Material m) {
    constexpr unsigned ink=0x130f0b;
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
    std::array<Point,7> top,base;
    for(size_t i=0;i<outline.size();++i) {
        const auto a=outline[i];
        top[i]=at(a.x,a.y,3);
        // Bevel the underside of the tip to keep the shadow clear of
        // the range line when the arrow faces directly back.
        base[i]=at(a.x,i==0 ? 37.f : a.y,-7);
    }
    const auto drawFace=[&](bool head) {
        const int firstPass=Projection::spatial && head==pose.toward() ? 1:0;
        for (int pass=firstPass;pass<2;++pass) for(size_t i=0;i<outline.size();++i) {
            if constexpr(Projection::spatial) {
                if (pass && (i<=1 || i>=5)!=head) continue;
            }
            const auto j=(i+1)%outline.size();
            const auto a=top[i],b=top[j],c=base[j],d=base[i];
            if (!pass && pose.showTop()) line(a,b,ink,3.4f,236);
            if (!pose.wall(a,b,c,d)) continue;
            if (!pass) {
                line(c,d,ink,3.4f,230);line(a,d,ink,3.4f,230);line(b,c,ink,3.4f,230);
            } else {
                const float k=.55f-.40f*(b.y-a.y)/std::hypot(b.x-a.x,b.y-a.y);
                const auto side=Mix(m.dark,m.side,k);
                quad(a,b,c,d,side);
                if(i==0 || j==0) {
                    const auto u=i==0?a:b, v=i==0?d:c;
                    auto cut=[](Point start,Point end){
                        return Point{start.x+capFraction*(end.x-start.x),start.y+capFraction*(end.y-start.y)};
                    };
                    const auto e=cut(u,i==0?b:a),f=cut(v,i==0?c:d);
                    quad(u,e,f,v,0xbccad2);line(e,f,ink,1.1f);
                }
            }
        }
        if (!pose.showTop()) return;
        // A broad, continuous yellow surface. The dark side and pale leading
        // edge stay separate in bright skies and in shaded environments.
        const Point tip=top[0],joint=at(0,3,3),heel=at(0,-33,3);
        for (int i:{0,1}) {
            const auto wing=top[i?1:6],neck=top[i?2:5],end=top[i?3:4];
            const float shine=.5f+(i?-1.f:1.f)*(.34f*pose.y+.16f*pose.x);
            if (!Projection::spatial || !head) {
                const auto shaft=Mix(m.shade,m.face,.35f+.65f*shine);
                quad(joint,neck,end,heel,shaft);
                const auto innerTop=at(i?9.f:-9.f,3,3), innerEnd=at(i?9.f:-9.f,-30,3);
                quad(neck,end,innerEnd,innerTop,Mix(shaft,m.edge,.10f+.7f*shine));
                tri(heel,end,innerEnd,Mix(m.side,shaft,.4f));
                line(neck,end,Mix(shaft,m.edge,.54f),1.f);
                line(end,heel,m.side,1.2f);
            }
            if (Projection::spatial && !head) continue;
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
        if (!Projection::spatial || !head) line(joint,heel,m.face,1.f);
        if (!Projection::spatial || head) {
            line(joint,at(0,30.3f,3),m.lit,.9f);
            line(tip,at(0,30.3f,3),0xffffff,1);
        }
    };
    if constexpr(Projection::spatial) {
        drawFace(!pose.toward());
        drawFace(pose.toward());
    } else drawFace(true);
}

} // namespace DirectionHud::WaypointArrow
