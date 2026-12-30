#pragma once
#include "CompassV10Reference.h"

// Prior projection used only by the original regression suite and the
// side-by-side bearing check.
namespace DirectionHud::Compass {
// Swept wings with a deep V cut and a raised spine. The bright tip is the bearing.
// The beveled lower edge and the back of each wing remain visible edge-on.
template<class Painter>
void DrawDart(Painter& p, Layout layout, const CompassView& view, Palette col) {
    const float s=layout.scale;
    auto vertex=[&](float x,float y,float z) {
        const auto a=view(x,y,z);
        return Point{layout.center.x+s*a.x,layout.center.y+s*a.y};
    };
    const Point nose=vertex(0,CompassView::length,0), ridge=vertex(0,-5,13), keel=vertex(0,-5,-8);
    const int nearWing=view.NearWing();
    const float light=.5f+.5f*(.82f*view.cy+.55f*view.sy);
    // Pass one outlines the silhouette. Pass two covers the internal borders.
    for (bool outline:{true,false}) for (int sign:{-nearWing,nearWing}) {
        const float side=float(sign);
        const Point wing=vertex(side*30,-32,0), base=vertex(side*27,-5-27.f*27/30,-9);
        const bool top=side*Area(nose,wing,ridge)>0;
        const bool under=side*Area(nose,keel,base)>0;
        const bool bevel=side*Area(nose,base,wing)>0;
        const bool rear=side*Area(wing,base,keel)>0;
        const float glow=sign<0 ? light : 1-light;
        const auto stroke=[&](Point a,Point b,unsigned color,float w) {
            p.Line(a,b,outline ? 0x0b101c : color,outline ? 210 : 245,(outline?3.2f:w)*s);
        };
        const auto face=[&](Point a,Point b,Point c,unsigned color) {
            if (!outline) p.Triangle(a,b,c,color,255);
        };
        // Keep highlights off the rear edges. Otherwise an illuminated wing
        // can look like the point while the arrow turns across the viewer.
        if (rear) {
            face(wing,base,keel,col.dark);
            face(wing,keel,ridge,Mix(col.dark,col.back,.3f+.6f*glow));
            stroke(wing,base,col.side,.85f);
            stroke(base,keel,col.back,.9f);
            stroke(wing,ridge,col.side,.9f);
            stroke(keel,ridge,col.back,1.f);
        }
        // The same light nose and dark seam wrap over every visible face,
        // including the underside. Split along projected edges to keep
        // the tip joined to its facets at grazing angles.
        const auto panel=[&](Point a,Point b,float tA,float tB,unsigned body,unsigned cap) {
            const auto cut=[&](Point v,float t) {
                return Point{nose.x+(v.x-nose.x)*t,nose.y+(v.y-nose.y)*t};
            };
            const Point u=cut(a,tA),v=cut(b,tB);
            face(nose,a,b,body);
            face(nose,u,v,cap);
            stroke(u,v,col.dark,1.65f);
        };
        if (bevel) {
            panel(base,wing,.28f,.28f,Mix(col.dark,col.side,.12f+.56f*glow),col.light);
            stroke(nose,base,col.side,.85f);
            stroke(nose,wing,col.rim,.95f);
        }
        if (under || top) {
            const auto facet=[&](Point edge, Point spine, bool upper) {
                const float brightness=upper ? .54f+.83f*glow : .24f+.7f*glow;
                const unsigned body=brightness<=1 ? Mix(col.side,col.mid,brightness)
                                                   : Mix(col.mid,col.light,brightness-1);
                panel(edge,spine,.28f,.23f,body,Mix(col.light,0xffffff,.54f+.46f*glow));
                const auto inset=[&](Point q,float t){
                    return Point{q.x+(nose.x-q.x)*t,q.y+(nose.y-q.y)*t};
                };
                const Point end=inset(edge,.11f), root=inset(spine,.19f);
                face(edge,spine,root,Mix(col.back,col.side,.57f*glow));
                face(edge,root,end,Mix(col.back,col.side,glow));
                stroke(edge,spine,col.back,.85f);
                stroke(nose,edge,col.rim,.95f);
                stroke(nose,spine,col.light,1.2f);
            };
            if (under) facet(base,keel,false);
            if (top) facet(wing,ridge,true);
        }
    }
}

// Keep pitch and azimuth visually independent. The main dart is viewed
// from eye level on slopes. Roll its wings into the screen plane so a
// sideways approach cannot collapse the triangular silhouette.
inline CompassView FlightView(const SphereCue& cue) {
    const CompassView raw(cue.angles);
    if (!cue.angles.vertical) {
        auto level=raw.Readable();
        if (cue.trusted) {
            level.st=float(std::sin(26*rad));
            level.ct=float(std::cos(26*rad));
        }
        return level;
    }
    // Deliberately enlarge shallow slopes. The displayed angle is symbolic;
    // distance and signed elevation continue to come from the measured fix.
    const float angle=float(32*rad)+std::abs(raw.sp)*float(44*rad);
    const float right=raw.sy*std::cos(angle);
    const float up=cue.angles.vertical*std::sin(angle);
    const float span=std::hypot(right,up);
    auto v=raw;
    v.sy=right/span;
    v.cy=up/span;
    v.cp=span;
    v.sp=-raw.cy*std::cos(angle);
    v.st=1; v.ct=0;
    return v;
}
} // namespace DirectionHud::Compass
