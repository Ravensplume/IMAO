#include "RoutePlanningServiceTestHost.h"
#include "Runtime/MarkerElevation.h"
#include "Runtime/NavigationHeight.h"
#include "Runtime/DirectionMode.h"
#include "Runtime/GlobeMotion.h"
#include "Runtime/AnchorMotion.h"
#include "Runtime/VisualPitch.h"
#ifdef IMAO_SPATIAL_PREVIEW
#include "Runtime/AnchorReadout.h"
#endif
#include "Coordinate/CameraHeading.h"
#include "ImguiDraw/Routes/DirectionGlyph.h"
#include "ImguiDraw/Routes/SphereGlyph.h"
#include "CompassV5Reference.h"
#include "VerticalV16Reference.h"
#include "FloatingV12Reference.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>

using namespace DirectionHud;
using Q = MarkerElevation::Match;
static void Check(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
}

static void CheckProjectionGeometry() {
    using Vision::ClientFov;
    for (auto size : {cv::Size(2560,1440), cv::Size(2560,1600), cv::Size(3440,1440), cv::Size(5120,1440)}) {
        for (double lens : {68.,74.,92.}) {
            CameraView camera{0,0,ClientFov(size,lens)};
            const double focal=1280/std::tan(lens*CV_PI/360);
            const auto mark=ProjectOffset(size.width,size.height,20,-60,0,camera,10.6);
            Check(mark && std::abs(mark->x-size.width*.5-20*focal/66.3)<.01 &&
                  std::abs(mark->y-size.height*.5+10*focal/66.3)<.01,"off-axis projection changed focal length");
        }
    }
    const auto wing=ProjectOffset(5120,1440,75,-60,0,{0,0,ClientFov({5120,1440},74)},.6);
    Check(wing && wing->x>3840,"visible anchor clipped to the tracking crop");
    Check(ClientFov({1024,768},74)==0,"invalid client generated an angle");
}

static void CheckDirectionModes() {
    Check(CurrentMode() == Mode::Off, "navigation cues opt in");
    struct Case { Mode mode; bool projection, withAnchor, withoutAnchor; };
    for (auto c : { Case{Mode::Off,false,false,false}, Case{Mode::Arrow,false,true,true},
                    Case{Mode::Anchor,true,false,false}, Case{Mode::Both,true,true,true},
                    Case{Mode::Hybrid,true,false,true}, Case{Mode::Sphere,false,false,false},
                    Case{Mode::SphereAnchor,true,false,false} }) {
        SetMode(c.mode);
        Check(CurrentMode()==c.mode && UsesAnchor(c.mode)==c.projection &&
              ShowArrow(c.mode,true)==c.withAnchor && ShowArrow(c.mode,false)==c.withoutAnchor,
              "anchor and arrow visibility");
    }
    SetMode(Mode::Off);
}

struct DartProbe {
    int faces=0;
    float minX=0,maxX=0,minY=0,maxY=0;
    void Sample(Point p) {
        Check(std::isfinite(p.x) && std::isfinite(p.y) &&
              std::hypot(p.x,p.y)<CompassView::radius,"dart stays inside ring");
        minX=std::min(minX,p.x); maxX=std::max(maxX,p.x);
        minY=std::min(minY,p.y); maxY=std::max(maxY,p.y);
    }
    void Triangle(Point a,Point b,Point c,unsigned,int) {
        Sample(a); Sample(b); Sample(c); ++faces;
    }
    void Line(Point a,Point b,unsigned,int,float) { Sample(a); Sample(b); }
};

static void CheckDart() {
    for (int yaw=-180; yaw<=180; yaw+=5) for (int pitch=-90; pitch<=90; pitch+=5) {
        const CompassView view(Cue{yaw*rad,pitch*rad});
        const auto center=view(0,0,0), az=view.Azimuth();
        Check(center.x==0 && center.y==0,"3D arrow has a fixed center pivot");
        Check(std::abs(std::hypot(az.x,az.y)-CompassView::radius)<.001 &&
              std::abs(az.y+CompassView::radius*std::cos(yaw*rad))<.001,
              "rim bearing independent of pitch");
        DartProbe probe;
        Compass::DrawDart(probe,{{0,0},1},view,Compass::Colors(SphereCue{}));
        Check(probe.faces>=2 && std::max(probe.maxX-probe.minX,probe.maxY-probe.minY)>36,
              "visible solid at all headings including end-on");
    }
    const CompassView right(Cue{90*rad,0}), down(Cue{90*rad,-60*rad});
    Check(ProjectSphere(right).tip.x>46 && ProjectSphere(down).tip.y>30 && ProjectSphere(down).tip.x<26,
          "pitch turns the nose down and foreshortens the arrow");
    Check(right(29,-33,1).x<0 && right(-29,-33,1).x<0,"both wings behind pivot");
}

static void CheckDartVisibility() {
    double shortest=CompassView::length, largestStep=0;
    for (int pitch=-89;pitch<=89;++pitch) {
        std::optional<Point> previous;
        for (int yaw=-180;yaw<=180;++yaw) {
            const CompassView raw(Cue{yaw*rad,pitch*rad});
            const auto display=raw.Readable();
            const auto nose=ProjectSphere(display).tip;
            const auto az=raw.Azimuth();
            const auto pointer=Compass::Bearing(display,1.f);
            Check(std::abs(pointer.tip.x*az.y-pointer.tip.y*az.x)<.001f &&
                  pointer.tip.x*az.x+pointer.tip.y*az.y>0, "bearing stays on true azimuth");
            Check(std::isfinite(nose.x) && std::isfinite(nose.y),"finite dial projection");
            shortest=std::min(shortest,double(std::hypot(nose.x,nose.y)));
            if (previous) largestStep=std::max(largestStep,
                double(std::hypot(nose.x-previous->x,nose.y-previous->y)));
            previous=nose;
            if (pitch%5==0 && yaw%5==0) {
                DartProbe probe;
                Compass::DrawDart(probe,{{0,0},1},display,Compass::Colors(SphereCue{}));
                Check(probe.faces>=2,"solid display even looking into nose");
            }
        }
    }
    std::cout<<"Dart display: minimum tip radius="<<shortest<<" maximum one-degree step="<<largestStep<<'\n';
    Check(shortest>18 && largestStep<3,"visible tip and continuous yaw sweep");
    for (double yaw:{0.,180.}) {
        const auto view=CompassView(Cue{yaw*rad,(yaw==0 ? -38 : 38)*rad}).Readable();
        const auto nose=ProjectSphere(view).tip;
        Check(nose.y*view.cy < -20,"end-on tip still shows front versus back");
    }
}

// Count distinct shapes in the finished overlay, even when colors and ranges match.
struct CompassProbe {
    int rear=0, bands=0, levels=0, faces=0;
    float landingY=0;
    std::string label;
    void Line(Point,Point,unsigned,int,float) {}
    void Disc(Point,float,unsigned,int) {}
    void Rim(Point,float,unsigned,int,float) {}
    void Triangle(Point,Point,Point,unsigned,int) { ++faces; }
    void Caption(Point,const std::string& text,float,unsigned) { label=text; }
    template<size_t N>
    void Path(const std::array<Point,N>& points,unsigned,int,float) {
        if constexpr (N==19) ++rear;
        if constexpr (N==25) ++bands;
        if constexpr (N==21) { ++levels; landingY=points.front().y; }
        for (auto p:points) Check(std::isfinite(p.x) && std::isfinite(p.y),"finite compass path");
    }
};
static void CheckRearAndVertical() {
    const auto paint=[](const SphereCue& cue) {
        CompassProbe p;
        PaintSphere(p,{{0,0},1},cue);
        return p;
    };
    for (int side:{-1,1}) {
        const auto behind=ResolveSphere(0,80,0,{side*6000,Q::Near},0).value();
        auto rear=paint(behind);
        Check(rear.rear==1 && rear.bands>0 && !rear.levels,"rear bearing and turn badge");
        for (int heading=0;heading<360;heading++) {
            const auto stacked=ResolveSphere(0,0,heading,{side*10000,Q::Near},0).value();
            auto vertical=paint(stacked);
            Check(behind.Distance()==stacked.Distance() && rear.label!=vertical.label &&
                  !vertical.bands && !vertical.rear && vertical.levels==2 &&
                  side*vertical.landingY<0 && vertical.faces==8,
                  "vertical cue has distinct silhouette independent of camera yaw");
        }
    }
    for (int heading:{-180,-179,179,180})
        Check(paint(ResolveSphere(0,-100,heading,{0,Q::Near},0).value()).rear==1,"wrap at rear");
    auto front=paint(ResolveSphere(0,-80,0,{-6000,Q::Near},0).value());
    Check(front.bands>0 && !front.rear && !front.levels,"no turn badge in front");
    auto lost=paint(ResolveSphere(0,0,0,{},{}).value());
    Check(!lost.faces && !lost.rear && !lost.levels && !lost.bands,"no invented altitude");
}

static void CheckFlightView() {
    // Front/back must not invert the sign of elevation. The yaw indicator
    // remains in world space even when the central arrow is pointing up.
    for (int yaw=-180;yaw<=180;++yaw) for (int height:{-300,-78,-3,0,3,78,300}) {
        const auto cue=ResolveSphere(0,-100,-yaw,{height*100,Q::Near},0).value();
        const auto view=Compass::FlightView(cue);
        const auto tip=ProjectSphere(view).tip;
        const auto bearing=Compass::Bearing(CompassView(cue.angles),1.f).tip;
        Check(std::abs(bearing.x-60*std::sin(yaw*rad))<.001 &&
              std::abs(bearing.y+60*std::cos(yaw*rad))<.001,"independent horizontal bearing");
        Check(std::isfinite(tip.x) && std::isfinite(tip.y),"finite flight view");
        if (height>0) Check(tip.y<-20,"higher targets always tilt up, including behind");
        if (height<0) Check(tip.y>20,"lower targets always tilt down, including ahead");
        if (std::abs(std::sin(yaw*rad))>.01)
            Check(tip.x*std::sin(yaw*rad)>0,"flight view preserves left and right");
        DartProbe shape;
        Compass::DrawDart(shape,{{0,0},1},view,Compass::Colors(cue));
        Check(shape.faces>=2,"visible flight view");
    }
    const auto project=[](int dz) {
        const auto cue=ResolveSphere(0,100,0,{dz*100,Q::Near},0).value();
        return ProjectSphere(Compass::FlightView(cue)).tip.y;
    };
    Check(project(78)<-35 && project(0)>0 && project(0)<30 && project(-78)>35,
          "rear above, level and below retain different silhouettes");
}

struct ArrowProbe : DartProbe {
    int stamps=0, whiteNoseFaces=0;
    float whiteArea=0;
    Point nose{};
    void Disc(Point,float,unsigned,int) { ++stamps; }
    void Rim(Point,float,unsigned,int,float) { ++stamps; }
    void Triangle(Point a,Point b,Point c,unsigned color,int alpha) {
        if (a.x==nose.x && a.y==nose.y && color==0xffffff && alpha==255) {
            ++whiteNoseFaces;
            whiteArea+=std::abs(Compass::Area(a,b,c));
        }
        DartProbe::Triangle(a,b,c,color,alpha);
    }
};

static void CheckArrowBearing() {
    static_assert(Compass::bladeBase[0].y==0 && Compass::bladeBase[1].y==0);
    static_assert(Compass::bladeBase[2].y<0 && Compass::bladeBase[3].y<0);
    // Exercise the reported ambiguity: in V5 both high targets pointed up.
    const auto rear=ResolveSphere(0,100,0,{7800,Q::Near},0).value();
    const auto front=ResolveSphere(0,-100,0,{7800,Q::Near},0).value();
    Check(ProjectSphere(Compass::FlightView(rear)).tip.y<0 &&
          ProjectSphere(Compass::FlightView(front)).tip.y<0,"V5 ambiguity reproduced");
    for (int pitch=-89;pitch<=89;++pitch) {
        std::optional<Point> prev;
        for (int yaw=-180;yaw<=180;++yaw) {
            SphereCue cue{};
            cue.angles={yaw*rad,pitch*rad,(pitch>0)-(pitch<0)};
            cue.trusted=cue.bearing=true;
            cue.deltaZ=double(pitch);
            const CompassView camera(cue.angles);
            const Compass::ArrowPose pose(camera);
            const auto tip=pose.project(0,48,0), heel=pose.project(0,-37,0);
            const auto along=[&](Point p) { return p.x*std::sin(yaw*rad)-p.y*std::cos(yaw*rad); };
            Check(along(tip)>23 && along(heel)<-18 &&
                  std::abs(tip.x*std::cos(yaw*rad)+tip.y*std::sin(yaw*rad))<.001,
                  "nose follows horizontal direction at every height");
            if (prev) Check(std::hypot(prev->x-tip.x,prev->y-tip.y)<1.5,"continuous full rotation");
            prev=tip;
            ArrowProbe shape;
            shape.nose=tip;
            Compass::DrawArrow(shape,{{0,0},1},pose,Compass::Colors(cue));
            Check(shape.faces>=12 && shape.stamps==0,"plain shaft at every elevation");
            Check(shape.whiteNoseFaces>=2,"white arrowhead across elevation palettes");
            // Measure all visible surfaces, including the thin underside.
            float headArea=0, width=0, stem=0;
            auto across=[&](Point p){return std::abs(p.x*camera.cy+p.y*camera.sy);};
            for (int i=0;i<4;++i) {
                const auto a=Compass::bladeBase[i], b=Compass::bladeBase[(i+1)%4];
                const auto q=pose.project(a.x,Compass::shoulderY,a.y);
                const auto corner=Compass::shaftBase[i];
                width=std::max(width,across(q));
                stem=std::max(stem,across(pose.project(corner.x,Compass::shoulderY,corner.y)));
                headArea+=std::max(0.f,Compass::Area(tip,q,pose.project(b.x,Compass::shoulderY,b.y)));
                Check(along(tip)>along(q)+10,"apex always ahead of the whole base");
            }
            Check(width>1.6f*stem,"blade stays wider than stem after roll");
            const auto gold=Compass::Colors(cue);
            Check(gold.mid==0xffb437 && gold.rim==0xffd273,"constant gold at every height");
            Check(shape.whiteArea>.10f*headArea && shape.whiteArea<.11f*headArea,
                  "only the small nose cap is white");
        }
    }
    const auto unknown=ResolveSphere(0,80,0,{},{}).value();
    ArrowProbe fallback;
    Compass::DrawArrow(fallback,{{0,0},1},Compass::ArrowPose(CompassView(unknown.angles)),
                       Compass::Colors(unknown));
    Check(fallback.faces && !fallback.stamps,"no false level mark without height");
    for (int side:{-1,1}) {
        const auto high=ResolveSphere(side*100,0,0,{7800,Q::Near},0).value();
        const auto low=ResolveSphere(side*100,0,0,{-7800,Q::Near},0).value();
        Check(SphereReadout(high,0).find(side<0?DisplayLanguage::Choose("左上方","Left / above"):
              DisplayLanguage::Choose("右上方","Right / above"))==0,"raised side target");
        Check(SphereReadout(low,0).find(side<0?DisplayLanguage::Choose("左下方","Left / below"):
              DisplayLanguage::Choose("右下方","Right / below"))==0,"lowered side target");
    }
    std::cout<<"V10: 64619 angles checked, flat gold blade, white apex and rectangular stem\n";
}

struct FloatProbe : DartProbe {
    int rows=0;
    Point tip{};
    bool white=false;
    void Disc(Point center,float r,unsigned,int) {
        Check(r<=2,"only small outline joins, no dial"); Sample(center);
    }
    void Readout(Point p,const std::string& label,float size,unsigned,float width) {
        Check(!label.empty() && width<=120 && p.y+size<=75,"floating labels fit overlay");
        if (rows==0) Check(p.y-size*.5f-maxY>3,"clearance below tip");
        ++rows;
    }
    void Triangle(Point a,Point b,Point c,unsigned color,int alpha) {
        if (color==0xffffff) { tip=a; white=true; }
        DartProbe::Triangle(a,b,c,color,alpha);
    }
};
static void CheckFloatingArrow() {
    for(int yaw=-180;yaw<=180;++yaw) for(int height:{-80,0,80}) {
        auto cue=ResolveSphere(0,-60,-yaw,{height*100,Q::Near},0).value();
        FloatProbe p;
        Floating::Paint(p,{{0,0},1},cue);
        const double x=std::sin(yaw*rad),y=-.79*std::cos(yaw*rad);
        Check(p.white && std::abs(p.tip.x-42*x)<.001 && std::abs(p.tip.y-(42*y-1.839))<.001,
              "white tip points horizontally regardless of height");
        Check(p.maxX-p.minX>=45 && p.maxY-p.minY>=40 && p.maxY<35,"legible floating silhouette");
        Check(p.rows==(height||std::cos(yaw*rad)<-.15 ? 2:1),"height or rear hint");
        const auto label=Floating::Describe(cue);
        Check(label.distance==(height?"100 m":"60 m"),"range stays visible");
        if(height) Check(label.detail.find("80 m")!=std::string::npos,"signed altitude text");
    }
    for(int sign:{-1,1}) {
        FloatProbe p;
        Floating::Paint(p,{{0,0},1},*ResolveSphere(0,0,{}, {sign*6000,Q::Near},0));
        Check(p.rows==2 && p.faces==8 && !p.white,"vertical only, no invented yaw");
    }
    auto approx=ResolveSphere(30,40,0,{9900,Q::Approximate},0).value();
    const auto text=Floating::Describe(approx);
    Check(text.distance.find("50 m")!=std::string::npos && text.detail.find("99")==std::string::npos,
          "horizontal fallback for uncertain height");
    FloatProbe lost;
    Floating::Paint(lost,{{0,0},1},*ResolveSphere(0,100,{}, {},{}));
    Check(lost.rows && !lost.faces,"missing heading clears arrow but preserves range");
    std::cout<<"Floating arrow: 1083 bearing and elevation combinations plus fallback cases checked\n";
}

struct AttitudeProbe {
    int caps=0, wraps=0, faces=0, texts=0;
    void vertex(Point v) {
        Check(std::isfinite(v.x) && std::isfinite(v.y) && std::hypot(v.x,v.y)<60,
              "projected vector inside instrument");
    }
    void Line(Point a,Point b,unsigned,int,float) { vertex(a); vertex(b); }
    void Triangle(Point a,Point b,Point c,unsigned rgb,int) {
        vertex(a); vertex(b); vertex(c); ++faces;
        // V12 has pale gold bevels too. Count the white tip itself.
        if (rgb==0xffffff) ++caps;
        if (rgb==0xbccad2) ++wraps;
    }
    void Disc(Point,float,unsigned,int) {}
    void Rim(Point,float,unsigned,int,float) {}
    template<size_t N>
    void Path(const std::array<Point,N>& pts,unsigned,int,float) {
        for(auto pt:pts) vertex(pt);
    }
    void Caption(Point c,const std::string& t,float scale,unsigned,float opacity) {
        Check(!t.empty() && c.y+11*scale<98 && opacity>0 && opacity<=1,"single-line vertical label");
        ++texts;
    }
    void Readout(Point c,const std::string& t,float size,unsigned,float width,float=1) {
        Check(!t.empty() && c.y+.5f*size+2<98 && width*.5f+2<68,"readout within overlay");
        ++texts;
    }
};

static void CheckAttitude() {
    constexpr Layout layout{{0,0},1};
    constexpr auto material=WaypointArrow::gold;
    static_assert(material.face==Floating::gold.face && material.lit==Floating::gold.lit &&
                  material.shade==Floating::gold.shade && material.edge==Floating::gold.edge &&
                  material.side==Floating::gold.side && material.dark==Floating::gold.dark);
    static_assert(WaypointArrow::outline[0].y==42 && WaypointArrow::outline[1].x==30 &&
                  WaypointArrow::outline[2].x==12 && WaypointArrow::outline[3].y==-33 &&
                  WaypointArrow::capFraction==.30f);
    for(int yaw:{-90,90}) {
        const Attitude::Frame side(yaw*rad,0,0);
        const Attitude::Plate plate(side);
        const Floating::Pose original(yaw*rad);
        for (auto v:WaypointArrow::outline) for (float h:{3.f,-7.f}) {
            const auto a=plate.project(v.x,v.y,h), b=original.project(v.x,v.y,h);
            Check(std::hypot(a.x-b.x,a.y-b.y)<.01,"left/right match V12 vertices");
        }
    }
    for (int yaw=-180;yaw<=180;yaw++) for (int elevation=-90;elevation<=90;elevation++) {
        const Attitude::Frame frame(yaw*rad,elevation*rad,0);
        const auto a=frame.axis;
        Check(std::abs(a.dot(a)-1)<1e-5 && std::abs(a.dot(frame.right))<1e-5 &&
              std::abs(a.dot(frame.up))<1e-5,"orthonormal pointer axes");
        AttitudeProbe probe;
        Attitude::DrawVector(probe,layout,frame);
        Check(probe.faces>=3,"no empty pose");
    }
    for(int yaw:{-90,90,180,0}) {
        const auto c=Attitude::Resolve(0,-100,-yaw,{0,Q::Near},0).value();
        const Attitude::Frame f(c.angles.yaw,c.angles.pitch,0);
        const Attitude::Plate plate(f);
        const auto tip=plate.project(0,42,0),end=plate.project(0,-33,0);
        AttitudeProbe p;
        Attitude::Paint(p,layout,c,0.);
        Check(p.texts==2 && c.Distance()==100,"horizontal cardinal readout");
        if (yaw==0) Check(f.axis.z>.999 && !p.caps && !p.wraps && p.faces==6,"front shows tail and shoulders");
        if (yaw==180) Check(f.axis.z<-.999 && !p.caps && p.wraps==4,"rear shows white wrap on both sides of tip");
        if (std::abs(yaw)==90) Check(tip.x*yaw>3779 && end.x*yaw<-2969 &&
            std::abs(tip.y)<.001 && p.caps==2 && p.wraps==2,"full horizontal left/right profile");
    }
    const Attitude::Frame up(0,35*rad,35*rad), level(0,0,35*rad);
    Check(up.axis.z>.999 && std::abs(up.axis.y)<.001 && level.axis.y<-.5,
          "camera pitch changes screen height relative to horizon");
    auto above=Attitude::Resolve(0,0,{}, {5000,Q::Near},0).value();
    Check(above.angles.verticalOnly && above.bearing && above.angles.pitch>1.57,"vertical without yaw");
    auto unknown=Attitude::Resolve(30,40,0,{},{}).value();
    AttitudeProbe fallback;
    Attitude::Paint(fallback,layout,unknown,45.);
    Check(!unknown.trusted && fallback.texts==2 && unknown.Distance()==50,"unknown height gives flat range");
    auto missing=Attitude::Resolve(10,0,{}, {1200,Q::Near},0).value();
    AttitudeProbe blank;
    Attitude::Paint(blank,layout,missing,{});
    Check(!blank.faces && blank.texts==2,"no stale pointer without heading");
    std::cout<<"Attitude: 65341 orientations and four directional silhouettes passed\n";
}

static void CheckVerticalBlend() {
    // Retain the previous five-metre calibration as a regression case.
    const auto VerticalBlend=[](const SphereCue& c){return Attitude::VerticalBlend(c,5.);};
    const auto cue=[](double distance,int height,Q quality=Q::Near) {
        return Attitude::Resolve(distance,0,0,{height,quality},0).value();
    };
    for (int sign:{1,-1}) {
        const auto close=cue(3,sign*1800), middle=cue(4,sign*1800);
        Check(VerticalBlend(close)==1 && close.Distance()>18,"horizontal range, not slant range");
        Check(VerticalBlend(middle)==.5f && VerticalBlend(cue(5,sign*1800))==0 &&
              VerticalBlend(cue(5.01,sign*1800))==0,"5 m gate and symmetric fade");
        Check(VerticalBlend(cue(0,sign*100))==0 && VerticalBlend(cue(3,sign*250))==0 &&
              VerticalBlend(cue(3,sign*400))>0 && VerticalBlend(cue(3,sign*400))<1,
              "same floor and shallow angles retain spatial navigation");
        Check(!VerticalBlend(cue(1,sign*1800,Q::Approximate)) &&
              !VerticalBlend(cue(1,sign*1800,Q::Conflicting)) &&
              !VerticalBlend(*Attitude::Resolve(1,0,0,{sign*1800,Q::Near},{})),
              "vertical cue requires reliable height");
        float prev=1;
        for(int i=0;i<=600;++i) {
            const float v=VerticalBlend(cue(.01*i,sign*1800));
            Check(v<=prev && v>=0 && prev-v<.008f,"continuous vertical transition");
            prev=v;
        }
        struct Probe : AttitudeProbe {
            int capAlpha=0, markAlpha=0;
            float apex=0;
            void Triangle(Point a,Point b,Point c,unsigned rgb,int alpha) {
                AttitudeProbe::Triangle(a,b,c,rgb,alpha);
                if (rgb==0xffffff) capAlpha=alpha;
                if (rgb==WaypointArrow::gold.lit && a.x==0 && std::abs(a.y)==21) {
                    apex=a.y;
                    markAlpha=alpha;
                }
            }
        };
        for(double pitch:{-55.,0.,55.}) {
            Probe full;
            Attitude::Version16::Paint(full,{{0,0},1},close,pitch);
            Check(full.faces==8 && full.markAlpha==255 && full.apex==-21*sign &&
                  !full.capAlpha && full.texts==2,"upright double chevron despite pitch");
        }
        for (int hz:{10,30,60,120}) {
            Attitude::VerticalFade fade;
            const double dt=1./hz;
            fade.Update(cue(6,sign*1800),-1,5.);
            for (int i=1;i<=hz;++i) fade.Update(cue(5.-i*dt,sign*1800),dt,5.);
            for (int i=0;i<hz;++i) fade.Update(middle,dt,5.);
            Check(fade.opacity==1,"stationary at 4 m settles to chevrons");
            for (int i=0;i<hz;++i) fade.Update(cue(4.05,sign*1800),dt,5.);
            Check(fade.opacity==1,"minor jitter does not switch direction");
            for (int i=0;i<hz;++i) fade.Update(cue(4.6,sign*1800),dt,5.);
            Check(fade.opacity==0,"outer transition settles to V15");
            fade.Update(close,-1,5.);
            Check(fade.Update(cue(5,sign*1800),dt,5.)==0,"never linger past 5 m");
            fade.Update(close,-1,5.);
            Check(fade.Update(cue(1,sign*1800,Q::Missing),dt,5.)==0,"drop stale height");
        }
        Probe mix;
        Attitude::Version16::Paint(mix,{{0,0},1},middle,0.,VerticalBlend(middle));
        Check(mix.capAlpha==128 && mix.markAlpha==128 && mix.texts==2,"both glyphs fade at 4 m");
    }
    std::cout<<"Vertical fade: 5 m boundary, height gating, up/down, opacity and pitch passed\n";
}

static void CheckVerticalIndicator() {
    struct Probe : AttitudeProbe {
        int halves=0,light=0,mid=0,apex=0,tipOpacity=0,markOpacity=0;
        int goldFaces=0,groundArcs=0;
        float top=100,bottom=-100;
        unsigned tint=0;
        std::string label;
        void Path(const std::array<Point,21>& pts,unsigned color,int,float) {
            AttitudeProbe::Path(pts,0,0,0);
            if (color==0xffd273 && std::all_of(pts.begin(),pts.end(),[](Point p){
                return p.y>=28 && p.y<=40;
            })) ++groundArcs;
            ++halves;
            Check(std::abs(std::abs(pts[0].y)-34)<.01 && std::abs(std::abs(pts[0].x)-31)<.01,
                  "landing ellipse matches original size");
        }
        void Triangle(Point a,Point b,Point c,unsigned rgb,int alpha) {
            AttitudeProbe::Triangle(a,b,c,rgb,alpha);
            if(rgb==0xffffff) tipOpacity=alpha;
            if(a.x!=0 || std::abs(b.x)!=25) return;
            if (rgb==0xffedac || rgb==0xffb437) ++goldFaces;
            top=std::min({top,a.y,b.y,c.y});
            bottom=std::max({bottom,a.y,b.y,c.y});
            if(std::abs(a.y)>=24) apex=int(a.y);
            if(rgb==0xc4faff || rgb==0xffedac) ++light;
            if(rgb==0x46d6ff || rgb==0xffb437) ++mid;
            markOpacity=alpha;
        }
        void Caption(Point c,const std::string& t,float scale,unsigned color,float opacity) {
            AttitudeProbe::Caption(c,t,scale,color,opacity);
            label=t;
            tint=color;
        }
    };
    for(int sign:{-1,1}) {
        const auto cue=*Attitude::Resolve(0,0,{}, {sign*10000,Q::Near},0);
        // Keep the original V4 colour and geometry checks against its archived renderer.
        {
            Probe full;
            const Compass::Palette old=sign>0 ? Compass::Colors(cue) :
                Compass::Palette{0xc4faff,0x46d6ff,0x1583bd,0x165580,0x0b2b52,0x77eaff};
            Compass::DrawVertical(full,{{0,0},1},sign,old);
            full.Caption({0,72},SphereReadout(cue,0),1,old.rim,1);

            Check(full.halves==2 && full.faces==8 && full.light==4 && full.mid==4 &&
                  full.markOpacity==255 && full.apex==-24*sign && !full.tipOpacity,
                  "V4 vertical chevrons and landing ring are camera independent");
            Check(full.texts==1 && full.tint==(sign>0?0xffd273u:0x77eaffu) &&
                  full.label==SphereReadout(cue,0),"one original direction, range and signed height caption");
        }
        for(double pitch:{-55.,0.,55.}) {
            Probe current;
            Attitude::Paint(current,{{0,0},1},cue,pitch);
            Check(current.halves==2 && current.groundArcs==2 && current.faces==8 &&
                  current.goldFaces==8 && current.light==4 && current.mid==4 &&
                  current.markOpacity==255 && !current.tipOpacity,
                  "fixed gold ground ring and two gold chevrons at every pitch");
            Check(current.top==-30 && current.bottom==24 && current.apex==(sign>0?-30:24),
                  "both directions share a footprint clear of the ground");
            Check(current.texts==1 && current.tint==0xffd273 && current.label==SphereReadout(cue,0),
                  "gold single line with original signed height");
        }
        Probe mixed,boundary;
        const auto oldMix=*Attitude::Resolve(4,0,0,{sign*1200,Q::Near},0);
        const auto oldBoundary=*Attitude::Resolve(5,0,0,{sign*1200,Q::Near},0);
        Attitude::Paint(mixed,{{0,0},1},oldMix,0.,Attitude::VerticalBlend(oldMix,5.));
        Attitude::Paint(boundary,{{0,0},1},oldBoundary,0.,Attitude::VerticalBlend(oldBoundary,5.));
        Check(mixed.groundArcs==2 && mixed.goldFaces==8 && mixed.tint==0xffd273,
              "ground stays below and gold through the dissolve");
        Check(mixed.halves==2 && mixed.tipOpacity==128 && mixed.markOpacity==128 &&
              mixed.texts==1 && mixed.label.find("13m")!=std::string::npos,
              "4 m dissolve, slant range and single caption");
        Check(!boundary.halves && boundary.tipOpacity==255 && boundary.texts==2 && boundary.label.empty(),
              "5 m retains V15");
    }
    std::cout<<"V18: fixed ground, gold faces, caption, camera and fade passed\n";
}

static void CheckCompactGlobe() {
    using namespace std::chrono_literals;
    using Attitude::VerticalBlend;
    using Attitude::SphereHeading;
    for(auto size:{cv::Size(1280,720),cv::Size(1920,1080),cv::Size(2560,1440),
                   cv::Size(3840,2160),cv::Size(3440,1440)}) {
        const auto old=Place(size.width,size.height);
        const float status=std::max(1.f,old.scale);
        const auto compact=PlaceSphere(size.width,size.height,status,0);
        const auto wrapped=PlaceSphere(size.width,size.height,status,105*status);
        Check(compact.center.x==old.center.x && compact.center.y<old.center.y &&
              std::abs(compact.scale-old.scale*.75f)<.001 &&
              compact.center.y-72*compact.scale>=75*status &&
              wrapped.center.y-72*wrapped.scale>=105*status &&
              wrapped.center.y+98*wrapped.scale<size.height,"compact globe clears reserved bar");
    }
    struct OpacityProbe:AttitudeProbe {
        int brightest=0;
        float caption=0;
        void Triangle(Point a,Point b,Point c,unsigned rgb,int alpha) {
            AttitudeProbe::Triangle(a,b,c,rgb,alpha);
            brightest=std::max(brightest,alpha);
        }
        void Caption(Point,const std::string&,float,unsigned,float opacity){caption=opacity;}
    };
    for (int sign:{1,-1}) {
        const auto make=[&](double d){return *Attitude::Resolve(d,0,0,{sign*2000,Q::Near},0);};
        Check(VerticalBlend(make(10))==0 && VerticalBlend(make(10.01))==0 &&
              VerticalBlend(make(9))==.5f && VerticalBlend(make(8))==1 &&
              VerticalBlend(make(6))==1,"10 m gate and 8 m full vertical");
        Check(!VerticalBlend(*Attitude::Resolve(8,0,0,{sign*300,Q::Near},0)) &&
              !VerticalBlend(*Attitude::Resolve(7,0,0,{sign*2000,Q::Approximate},0)),
              "shallow or uncertain target does not flip vertically");
        OpacityProbe p;
        Attitude::PaintOverlay(p,{{0,0},1},make(7),0.);
        Check(p.brightest==230 && std::abs(p.caption-.9f)<.001,"90 percent marks and caption");
        Attitude::VerticalFade fade;
        fade.Update(make(11),-1);
        for(int i=0;i<30;++i) fade.Update(make(8),1./60);
        Check(fade.opacity==1 && fade.Update(make(10),.01)==0,"vertical fade resets on exit");
    }
    const auto start=SphereHeading::Time{}+10s;
    for(int sign:{-1,1}) for(int hz:{30,60,120}) {
        SphereHeading tracker;
        for(int i=0;i<=hz;++i){
            auto t=start+std::chrono::microseconds(i*1000000/hz);
            const double angle=std::remainder(350.+sign*360.*i/hz,360.);
            const auto sample=tracker.Update({t,t,angle},{},t);
            Check(sample.angle && std::abs(*sample.angle-angle)<.001,"turn across north");
        }
        const auto end=start+1s;
        AnchorHeading rejected{};
        rejected.conflict=true;
        for(int ms:{33,67,100,160,220,260}) {
            auto t=end+std::chrono::milliseconds(ms);
            auto sample=tracker.Update({t,t,120},rejected,t);
            Check(sample.angle && sample.opacity>0 && sample.opacity<=1,"short conflict does not blink");
            const double coast=std::remainder(*sample.angle-350.,360.);
            Check(std::abs(coast)<=45.01 && (ms>100 || std::abs(coast-sign*.36*ms)<.1),
                  "bounded continuation uses the shortest angular delta");
        }
        Check(!tracker.Update({},rejected,end+320ms).angle,"no unbounded stale bearing");
        Check(tracker.Update({end+350ms,end+350ms,75},{},end+350ms).angle==75,"reacquire immediately");
        tracker={};
        Check(!tracker.Update({},{},end+360ms).angle,"target switch clears heading");
    }
    std::cout<<"Compact globe: 10 m, scale, opacity, fast turns, conflicts and expiry passed\n";
}

static void CheckGlobeMotion() {
    using namespace std::chrono_literals;
    const auto start=std::chrono::steady_clock::time_point{}+2s;
    Check(UsesSphere(Mode::SphereAnchor) && UsesAnchor(Mode::SphereAnchor) &&
          !UsesSphere(Mode::Both) && UsesSphere(Mode::Sphere) && !UsesAnchor(Mode::Sphere),
          "independent globe and anchor modes");
    const auto make=[](double yaw){return *Attitude::Resolve(0,-50,-yaw,{0,Q::Near},0);};
    for (int hz:{30,60,120}) {
        Attitude::GlobeMotion motion;
        const auto at=[&](int i){return start+std::chrono::microseconds(1000000*i/hz);};
        auto first=make(179);
        motion.Update(first,20.,start);
        auto next=make(-179);
        const auto held=motion.Update(next,{},at(1));
        Check(held && std::abs(*held-20)<.01 && std::abs(next.angles.yaw)>178*rad,
              "short pitch gap and north crossing do not jump");
        for(int i=2;i<=hz;++i){
            auto c=make(0);
            auto pitch=motion.Update(c,{},at(i));
            if(i>=2+hz/12) Check(std::abs(c.angles.yaw)<3*rad,"half turn catches up promptly");
            if(i==hz) Check(!pitch,"long pitch loss returns to level");
            Check(c.Distance()==50 && c.bearing,"display has no effect on navigation");
        }
        motion={};
        auto reset=make(75);
        motion.Update(reset,{},at(hz+1));
        Check(std::abs(reset.angles.yaw-75*rad)<1e-6,"no carry between targets");
        Attitude::GlobeBank bank;
        for(int i=0;i<2*hz;++i) {
            const double t=double(i)/hz;
            const auto plate=bank.Update(Attitude::Frame(.01*std::sin(13*t),0,.012*std::cos(13*t)),1.f/hz);
            Check(std::abs(plate.width.x)>.995 && std::abs(plate.width.dot(plate.axis))<.0001 &&
                  plate.normal.z<=.0001,"end-on jitter leaves the plate level");
        }
        for(int i=0;i<2*hz;++i) {
            const Attitude::Frame f(i*360.*rad/hz,0,0);
            const auto plate=bank.Update(f,1.f/hz);
            Check(plate.axis.dot(f.axis)>.9999 && std::abs(plate.normal.dot(plate.width))<.0001,
                  "bank smoothing never moves the target axis");
        }
    }
    std::cout<<"Globe motion: combo, pitch loss, fast turns and bank passed\n";
}

static void CheckSphere() {
    const auto high=ResolveSphere(0,-90,0,{13000,Q::Near},10).value();
    Check(high.trusted && high.Distance()==150 && high.deltaZ==120 &&
          std::abs(high.angles.pitch-std::atan2(120.,90.))<1e-6,"no clamp or 75 m cutoff");
    const auto proj=ProjectSphere(high);
    Check(proj.tip.y<proj.foot.y && proj.forward>0 &&
          SphereReadout(high,proj.forward).find("+120m")!=std::string::npos,"up and ahead");
    const auto low=ResolveSphere(0,-90,180,{-12000,Q::Near},0).value();
    const auto back=ProjectSphere(low);
    Check(back.forward<0 && back.tip.y>back.foot.y && low.Distance()==150,"below behind");
    const auto overhead=ResolveSphere(0,0,{}, {1500,Q::Near},0).value();
    Check(overhead.bearing && overhead.angles.verticalOnly && overhead.Distance()==15 &&
          ProjectSphere(overhead).tip.y < -29,"overhead without yaw");
    const auto guess=ResolveSphere(30,40,0,{12000,Q::Approximate},0).value();
    Check(!guess.trusted && guess.deltaZ && guess.Distance()==50 &&
          SphereReadout(guess,0).find("120m")==std::string::npos,"no false height precision");
    for (const auto quality:{Q::Conflicting,Q::Missing,Q::SpecialGravity}) {
        auto flat=ResolveSphere(30,40,0,{9000,quality},5).value();
        Check(!flat.deltaZ && flat.Distance()==50 && flat.angles.pitch==0,"unknown floor");
    }
    const auto noFix=ResolveSphere(3,4,{}, {8000,Q::Near},{}).value();
    Check(!noFix.deltaZ && !noFix.bearing && noFix.Distance()==5,"distance survives lost OCR and yaw");
    Check(!ResolveSphere(NAN,0,0,{},0) && !ResolveSphere(0,INFINITY,0,{},0),"invalid coordinates");
}

static void CheckAnchorOnlyAcquisition() {
    using namespace std::chrono_literals;
    using Fix=NavigationHeight::Fix;
    const auto start=NavigationHeight::Clock::now();
    RouteContinuity track;
    AnchorPositionGuard guard;
    auto sample=[&](auto at,const char* target,int generation=1,int revision=4,int scene=8) {
        if (!track.Continues(target,generation,revision,scene,at)) guard={};
        return guard.Update(Fix{344,at,11659,-5076},at);
    };
    Check(!ShowArrow(Mode::Anchor,false) && !sample(start,"chest") &&
          sample(start+100ms,"chest"),"anchor-only confirms a second fix without a painted arrow");
    Check(!sample(start+200ms,"other") && sample(start+300ms,"other"),"new target reacquires");
    Check(!sample(start+400ms,"other",2) && !sample(start+500ms,"other",2,5) &&
          !sample(start+600ms,"other",2,5,9) && sample(start+700ms,"other",2,5,9),
          "location generation, resize and scene each reset acquisition");
    Check(!sample(start+1101ms,"other",2,5,9),"a real sample gap discards the fix");
}

static void CheckHeight() {
    using namespace std::chrono_literals;
    NavigationHeight h;
    const auto t = NavigationHeight::Clock::now();
    h.Observe(8,1,1,t,20,30,0,.97f);
    h.Observe(8,1,1,t,20,30,0,.97f);
    h.Observe(8,1,2,t+50ms,20,30,0,.4f);
    Check(!h.Read(8,1,t+50ms,20,30), "one frame or low score");
    h.Observe(8,1,3,t+80ms,20,30,0,.95f);
    Check(h.Read(8,1,t+100ms,20,30).value().z==0, "sea level");
    Check(!h.Read(8,2,t+100ms,20,30) && !h.Read(9,1,t+100ms,20,30) &&
          !h.Read(8,1,t+100ms,90,50) && !h.Read(8,1,t+700ms,20,30), "scene/teleport/expiry");
    h.Observe(8,1,4,t+160ms,20,30,-201,.97f);
    Check(!h.Read(8,1,t+190ms,20,30), "single bad sign or jump");
    h.Observe(8,1,5,t+240ms,20,30,-204,.97f);
    Check(h.Read(8,1,t+245ms,20,30).value().z==-204, "signed descent");
    ItemDatas item;
    item.itemId = "1584547955554992128";
    item.layer.stateId=8;
    item.layer.countryId=5;
    item.nameId="qzx_01";
    auto e=LookupMarkerElevation(item,{11452,-4959},1);
    Check(e.match==Q::Near && e.centimeters==35524, "surveyed chest");
    Check(!LookupMarkerElevation(item,{11452,-4958},1).Usable() &&
          !LookupMarkerElevation(item,{11452,-4959},2).Usable(), "moved or other gravity");
    item.layer.floorId="B1";
    Check(!LookupMarkerElevation(item,{11452,-4959},1).Usable(), "changed floor");
    item.layer.floorId.clear();
    item.layer.stopKind=StopKind::Free;
    Check(!LookupMarkerElevation(item,{11452,-4959},1).Usable(), "free identity");
}

static void CheckDirection() {
    const MarkerElevation z{0,Q::Near};
    Check(!Resolve(30,20,{},z,0), "unknown camera");
    Check(!Resolve(0,0,0,z,1), "arrived");
    auto vertical=Resolve(1,0,{},z,220).value();
    Check(vertical.verticalOnly && vertical.vertical==-1 && vertical.meters==220, "directly below");
    Check(Resolve(0,-40,0,z,-20)->vertical==1 && Resolve(0,-40,0,z,-20)->meters==20, "above");
    Check(Resolve(0,-40,0,{0,Q::Approximate},-20)->meters==0, "no false precision");
    Check(!Resolve(0,-40,0,{0,Q::Conflicting},-20)->vertical &&
          !Resolve(0,-40,0,{},100)->vertical && !Resolve(0,-40,0,z,{})->vertical, "horizontal fallback");
    Check(std::abs(Resolve(30,0,90,z,0)->yaw)<.001 &&
          std::abs(Resolve(0,30,90,z,0)->yaw-90*rad)<.001, "relative camera");
    Check(std::abs(Ease({179*rad},{-179*rad},.04).yaw)>178*rad,"shortest arc");
    {
        cv::Mat tile(246,246,CV_8UC3);
        for (int y=0;y<246;y++) for (int x=0;x<246;x++) {
            const double a=std::atan2(x+.5-246*.506,246*.509-y-.5)/rad;
            const auto v=static_cast<unsigned char>(50+(std::abs(std::remainder(a,180.))<32.5 ? 25 : 0));
            tile.at<cv::Vec3b>(y,x)={v,v,v};
        }
        const auto fan=CameraFan(tile);
        Check(!CameraHeading(tile) && !fan.unique && fan.peaks[1].score>=18 &&
            std::abs(std::remainder(fan.peaks[0].angle-fan.peaks[1].angle,360.))>170,
            "ambiguous fans must stay available only for temporal association");
    }
    for (int size : {124,185,246,370}) {
        cv::Mat tile(size,size,CV_8UC4,cv::Scalar(60,60,60,255));
        Check(!CameraHeading(tile), "flat tile");
        cv::circle(tile, {size/2,size/2}, size/12, {0,240,255,255}, -1);
        Check(!CameraHeading(tile), "no player-heading fallback");
        for (int angle=0;angle<360;angle+=7) {
            for(int y=0;y<size;y++) for(int x=0;x<size;x++) {
                const double a=std::atan2(x+.5-size*.506, size*.509-y-.5)/rad;
                const auto v=static_cast<unsigned char>(45+((x+y)%17)/3+
                    (std::abs(std::remainder(a-angle,360.))<32.5 ? 25 : 0));
                tile.at<cv::Vec4b>(y,x)={v,v,v,255};
            }
            cv::circle(tile, {size/3,size/4}, size/24, {220,230,255,255}, -1);
            auto heading = CameraHeading(tile);
            Check(heading && std::abs(std::remainder(*heading-angle,360.))<3,"camera fan");
        }
    }
}

static void CheckAnchorCadence() {
    using namespace std::chrono_literals;
    using Fix=NavigationHeight::Fix;
    const auto start=NavigationHeight::Clock::now();
    for (auto step:{150ms,240ms,267ms,283ms,300ms,350ms}) {
        AnchorPositionGuard guard;
        for (int i=0;i<12;++i) {
            auto at=start+step*i;
            Fix fix{344,at,11659,-5076};
            Check(bool(guard.Update(fix,at+30ms))==(i!=0),"slow OCR must acquire from distinct frames");
            if (i) {
                const auto held=guard.Update(fix,at+step+29ms);
                Check(held && held->at==at,"no stationary gaps or timestamp refresh");
            }
        }
        Check(!guard.Update({},start+step*11+401ms),"stationary evidence expires");
    }
    AnchorPositionGuard guard;
    Fix initial{344,start,11659,-5076};
    Check(!guard.Update(initial,start) && !guard.Update(initial,start+280ms),"duplicates cannot confirm");
    Check(!guard.Update(Fix{344,start+450ms,11659,-5076},start+450ms),"separated first readings");
    Check(guard.Update(Fix{344,start+720ms,11659,-5076},start+720ms).has_value(),"stationary pair");
    Check(!guard.Update(Fix{344,start+1000ms,11659,-5085},start+1000ms),"spike ends stationary hold");
    Check(guard.Update(Fix{344,start+1090ms,11662,-5076},start+1090ms).has_value() &&
          !guard.Update({},start+1291ms),"moving fixes keep the short timeout");
}

#ifdef IMAO_SPATIAL_PREVIEW
static void CheckIndependentReadout() {
    using namespace std::chrono_literals;
    using Clock=NavigationHeight::Clock;
    const auto start=Clock::now()-20s;
    AnchorContext key{42,7,3,8,"p","r","box"};
    AnchorReadout reader;
    CoordinateRecognitionRequest request;
    std::shared_ptr<AnchorTicket> work;
    const auto submit=[&](CoordinateRecognitionRequest r) {
        request=r;
        return work=std::make_shared<AnchorTicket>();
    };
    const auto tick=[&](int ms,int frame,int x=100) {
        return reader.Update(key,{double(x),-80},frame,start+1ms*ms,start+1ms*ms,{},submit);
    };
    const auto finish=[&](int x,float score=1.f,bool repaired=false,bool missing=false,bool blank=false) {
        CoordinateRecognitionResult r;
        r.sessionId=request.sessionId; r.uiGeneration=request.uiGeneration;
        r.frameId=request.frameId; r.requestId=request.requestId;
        r.capturedAt=request.capturedAt; r.completedAt=request.capturedAt+2ms;
        r.status=CoordinateRecognitionStatus::Ready;
        CoordinateCandidate c;
        c.x=x; c.y=-80; c.z=310; c.hasHeight=!missing; c.modelScore=score;
        if (repaired) c.correction="repaired";
        if (blank) r.status=CoordinateRecognitionStatus::NoCandidate;
        else r.candidates.push_back(c);
        work->Finish(std::move(r));
    };
    Check(!tick(0,1) && work && !request.deadlineScheduled,"preview submission");
    finish(100);
    Check(!tick(18,1) && !tick(99,2) && reader.Stats().submitted==1,"one observation and no early inference");
    Check(!tick(100,3),"await second observation");
    finish(102);
    auto fix=tick(117,3);
    Check(fix && fix->x==102 && fix->at==start+100ms,"direct delivery before SURF tick");
    Check(tick(200,3)->at==start+100ms && reader.Stats().submitted==2,"no duplicate capture");
    tick(210,4); finish(130);
    Check(tick(220,4)->at==start+100ms && reader.Stats().mismatch==1,"reject visual mismatch");
    tick(300,5); finish(104,.79f);
    tick(400,6); finish(105,1,true);
    tick(500,7); finish(106,1,false,true);
    Check(tick(600,8)->at==start+100ms && reader.Stats().invalid==3,"weak, corrected and XY-only do not renew");
    Check(!tick(701,9) && reader.Stats().submitted==7,"bounded in-flight and stale fix");
    auto old=work;
    key.target="next";
    Check(!tick(710,10) && work!=old,"target switch cancels pending");
    old->Finish({});
    finish(100);
    Check(!tick(725,10),"old target cannot confirm");
    ++key.geometry;
    tick(730,11); finish(101);
    Check(!tick(740,11),"geometry reset");
    ++key.session;
    tick(760,12); finish(101);
    Check(!tick(780,12),"session reset");
    ++key.generation;
    tick(800,13); finish(101);
    Check(!tick(820,13),"generation reset");
    ++key.scene;
    tick(850,14); finish(101);
    Check(!tick(860,14),"scene reset");
    tick(950,15); finish(102);
    Check(!tick(1351,16) && reader.Stats().late==1,"slow result not used");
    reader.Stop();
    Check(!anchorReadoutSession.load() && !reader.Active(),"pause releases low-rate readout");

    // 60 Hz presentation, 30 Hz capture and a 4 Hz visual reference.
    // Include motion at 26 m/s, an OCR blank and a stale delivery.
    AnchorReadout moving;
    AnchorPositionGuard guard;
    int visible=0, repeats=0;
    for (int i=0;i<600;++i) {
        auto t=start+std::chrono::microseconds(1000000LL*i/60);
        auto capture=start+std::chrono::microseconds(1000000LL*(i/2)/30);
        auto x=100+int(26.*(i/2)/30);
        auto sample=moving.Update(key,{100.+int(26.*(i/15)/4),-80},1+i/2,capture,t,{},submit);
        if (work && !work->ready.load()) {
            if (i==150) finish(x,1.f,false,false,true);
            else if (i==300) { request.capturedAt-=1s; finish(x); }
            else finish(x);
        }
        if (auto value=guard.Update(sample,t)) {
            ++visible;
            AnchorDrawTrace trace;
            trace.at=t; trace.used=value->at; trace.reason=AnchorDrawTrace::Visible;
            moving.Draw(trace);
            if (i%2==0) ++repeats;
        }
    }
    const auto& stats=moving.Stats();
    Check(stats.submitted==100 && stats.captures==300 && stats.done==100 && stats.drawnNew>=94 &&
          stats.invalid==1 && stats.late==1 &&
          stats.repeated>=unsigned(repeats) && visible>=560,"independent ten hertz and continuity under motion");
    std::cout<<"10 Hz moving replay: "<<moving.Report(start+10s)<<'\n';
    moving.Stop();
    AnchorReadout busy;
    const auto denied=[](CoordinateRecognitionRequest) { return std::shared_ptr<AnchorTicket>{}; };
    Check(!busy.Update(key,{100,-80},1,start,start,{},denied) && busy.Stats().busy==1,"yield while busy");
    NavigationHeight::Fix direct{310,start+1ms,100,-80};
    auto reused=busy.Update(key,{100,-80},2,start+1ms,start+10ms,direct,submit);
    Check(reused && reused->at==direct.at && !busy.Stats().submitted,"reuse a verified ordinary readout");
    busy.Update(key,{100,-80},3,start+120ms,start+120ms,{},submit);
    auto slow=work;
    busy.Update(key,{100,-80},4,start+521ms,start+521ms,{},submit);
    Check(busy.Stats().timedOut==1 && slow!=work && request.frameId==4,"timeout drops old crop and retries latest");
    busy.Stop();
    Check(!tick(1800,31),"resume starts unconfirmed");
    finish(100);
    tick(1900,32); finish(101);
    Check(tick(1910,32).has_value(),"resume with two new samples");
    tick(2000,33); finish(151);
    tick(2100,34); finish(151);
    Check(tick(2110,34)->at==start+1900ms,"two identical bad digits must still pass visual check");
}
#endif

static void CheckRegisteredMotion() {
    using namespace std::chrono_literals;
    using Fix=NavigationHeight::Fix;
    const auto t=NavigationHeight::Clock::now();
    for (const auto cadence:{240ms,270ms,300ms,333ms}) {
        AnchorMotion motion;
        AnchorPositionGuard guard;
        int gaps=0;
        for (int frame=0;frame<660;++frame) {
            const auto elapsed=frame*16667us;
            if (elapsed<60ms) continue;
            const auto fixAt=((elapsed-60ms)/cadence)*cadence;
            const auto capture=(frame/2)*33334us;
            const double x=fixAt.count()*.008;
            Fix raw{210,t+fixAt,12000+x,-4800-x*.5};
            const auto checked=guard.Update(raw,t+elapsed);
            if (!checked && elapsed>1s) ++gaps;
            const double distance=capture.count()*.000008;
            const auto posed=motion.Update(raw,checked,t+capture,t+elapsed,60-distance,17+distance*.5,true);
            if (elapsed>1s) {
                Check(posed && posed->at==raw.at && posed->z==210,"registered walk covers OCR interval without retiming");
                Check(std::abs(posed->x-12000-distance)<.2 && std::abs(posed->y+4800+distance*.5)<.1,
                      "map motion has the right sign and no accumulated drift");
            }
        }
        Check(gaps>0,"raw OCR alone must reproduce moving gaps");
    }
    AnchorMotion motion;
    Fix a{10,t,0,0}, b{11,t+270ms,1,0};
    motion.Update(a,a,t,t,8,8,true);
    motion.Update(b,b,t+270ms,t+270ms,7,8,true);
    for (int i=1;i<=4;i++) motion.Update(b,b,t+270ms+i*50ms,t+270ms+i*50ms,7-.2*i,8,true);
    Check(motion.Update(b,{},t+520ms,t+520ms,6,8,true).has_value(),"measured motion covers a moving gap");
    Check(!motion.Update({}, {}, t+530ms,t+530ms,6,8,true),"absent reading");
    Check(!motion.Update(Fix{45,t+480ms,1,0},{},t+540ms,t+540ms,6,8,true),"rejected Z spike");
    Check(!motion.Update(b,{},t+550ms,t+550ms,60,8,true),"position jump");
    Check(!motion.Update(b,{},t+570ms,t+570ms,60,8,false),"unregistered transform");
    Check(!motion.Update(b,{},t+590ms,t+720ms,60,8,true),"expired capture");
    Check(!motion.Update(b,{},t+720ms,t+720ms,60,8,true),"expired OCR");
}

static void CheckStabilizer() {
    using namespace std::chrono_literals;
    const auto t=NavigationHeight::Clock::now();
    for (double scale:{.5,1.,1.5}) {
        AnchorStabilizer filter;
        auto advance=[&](int index,double x) {
            return filter.Update(x*scale,t+index*16667us,scale)/scale;
        };
        Check(advance(0,1000)==1000,"settle on first measurement");
        for(int i=1;i<60;++i) {
            const double x=advance(i,(i/2)%2 ? 1035 : 965);
            Check(std::abs(x-1000)<16,"reject alternating horizontal corrections");
        }
        Check(advance(70,1000)==1000,"expired filter forgets old momentum");
        double pos=0;
        for(int i=71;i<=90;++i) {
            const double target=1000+(i-70)*20;
            pos=advance(i,target);
            Check(pos<=target && pos>=target-85,"track a sustained pan");
        }
        for(int i=91;i<=112;++i) {
            const double stopped=advance(i,1400);
            Check(stopped>=pos && stopped<=1400,"brake without overshoot");
            pos=stopped;
        }
        Check(pos>1399 && advance(113,1200)<pos,"reverse without coasting");
        Check(advance(114,2100)==2100,"large discontinuity resets horizontal filter");
    }
}

static void CheckLead() {
    using namespace std::chrono_literals;
    AnchorLead lead;
    const auto t=NavigationHeight::Clock::now();
    const AnchorAlignment bridge{t,t+65ms,0.,0.,0.,.25,t,1.5};
    const auto held = bridge.ForHeading(t);
    Check(held.yaw==1.75 && held.ForHeading(t).yaw==1.75,"bridge a held compass exactly once");
    Check(bridge.ForHeading(t+33ms).yaw==.25 && bridge.ForHeading(t+99ms).yaw==.25 &&
          bridge.ForHeading(t-33ms).yaw==.25,"never add old optical yaw to a different compass sample");
    Check(lead.Update(400,t,t,1)==400,"initial position");
    const auto first=lead.Update(430,t+33ms,t+40ms,1);
    const auto middle=lead.Update(430,t+33ms,t+56ms,1);
    Check(first>430 && middle>first && middle<=525,"intermediate presentation");
    Check(lead.Update(410,t+66ms,t+72ms,1)==410,"brake at reversal");
    lead.Update(380,t+99ms,t+103ms,1);
    Check(lead.Update(380,t+132ms,t+140ms,1)==380,"stop without coasting");
    Check(lead.Update(1000,t+166ms,t+175ms,1)==1000,"no lead on discontinuity");
    Check(lead.Update(1040,t+300ms,t+310ms,1)==1040,"reset after gap");
    Check(lead.Update(1080,t+333ms,t+490ms,1)==1080,"no stale lead");
    AnchorPacing pacing;
    Check(!pacing.Fast(false,t,t+4ms) && pacing.Fast(true,t,t+5ms),"only visible anchors request fast rendering");
    pacing.Fast(true,t+30ms,t+54ms);
    pacing.Fast(true,t+60ms,t+84ms);
    Check(!pacing.Fast(true,t+90ms,t+114ms) && !pacing.Fast(true,t+1s,t+1005ms) &&
          pacing.Fast(true,t+3s,t+3005ms),"pressure backs off and recovers");
    Check(!pacing.Fast(true,t+4s,t+4160ms),"single hitch immediately backs off");
}

static void CheckForwardTravel() {
    using namespace std::chrono_literals;
    using Fix=NavigationHeight::Fix;
    const auto t=NavigationHeight::Clock::now();
    const CameraView view{-4,0,74};
    AnchorPositionGuard guard;
    for (int i=0;i<3;++i) {
        Fix f{20,t+i*100ms,5.*i,100};
        Check(!guard.Update(f,f.at,view,90) && !guard.Update(f,f.at+10ms,view,90),
              "duplicates and three samples cannot establish fast travel");
    }
    const Fix fresh{20,t+300ms,15,100};
    const auto next=guard.Update(fresh,t+320ms,view,90);
    Check(guard.ForwardOnly(next),"a fast-only reading cannot seed walking interpolation");
    Check(next && next->at==fresh.at && next->x==15 && next->y==100,
          "continuous 50 m/s without a vehicle instrument, no extrapolation");
    Check(!guard.Update(fresh,t+330ms,view,180) && !guard.Update(fresh,t+340ms,{},90) &&
          !guard.Update(fresh,t+350ms,view) && !guard.Update(fresh,t+360ms,view,NAN),
          "fast travel requires live corroboration and cannot seed ordinary trust");
    for (const Fix bad : {Fix{20,t+400ms,28,100},Fix{20,t+400ms,20,105},
                          Fix{35,t+400ms,20,100},Fix{20,t+620ms,31,100}}) {
        auto copy=guard;
        Check(!copy.Update(bad,bad.at,view,90),"no forward bridge for spikes, turns, height jumps or gaps");
    }
    Check(!guard.Update(fresh,t+501ms,view,90),"travel cannot refresh the observation");
    AnchorPositionGuard mixed;
    for (int i=0;i<4;++i) {
        const Fix f{20,t+i*100ms,i<3 ? 4.*i : 13.,100};
        const auto measured=mixed.Update(f,f.at,view,90);
        if (i>0) Check(measured && measured->at==f.at && mixed.ForwardOnly(measured)==(i==3),
                       "ordinary samples keep their independent path");
    }
    Check(!mixed.Update({},t+301ms,view,180),"no fallback to an older position after fast travel");
    ForwardTravel turn;
    for(int i=0;i<4;++i) {
        const Fix f{20,t+i*100ms,20.,100.-5*i};
        Check(turn.Matches(f,f.at,359)==(i==3),"camera heading wraps at north");
    }
}

static void CheckFlightContinuation() {
    using namespace std::chrono_literals;
    const auto t=NavigationHeight::Clock::now();
    const CameraView flight{-4,0,94,32,0};
    AnchorPositionGuard guard;
    Check(!guard.Update(NavigationHeight::Fix{340,t,0,0},t,flight),"flight needs confirmation");
    Check(guard.Update(NavigationHeight::Fix{340,t+100ms,3,0},t+100ms).has_value(),"flight base");
    auto ground=guard;
    const NavigationHeight::Fix next{340,t+300ms,10,0};
    const auto held=ground.Update(next,t+300ms);
    Check(held && held->at==t+100ms,"ordinary position bound unchanged");
    const auto fresh=guard.Update(next,t+300ms,flight);
    Check(fresh && fresh->at==next.at && fresh->x==10,"aligned fast step at original time");
    auto wrong=guard;
    Check(!wrong.Update(NavigationHeight::Fix{340,t+550ms,10,8},t+550ms,flight),
          "sideways spike cannot borrow flight speed");
    Check(!guard.Update(NavigationHeight::Fix{360,t+550ms,18,0},t+550ms,flight),
          "flight keeps height limit and expiry");
    Check(!guard.Update(NavigationHeight::Fix{340,t+800ms,26,0},t+800ms,flight),
          "no speed bridge across a capture gap");
    const auto project=[](double north,double offset) {
        return ProjectOffset(2560,1440,0,-north,0,{0,0,86,0,0,offset},.6);
    };
    const auto center=project(25,0),nearPoint=project(25,1.15),farPoint=project(80,1.15);
    Check(center && nearPoint && farPoint && center->x==1280. &&
          nearPoint->x>farPoint->x && farPoint->x>center->x && nearPoint->y==center->y &&
          !project(-4,1.15) && !project(10,NAN),"lateral flight offset obeys perspective and visibility");
}

static void CheckWalkingAnchor() {
    using namespace std::chrono_literals;
    const auto t=NavigationHeight::Clock::now();
    AnchorPositionGuard guard;
    auto observe=[&](int ms,double x,double y,int z=344) {
        const auto at=t+std::chrono::milliseconds(ms);
        return guard.Update(NavigationHeight::Fix{z,at,x,y},at);
    };
    Check(!observe(0,1658,-5089) && !observe(50,11658,-5089) && !observe(50,11658,-5089),
          "unconfirmed or duplicate position");
    Check(observe(100,11659,-5089).has_value(),"confirmed walking position");
    auto spike=observe(160,11660,-5080);
    Check(spike && spike->y==-5089 && spike->at==t+100ms,"reject single digit OCR spike");
    auto next=observe(210,11660,-5090);
    Check(next && next->at==t+210ms,"reacquire without trusting spike");
    auto high=observe(280,11660,-5090,354);
    Check(high && high->z==344 && !observe(430,11660,-5090,365),
          "height spike cannot extend hold");
    Check(!observe(1000,11690,-5068) && observe(1050,11690,-5068),"reconfirm after gap");
    const auto narrow=ProjectOffset(2560,1440,12,-42,0,{-7.5,0,68},-3);
    const auto wide=ProjectOffset(2560,1440,12,-42,0,{-7.5,0,74},-3);
    Check(narrow && wide && narrow->x>wide->x && wide->x>1280 &&
          !ProjectOffset(2560,1440,12,-42,0,{-7.5,0,NAN},-3),"calibrated focal length");
}

static void CheckAnchor() {
    using namespace std::chrono_literals;
    const auto t=PitchEstimate::Clock::now();
    PitchEstimate pitch;
    Check(!pitch.Settling(t) && pitch.Travel()==0,"automatic search starts without a reset");
    pitch.Wheel(120);
    Check(pitch.Travel()>0 && !pitch.Read(t),"zoom available during automatic search");
    pitch.Forget();
    pitch.Move(t,-346);
    Check(!pitch.Read(t),"no camera reference until recenter");
    pitch.Recenter(t);
    Check(pitch.Settling(t+1500ms) && !pitch.Settling(t+1600ms),"manual reset pause for automatic search");
    pitch.Move(t+80ms,40);
    Check(!pitch.Read(t+1s) && pitch.Read(t+2s)==-10.,"recenter delay");
    pitch.Move(t+3s,-346);
    Check(std::abs(pitch.Read(t+3s).value()-6.1236)<.001,"slow look up");
    pitch.Move(t+4s,316);
    Check(std::abs(pitch.Read(t+4s).value()+8.602)<.001,"look down");
    pitch.Recenter(t+5s);
    Check(!pitch.Read(t+6s) && pitch.Read(t+7s)==-10.,"clear drift");
    pitch.Move(t+7s,-2500);
    Check(!pitch.Read(t+7s),"stop integrating at extremes");
    pitch.Recenter(t+8s);
    pitch.Forget();
    Check(!pitch.Read(t+11s),"camera invalidated");
    const MarkerElevation level{10060,Q::Near};
    for (auto sz : {cv::Size(1280,720),cv::Size(2560,1440),cv::Size(2560,1600),cv::Size(3440,1440)}) {
        const int w=sz.width,h=sz.height;
        auto project=[&](double east,double south,double heading,double tilt,int z=100) {
            return ProjectAnchor(w,h,east,south,heading,tilt,level,z);
        };
        auto center=project(0,-60,0,0).value();
        Check(std::abs(center.x-w*.5)<.01 && std::abs(center.y-h*.5)<.01 && center.distance==60,"anchor center");
        Check(project(60,0,90,0)->x==w*.5,"east face");
        Check(project(0,-60,359,0)->x>center.x && project(0,-60,1,0)->x<center.x,"cross north");
        Check(project(0,-60,0,10)->y>center.y && project(0,-60,0,-10)->y<center.y,"pan up and down");
        Check(project(0,-60,0,0,97)->y<center.y && project(0,-60,0,0,103)->y>center.y,"same XY different Z");
        Check(!project(0,60,0,0) && !project(60,-60,0,0) && !project(0,-60,0,55),"outside viewport");
        Check(!project(0,-1,0,0) && !project(0,-60,NAN,0),"near or invalid");
        Check(!ProjectAnchor(w,h,0,-60,0,0,level,{}) &&
              !ProjectAnchor(w,h,0,-60,0,0,{0,Q::Conflicting},100),"no height evidence");
    }
}

static void CheckSpatialXYZ() {
    using namespace std::chrono_literals;
    const auto t=PitchEstimate::Clock::now();
    PitchEstimate input;
    input.Wheel(-120);
    Check(!input.View(t),"wheel alone must not establish pitch");
    input.Recenter(t);
    Check(!input.View(t+300ms),"recenter still settling");
    const auto pulled=input.View(t+2s).value();
    input.Wheel(60);
    input.Wheel(60);
    input.Wheel(22*120);
    const auto middle=input.View(t+2s).value();
    Check(pulled.travel==0 && std::abs(middle.travel-23./45)<1e-8,"signed partial wheel");
    input.Recenter(t+3s);
    Check(input.View(t+5s)->travel==middle.travel,"recenter must keep current zoom");
    input.Wheel(25000);
    const auto close=input.View(t+5s).value();
    Check(close.travel==1 && std::abs(close.Arm()-.7)<.001 && close.Lift()>middle.Lift(),"near limit");
    input.Wheel(-120);
    Check(std::abs(input.View(t+5s)->travel-44./45)<1e-8,"reverse immediately after saturation");
    input.Forget();
    Check(!input.View(t+6s),"no camera after losing foreground");
    input.Recenter(t+7s);
    Check(input.View(t+9s)->travel==0,"new reference must not inherit previous zoom");

    ItemDatas item;
    item.itemId="1584545105550589952";
    item.layer.stateId=8;
    item.layer.countryId=5;
    item.nameId="qzx_01";
    const auto height=LookupMarkerElevation(item,{11687,-5083},1);
    Check(!LookupAnchorPosition(item.itemId,LookupMarkerElevation(item,{11687,-5082},1)) &&
          !LookupAnchorPosition(item.itemId,{height.centimeters,Q::Approximate}) &&
          !LookupAnchorPosition(item.itemId,{height.centimeters+1,Q::Near}) &&
          !LookupAnchorPosition(item.itemId+"3",height),"reject unverified XYZ");
#ifdef IMAO_SPATIAL_PREVIEW
    const auto world=LookupAnchorPosition(item.itemId,height);
    Check(world && std::abs(world->x-11687.81375)<.00001 &&
          std::abs(world->y+5083.09156)<.00001 && std::abs(world->z-340.62551)<.00001,"raw entity XYZ");
    NavigationHeight ocr;
    ocr.Observe(1,2,100,t,11676,-5083,342,.99f);
    ocr.Observe(1,2,101,t+150ms,11677,-5083,342,.99f);
    const auto fix=ocr.Read(1,2,t+190ms,11675,-5085);
    Check(fix && fix->x==11677 && fix->y==-5083 && fix->z==342,"one OCR frame, not minimap coordinates");
    auto aim=[&](CameraView view) {
        return ProjectWorldAnchor(2560,1440,73.43,view,item.itemId,height,fix,t+200ms).value();
    };
    const auto a=aim(pulled),b=aim(middle),c=aim(close);
    auto orbit=pulled;
    orbit.pivot=AnchorPivot::Orbit;
    const auto expected=aim(orbit);
    orbit.adjustment={fix->at-100ms,t+160ms,2.,1.,-.75,1.};
    const auto newer=aim(orbit);
    Check(newer.x==expected.x && newer.y==expected.y && newer.distance==expected.distance &&
          std::abs(newer.y-a.y)>10,"new OCR keeps orbit geometry, rejects the old motion");
    orbit.adjustment.sample=fix->at;
    Check(std::abs(aim(orbit).x-expected.x)>1,"a matching fix still uses measured motion");
    const auto cell=orbit.adjustment.Resolve(AnchorPivot::Orbit,-7449,-271,t+180ms,t+200ms);
    const auto zero=orbit.adjustment.Resolve(AnchorPivot::Orbit,0,1.25,t+180ms,t+200ms);
    const auto powered=orbit.adjustment.Resolve(AnchorPivot::Powered,2,-1,t+180ms,t+200ms);
    Check(cell.east==-.45 && cell.south==-.45 && cell.up==-.4 && !cell.yaw &&
          !zero.east && !zero.south && powered.east==.45 && powered.south==-.45 && !powered.up,
          "centering uses current signed integer coordinates and current pivot");
    auto moved=*fix;
    moved.x+=.2;
    orbit.adjustment={};
    const auto fractional=ProjectWorldAnchor(2560,1440,73.43,orbit,item.itemId,height,moved,t+200ms,fix);
    const auto actual=ProjectOffset(2560,1440,world->x-moved.x-.45,world->y-moved.y+.45,73.43,orbit,
                                    world->z-moved.z+.4);
    Check(fractional && actual && fractional->x==actual->x && fractional->y==actual->y,
          "interpolating a readout cannot toggle its cell correction");
    Check(std::abs(a.x-1620)<8 && std::abs(b.x-1690)<8 && std::abs(c.x-1785)<8,
          "surveyed chest projection at far, 23 notches and near");
    Check(a.distance==11 && b.distance==11 && c.distance==11 && a.y<b.y && b.y<c.y &&
          a.y>710 && c.y<790,"zoom moves the dot, not the distance");
    Check(!ProjectWorldAnchor(2560,1440,73.43,close,item.itemId,height,fix,t+800ms) &&
          !ProjectWorldAnchor(2560,1440,73.43,close,item.itemId,height,{},t+200ms) &&
          !ProjectWorldAnchor(2560,1440,73.43,{-10,NAN},item.itemId,height,fix,t+200ms),"stale or incomplete pose");
    std::cout<<"XYZ projected dots: "<<a.x<<","<<a.y<<" "<<b.x<<","<<b.y<<" "<<c.x<<","<<c.y<<'\n';
#else
    Check(!LookupAnchorPosition(item.itemId,height),"preview disabled");
#endif
}

static void Catalog(const std::filesystem::path& root) {
    int total=0, matched=0, usable=0, nearCount=0, chest=0, chestMatched=0, chestUsable=0;
    int anchors=0, chestAnchors=0;
    for (int scene : Scene::sceneIds) {
        std::ifstream in(root/("itemsData_"+Scene::SceneIdToName(scene)+".json"));
        Check(in.good(),"missing scene");
        MarkerCatalog::Json labels;
        auto catalog=MarkerCatalog::Read(in,scene,Scene::Find(scene)->kuroStateId,labels,LookupMarkerElevation);
        for(const auto& group : catalog->groups) for(const auto& item : group.items.itemsDatas) {
            const auto e = item.elevation;
            ++total;
            matched += e.match != Q::Missing;
            usable += e.Usable();
            nearCount += e.match == Q::Near;
            const auto xyz=LookupAnchorPosition(item.itemId,e);
            anchors+=xyz.has_value();
#ifdef IMAO_SPATIAL_PREVIEW
            Check(xyz.has_value()==(e.match==Q::Near),"spatial coverage differs from verified matches");
#endif
            if (item.nameId.starts_with("qzx_") || item.nameId.starts_with("cx_")) {
                chestAnchors+=xyz.has_value();
                ++chest;
                chestMatched += e.match!=Q::Missing;
                chestUsable += e.Usable();
            }
        }
    }
    std::cout<<"points="<<total<<" matched="<<matched<<" usable="<<usable<<" near="<<nearCount
        <<" chests+tides="<<chest<<" matched="<<chestMatched<<" usable="<<chestUsable<<'\n';
    std::cout<<"entities="<<anchors<<" chest+tide entities="<<chestAnchors<<'\n';
}

// Optional offline preview on local gameplay frames. No fixture or personal screenshot is bundled.
struct Raster {
    cv::Mat image;
    static cv::Scalar Color(unsigned rgb) {
        return {double(rgb&255),double((rgb>>8)&255),double(rgb>>16)};
    }
    static cv::Point Pos(Point a) { return {cvRound(a.x*16),cvRound(a.y*16)}; }
    void Line(Point a, Point b,unsigned color,int,float width) {
        cv::line(image,Pos(a),Pos(b),Color(color),cvRound(width),cv::LINE_AA,4);
    }
    void Triangle(Point a, Point b, Point c,unsigned color,int) {
        const cv::Point pts[]{Pos(a),Pos(b),Pos(c)};
        cv::fillConvexPoly(image,pts,3,Color(color),cv::LINE_AA,4);
    }
    float LabelWidth(int meters,float s) const {
        return float(cv::getTextSize(std::to_string(meters)+"m",cv::FONT_HERSHEY_SIMPLEX,.5*s,1,nullptr).width);
    }
    void Label(Point at,int meters,float s,unsigned color,unsigned outline) {
        auto label=std::to_string(meters)+"m";
        const double scale=.5*s;
        int baseline=0;
        auto extent=cv::getTextSize(label,cv::FONT_HERSHEY_SIMPLEX,scale,1,&baseline);
        const cv::Point pos(cvRound(at.x-extent.width/2.),cvRound(at.y+extent.height/2.));
        for(int i : {3,1}) cv::putText(image,label,pos,cv::FONT_HERSHEY_SIMPLEX,scale,
            Color(i==3 ? outline : color),i,cv::LINE_AA);
    }
};

static void PreviewAnchor(const std::string& root, const std::string& path, int index) {
    auto img=cv::imread(path);
    Check(!img.empty(),"missing anchor background");
    const auto observed=CameraHeading(img(hud::MapBox(img.size(),hud::kMinimap)));
    Check(observed.has_value(),"missing minimap fan");
    const auto layout=Place(img.cols,img.rows);
    const double bearing=(*observed+(index%2 ? -10 : 10))*rad;
    const double east=60*std::sin(bearing), south=-60*std::cos(bearing);
    const MarkerElevation point{(index%3-1)*900,Q::Near};
    Raster field{img.clone()};
    const auto anchor=ProjectAnchor(img.cols,img.rows,east,south,*observed,-10,point,0);
    Check(anchor.has_value(),"visible preview");
    PaintAnchor(field,*anchor,layout.scale);
    Check(cv::imwrite(root+"/field"+std::to_string(index)+".png",field.image),"write anchor");
    cv::resize(field.image,field.image,{1280,720},0,0,cv::INTER_AREA);
    Check(cv::imwrite(root+"/small"+std::to_string(index)+".png",field.image),"write scaled anchor");
    cv::Mat grid(3*160,5*200,img.type());
    for (int i=0;i<15;++i) {
        const int x=(i%5+1)*img.cols/6, y=(i/5+1)*img.rows/4;
        Raster crop{img(cv::Rect(x-100,y-80,200,160)).clone()};
        PaintAnchor(crop,{100,107,i%3==0 ? 8 : i%3==1 ? 72 : 1234},layout.scale);
        crop.image.copyTo(grid(cv::Rect(i%5*200,i/5*160,200,160)));
    }
    Check(cv::imwrite(root+"/detail"+std::to_string(index)+".png",grid),"write anchor sizes");
}
static void Preview(const std::string& root, const std::string& path, int index) {
    auto img=cv::imread(path);
    Check(!img.empty(),"missing gameplay image");
    std::cout<<"frame "<<index<<" camera";
    for(int width : {1280,1920,2560}) {
        cv::Mat resized;
        cv::resize(img,resized,{width,cvRound(img.rows*double(width)/img.cols)},0,0,cv::INTER_AREA);
        auto found=CameraHeading(resized(hud::MapBox(resized.size(),hud::kMinimap)));
        std::cout<<" "<<width<<"="<<found.value_or(-1);
    }
    std::cout<<'\n';
    auto layout=Place(img.cols,img.rows);
    const int w=220,h=210;
    cv::Mat grid(h*3,w*5,img.type());
    for(int i=0;i<15;++i) {
        const double yaw = (i%5)*45*rad;
        const double range = i==14?1:32;
        auto cue=Resolve(range*std::sin(yaw),-range*std::cos(yaw),0,{(1-i/5)*3700,Q::Near},0).value();
        const cv::Rect roi(int(layout.center.x)-w/2,int(layout.center.y)-h/2,w,h);
        Raster raster{img(roi).clone()};
        Paint(raster,{{w/2.f,h/2.f},layout.scale},cue);
        raster.image.copyTo(grid(cv::Rect((i%5)*w,(i/5)*h,w,h)));
    }
    Raster frame{img.clone()};
    const double yaw = (index*80+25)*rad;
    auto cue=Resolve(45*std::sin(yaw),-45*std::cos(yaw),0,{(1-index)*5100,Q::Near},0).value();
    if (index<2) {
        // Recreate the two reciprocal views from the field survey.
        const auto camera = CameraHeading(img(hud::MapBox(img.size(),hud::kMinimap)));
        const auto surveyed = index==0 ? Resolve(5,63,camera,{12160,Q::Near},356)
                                       : Resolve(-4,-64,camera,{35524,Q::Near},123);
        if (surveyed) cue = *surveyed;
    }
    Paint(frame,layout,cue);
    cv::resize(frame.image,frame.image,{1440,cvRound(img.rows*1440./img.cols)},0,0,cv::INTER_AREA);
    Check(cv::imwrite(root+"/grid"+std::to_string(index)+".png",grid) &&
        cv::imwrite(root+"/view"+std::to_string(index)+".png",frame.image),"save previews");
}
int main(int argc,char** argv) try {
    CheckProjectionGeometry();
    CheckDirectionModes();
    CheckSphere();
    CheckDart();
    CheckDartVisibility();
    CheckRearAndVertical();
    CheckFlightView();
    CheckArrowBearing();
    CheckFloatingArrow();
    CheckAttitude();
    CheckVerticalBlend();
    CheckVerticalIndicator();
    CheckCompactGlobe();
    CheckGlobeMotion();
    CheckAnchorOnlyAcquisition();
    CheckHeight();
    CheckDirection();
    CheckAnchor();
    CheckWalkingAnchor();
    CheckFlightContinuation();
    CheckForwardTravel();
    CheckRegisteredMotion();
    CheckLead();
    CheckStabilizer();
    CheckAnchorCadence();
#ifdef IMAO_SPATIAL_PREVIEW
    CheckIndependentReadout();
#endif
    CheckSpatialXYZ();
    if (argc>=4 && std::string(argv[1])=="--anchor")
        for(int i=3;i<argc;++i) PreviewAnchor(argv[2],argv[i],i-3);
    if (argc==3 && std::string(argv[1])=="--catalog") Catalog(argv[2]);
    if (argc>=4 && std::string(argv[1])=="--render")
        for(int i=3;i<argc;++i) Preview(argv[2],argv[i],i-3);
    std::cout<<"Direction tests passed\n";
    return 0;
} catch(const std::exception& e) {
    std::cerr<<"FAIL "<<e.what()<<'\n';
    return 1;
}
