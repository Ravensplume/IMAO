#pragma once
#include "../../Runtime/FrameState.h"
#include "../../Runtime/DirectionMode.h"
#include "../../Runtime/GlobeMotion.h"
#include "SphereGlyph.h"
#include "../../Runtime/SpatialAnchor.h"
#include "../../Runtime/AnchorMotion.h"

namespace DirectionHud {
struct AnchorDrawTrace;
struct Layout;
class Indicator {
public:
    bool Draw(const OverlayFrame& frame, const CapturedFrame& capture, const OverlayScreenTransform& motion,
              std::optional<CameraView> camera, const std::optional<NavigationHeight::Fix>& player,
              Mode mode, const Layout& layout, AnchorDrawTrace& trace);
private:
    using Clock = std::chrono::steady_clock;
    RouteContinuity routeTrack;
    std::uint64_t cameraFrame = 0;
    Clock::time_point cameraAt{}, anchorAt{}, arrowAt{};
    std::optional<double> heading;
    Cue previous{};
    Attitude::VerticalFade verticalFade;
    Attitude::SphereHeading sphereHeading;
    Attitude::GlobeMotion globeMotion;
    Attitude::GlobeBank globeBank;
    Clock::time_point fadeAt{};
    std::optional<cv::Point2d> lastAnchor;
    AnchorPositionGuard guard;
    AnchorMotion movement;
    AnchorLead lead;
    AnchorStabilizer horizontal;
};
}
