#ifndef V5_MOTION_SHADOW_H
#define V5_MOTION_SHADOW_H

#include "Frame.h"
#include "V5MotionState.h"
#include "V5MotionAdvice.h"
#include "V5StaticGeometry.h"
#ifndef ENABLE_OBJECT_DYNAMIC_SHADOW_MODE
#define ENABLE_OBJECT_DYNAMIC_SHADOW_MODE 1
#endif

#include <fstream>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>


namespace ORB_SLAM2
{

namespace V5ShadowMatching
{
inline int HammingDistance(const cv::Mat &first, const cv::Mat &second)
{
    if(first.empty() || second.empty() || first.cols != second.cols
       || first.type() != CV_8U || second.type() != CV_8U)
        return 257;
    return static_cast<int>(cv::norm(first, second, cv::NORM_HAMMING));
}

inline bool PassRatio(const int best, const int second,
                      const int maximum = 64, const double ratio = 0.75)
{
    return best <= maximum && second < 257
        && static_cast<double>(best) < ratio * static_cast<double>(second);
}
} // namespace V5ShadowMatching

namespace V5D3C
{
inline bool StrictHistorical(const std::uint64_t decision,
                             const std::uint64_t state,
                             const std::uint64_t geometry)
{
    return state > 0 && state < decision && geometry < decision;
}

inline const char *EligibilityReason(
    const bool poseValid, const bool mutual, const bool predictionValid,
    const int best, const double ratio, const bool stateCausal,
    const bool geometryCausal, const bool identityStable,
    const bool depthSafe, const double featureReliability,
    const double objectReliability, const double commonReliability)
{
    if(!poseValid) return "PREOPT_POSE_UNAVAILABLE";
    if(!mutual || !predictionValid || best > 50 || ratio > 0.70)
        return "MATCH_AMBIGUOUS_OR_NONMUTUAL";
    if(!stateCausal) return "HISTORICAL_STATE_MISSING_OR_NONCAUSAL";
    if(!geometryCausal) return "HISTORICAL_REFERENCE_MISSING_OR_NONCAUSAL";
    if(!identityStable) return "LINEAGE_CONFLICT_OR_PROBATION";
    if(!depthSafe) return "DEPTH_MISSING_OR_BOUNDARY";
    if(featureReliability < 0.20 || objectReliability < 0.20
       || commonReliability < 0.20)
        return "RELIABILITY_INSUFFICIENT";
    return "PREOPT_PERSON_CANDIDATE";
}
} // namespace V5D3C

namespace V5D3D
{
inline bool HistoricalConsistency(const std::size_t count,
                                  const double worldMad,
                                  const double worldMaximum)
{
    return count >= 3 && std::isfinite(worldMad) && std::isfinite(worldMaximum)
        && worldMad <= 0.03 && worldMaximum <= 0.08;
}

inline double PreOptDepthTolerance(const double predictedDepth)
{
    return std::max(0.12,0.08*predictedDepth);
}

inline bool PreOptDepthSafe(const double predictedDepth,const double measuredDepth)
{
    return predictedDepth > 0.0 && measuredDepth > 0.0
        && std::isfinite(predictedDepth) && std::isfinite(measuredDepth)
        && std::fabs(predictedDepth-measuredDepth)<=PreOptDepthTolerance(predictedDepth);
}
} // namespace V5D3D


} // namespace ORB_SLAM2
#endif
