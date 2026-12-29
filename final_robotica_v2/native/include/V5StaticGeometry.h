#ifndef V5_STATIC_GEOMETRY_H
#define V5_STATIC_GEOMETRY_H

#include <cstddef>
#include <cstdint>
#include <string>

namespace ORB_SLAM2 { namespace V5D0 {

enum CandidateKind
{
    POTENTIAL_STATIC,
    ABSTAIN_INSUFFICIENT,
    RELIABLE_MOTION_OBSERVED,
    REJECT_IDENTITY_OR_DEPTH_RISK
};

struct CandidateInput
{
    std::uint64_t decision_frame_id;
    std::uint64_t state_source_frame_id;
    std::uint64_t geometry_source_frame_id;
    std::size_t historical_geometry_observations;
    double historical_reprojection_median;
    double historical_world_delta_median;
    double feature_score;
    double object_score;
    double feature_reliability;
    double object_reliability;
    double common_mode_reliability;
    double object_association_reliability;
    bool feature_state_exists;
    bool object_state_exists;
    bool evidence_available;
    bool lineage_stable;
    bool probation;
    bool recent_identity_conflict;
    bool current_depth_valid;
    bool current_depth_boundary;
    bool current_match_reliable;
    CandidateInput();
};

struct CandidateResult
{
    CandidateKind kind;
    std::string reason;
    bool causal;
    bool uses_current_geometry;
    CandidateResult();
};

CandidateResult EvaluateHistoricalCandidate(const CandidateInput &input);
const char *CandidateKindName(CandidateKind kind);

} } // namespace ORB_SLAM2::V5D0
#endif
