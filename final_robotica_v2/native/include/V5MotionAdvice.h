#ifndef V5_MOTION_ADVICE_H
#define V5_MOTION_ADVICE_H

#include <cstdint>
#include <cstddef>
#include <string>

namespace ORB_SLAM2 { namespace V5Motion {

enum AdviceKind { NO_ADVICE=0, AUDIT_SOFT_DOWNWEIGHT=1, AUDIT_HIGH_RISK=2 };
enum OptimizerEdgeStatus { EDGE_UNVERIFIED=0, EDGE_CREATED=1, EDGE_CONTRIBUTED=2 };

struct AdviceInput {
    std::uint64_t decision_frame_id, source_state_frame_id;
    std::uint64_t map_point_id, feature_track_id, lineage_id, evidence_id;
    bool map_point_exists, valid_tracking_measurement, unique_binding;
    bool pre_opt_measurement_candidate;
    OptimizerEdgeStatus edge_status;
    bool v4_outlier, feature_state_exists, object_state_exists;
    bool reliable_background_context;
    bool evidence_available, lineage_stable, probation, recent_identity_conflict;
    bool timestamp_valid;
    std::size_t feature_missing_frames, object_missing_frames;
    double feature_score, object_score;
    double feature_reliability, object_reliability, common_mode_reliability;
    std::size_t effective_evidence_groups;
    double depth_group_coverage;
    std::string identity_source, context_source;
    AdviceInput();
};

struct AdviceResult {
    AdviceKind kind;
    double proposed_multiplier;
    bool abstain, optimizer_edge_rejected, causal;
    std::string reason;
    AdviceResult();
};

// Pure audit function. Thresholds are deliberately conservative and
// experimental; the returned multiplier is never applied to an optimizer.
AdviceResult EvaluateAdvice(const AdviceInput &input);
AdviceResult EvaluatePreOptAdvice(const AdviceInput &input);
AdviceResult VerifyPostOptAdvice(const AdviceInput &input,
                                 const AdviceResult &pre_opt_result);
const char *AdviceKindName(AdviceKind kind);
const char *OptimizerEdgeStatusName(OptimizerEdgeStatus status);
bool IsCausalMapPointIdentity(std::uint64_t decision_frame_id,
                              const std::string &current_source,
                              std::uint64_t history_frame_id,
                              const std::string &history_source,
                              std::uint64_t history_track_id,
                              bool historical_state_exists);
bool IsUniqueResolvedBinding(std::uint64_t map_point_id,
                             std::size_t map_point_multiplicity,
                             std::uint64_t resolved_track_id,
                             std::size_t resolved_track_multiplicity);

} }
#endif
