#ifndef ORB_SLAM2_RWBC_SHADOW_H
#define ORB_SLAM2_RWBC_SHADOW_H

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace ORB_SLAM2
{

static const std::size_t kRWBCShadowDefaultRecordCapacity=65536;
static const std::size_t kRWBCShadowResidualScratchCapacity=8192;

struct RWBCResidualStatistics
{
    int count;
    double mean;
    double standardDeviation;
    double minimum;
    double q25;
    double median;
    double q75;
    double maximum;
    double robustSum;
    RWBCResidualStatistics();
};

struct RWBCShadowRoundInput
{
    int round;
    int actualRequestedBudget;
    int graphEdges;
    int activeEdges;
    int activeVertices;
    int hessianDimension;
    int hessianUpperTriangleEntries;
    int initialCorrespondences;
    int initialPreActiveEdges;
    int initialPreBadEdges;
    double initialPreBadRatio;
    RWBCResidualStatistics residuals;
    bool previousRoundAvailable;
    int previousOuterStarted;
    int previousOuterCompleted;
    int previousLmTrials;
    int previousAcceptedTrials;
    int previousRejectedTrials;
    int previousLinearSolves;
    double previousDamping;
    double previousObjectiveReduction;
    double previousPoseUpdateNorm;
    double previousSolverCoreMs;
    RWBCShadowRoundInput();
};

struct RWBCShadowRoundOutput
{
    int actualOuterStarted;
    int actualOuterCompleted;
    int lmTrials;
    int acceptedTrials;
    int rejectedTrials;
    int linearSolveAttempts;
    int linearSolveSuccesses;
    int linearSolveFailures;
    int residualSweeps;
    std::size_t residualEdgeEvaluations;
    int jacobianBuilds;
    std::size_t jacobianEdgeEvaluations;
    double terminalDamping;
    double objectiveReduction;
    double poseUpdateNorm;
    double solverCoreMs;
    const char *sparseStopReason;
    const char *lmStopReason;
    RWBCShadowRoundOutput();
};

struct RWBCShadowSuggestion
{
    int suggestedBudget;
    double predictedOuterIterations;
    const char *modelName;
    const char *featureSet;
    const char *status;
    RWBCShadowSuggestion();
};

struct RWBCShadowTelemetryStatus
{
    bool enabled;
    bool prepared;
    bool overflow;
    bool residualScratchOverflow;
    bool environmentMismatch;
    bool dumpAttempted;
    bool dumpSucceeded;
    std::size_t capacity;
    std::size_t attemptedRecords;
    std::size_t storedRecords;
    double dumpMilliseconds;
};

/** Allocate/validate everything before Tracking enters the hot path. */
bool PrepareRWBCShadowTelemetry(
    std::size_t recordCapacity=kRWBCShadowDefaultRecordCapacity);

/** Serialize the fixed POD store only after Tracking has stopped. */
bool DumpRWBCShadowTelemetry();
RWBCShadowTelemetryStatus GetRWBCShadowTelemetryStatus();
std::size_t RWBCShadowPODRecordSizeBytes();

class RWBCShadowInvocation
{
public:
    RWBCShadowInvocation(unsigned long frameId, std::uint64_t invocationId,
                         const char *callSource);
    ~RWBCShadowInvocation();

    bool enabled() const { return enabled_; }
    RWBCShadowSuggestion BeginRound(const RWBCShadowRoundInput &input,
                                    double featureCollectionMs);
    void EndRound(int round, const RWBCShadowRoundOutput &output,
                  double diagnosticsOverheadMs);

    double *residualScratch() { return residualScratch_.data(); }
    std::size_t residualScratchCapacity() const {
        return residualScratch_.size();
    }
    void markResidualScratchOverflow();

private:
    struct RoundRecord
    {
        bool begun;
        bool ended;
        RWBCShadowRoundInput input;
        RWBCShadowRoundOutput output;
        RWBCShadowSuggestion suggestion;
        double featureCollectionMs;
        double decisionMs;
        double diagnosticsOverheadMs;
        RoundRecord();
    };

    RWBCShadowSuggestion Suggest(const RWBCShadowRoundInput &input) const;
    bool Store(double completePoseOptimizationMs);

    bool enabled_;
    unsigned long frameId_;
    std::uint64_t invocationId_;
    char callSource_[64];
    std::chrono::steady_clock::time_point start_;
    std::array<RoundRecord,4> rounds_;
    std::array<double,kRWBCShadowResidualScratchCapacity> residualScratch_;
};

} // namespace ORB_SLAM2

#endif
