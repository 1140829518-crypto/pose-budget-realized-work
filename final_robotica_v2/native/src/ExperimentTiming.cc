#include "ExperimentTiming.h"

#include <array>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <vector>

namespace ORB_SLAM2
{
namespace
{
typedef std::array<double, static_cast<std::size_t>(TimingComponent::Count)> TimingRow;
typedef std::array<std::size_t, static_cast<std::size_t>(TimingComponent::Count)> CountRow;

std::mutex gTimingMutex;
std::vector<TimingRow> gFrameTimings;
std::vector<CountRow> gFrameCalls;
std::vector<CountRow> gFrameEvents;
std::size_t gCurrentFrame = 0;
std::size_t gWarmupFrames = 30;

const char *ComponentName(TimingComponent component)
{
    switch(component)
    {
    case TimingComponent::TrackingTotal: return "tracking_total";
    case TimingComponent::SemanticDetection: return "semantic_detection";
    case TimingComponent::TemporalEvidenceUpdate: return "temporal_evidence_update";
    case TimingComponent::ObjectDynamicAdapter: return "objectdynamic_adapter";
    case TimingComponent::DynamicMapFilter: return "dynamic_map_filter";
    case TimingComponent::BeliefUpdate: return "belief_update";
    case TimingComponent::GeometryProtection: return "geometry_protection";
    case TimingComponent::PoseOptimization: return "pose_optimization";
    case TimingComponent::EndToEndFrame: return "end_to_end_frame";
    case TimingComponent::SolverCore: return "solver_core";
    default: return "unknown";
    }
}
}

void ExperimentTiming::Reset(std::size_t frameCount, std::size_t warmupFrames)
{
    std::lock_guard<std::mutex> lock(gTimingMutex);
    TimingRow empty;
    empty.fill(0.0);
    gFrameTimings.assign(frameCount, empty);
    CountRow emptyCounts;
    emptyCounts.fill(0);
    gFrameCalls.assign(frameCount, emptyCounts);
    gFrameEvents.assign(frameCount, emptyCounts);
    gCurrentFrame = 0;
    gWarmupFrames = warmupFrames;
}

void ExperimentTiming::SetCurrentFrame(std::size_t frameIndex)
{
    std::lock_guard<std::mutex> lock(gTimingMutex);
    gCurrentFrame = frameIndex;
}

void ExperimentTiming::Add(TimingComponent component, double seconds)
{
    AddAggregate(component, seconds, 0, 0);
}

void ExperimentTiming::AddAggregate(TimingComponent component, double seconds,
                                    std::size_t calls, std::size_t events)
{
    std::lock_guard<std::mutex> lock(gTimingMutex);
    if(gCurrentFrame >= gFrameTimings.size())
        return;
    const std::size_t index = static_cast<std::size_t>(component);
    gFrameTimings[gCurrentFrame][index] += seconds;
    gFrameCalls[gCurrentFrame][index] += calls;
    gFrameEvents[gCurrentFrame][index] += events;
}

bool ExperimentTiming::WriteReports(const std::string &outputDirectory)
{
    std::ofstream perFrame((outputDirectory + "/runtime_breakdown.csv").c_str());
    std::ofstream summary((outputDirectory + "/runtime_summary.csv").c_str());
    if(!perFrame || !summary) return false;
    return WriteReports(perFrame,summary);
}

bool ExperimentTiming::WriteReports(std::ostream &perFrame,std::ostream &summary)
{
    std::lock_guard<std::mutex> lock(gTimingMutex);

    perFrame << "frame_index,in_steady_state";
    for(std::size_t component = 0;
        component < static_cast<std::size_t>(TimingComponent::Count); ++component)
    {
        const char *name = ComponentName(static_cast<TimingComponent>(component));
        perFrame << ',' << name << "_seconds," << name << "_calls," << name << "_events";
    }
    perFrame << '\n' << std::setprecision(12);
    for(std::size_t frame = 0; frame < gFrameTimings.size(); ++frame)
    {
        perFrame << frame << ',' << (frame >= gWarmupFrames ? 1 : 0);
        for(std::size_t component = 0;
            component < static_cast<std::size_t>(TimingComponent::Count); ++component)
            perFrame << ',' << gFrameTimings[frame][component]
                     << ',' << gFrameCalls[frame][component]
                     << ',' << gFrameEvents[frame][component];
        perFrame << '\n';
    }

    summary << "component,count_all,total_seconds_all,mean_seconds_all,"
               "count_steady,total_seconds_steady,mean_seconds_steady,fps_steady\n";
    summary << std::setprecision(12);
    for(std::size_t component = 0;
        component < static_cast<std::size_t>(TimingComponent::Count); ++component)
    {
        double totalAll = 0.0;
        double totalSteady = 0.0;
        for(std::size_t frame = 0; frame < gFrameTimings.size(); ++frame)
        {
            totalAll += gFrameTimings[frame][component];
            if(frame >= gWarmupFrames)
                totalSteady += gFrameTimings[frame][component];
        }
        const std::size_t countAll = gFrameTimings.size();
        const std::size_t countSteady = countAll > gWarmupFrames
                                      ? countAll - gWarmupFrames : 0;
        const double meanAll = countAll ? totalAll / countAll : 0.0;
        const double meanSteady = countSteady ? totalSteady / countSteady : 0.0;
        const double fpsSteady = meanSteady > 0.0
                               ? 1.0 / meanSteady
                               : std::numeric_limits<double>::quiet_NaN();
        summary << ComponentName(static_cast<TimingComponent>(component)) << ','
                << countAll << ',' << totalAll << ',' << meanAll << ','
                << countSteady << ',' << totalSteady << ',' << meanSteady << ','
                << fpsSteady << '\n';
    }
    perFrame.flush(); summary.flush();
    return perFrame.good() && summary.good();
}

} // namespace ORB_SLAM2
