#ifndef V5_MOTION_STATE_H
#define V5_MOTION_STATE_H
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>
namespace ORB_SLAM2 { namespace V5Motion {
struct Evidence { std::uint64_t evidence_id,frame_id,track_id,lineage_id,object_id; int class_id,evidence_group,depth_group; double timestamp,residual,reliability; bool available; std::string abstain_reason; Evidence(); };
struct FeatureState { std::uint64_t track_id,lineage_id,last_frame_id,last_evidence_id; double experimental_score,reliability,last_observation_timestamp,last_decay_timestamp; std::size_t missing_frames; bool updated,last_evidence_available; std::string time_status,last_abstain_reason; FeatureState(); };
struct ObjectState { std::uint64_t lineage_id,object_id,last_frame_id,last_identity_conflict_frame; int class_id; double experimental_score,reliability,association_reliability,next_frame_prior,last_observation_timestamp,last_decay_timestamp; std::size_t missing_frames,unique_feature_tracks,effective_evidence_groups; double coverage,common_mode_reliability,background_mad,camera_motion_risk,depth_group_coverage; std::string lifecycle,time_status; bool updated; ObjectState(); };
struct FrameReliabilityContext { std::size_t background_reference_count; double background_mad,camera_motion_risk,common_mode_reliability; FrameReliabilityContext(); };
struct LineageVote { std::uint64_t lineage_id; int class_id; double x_norm,y_norm; LineageVote(std::uint64_t id=0,int cls=-1,double x=0.0,double y=0.0):lineage_id(id),class_id(cls),x_norm(x),y_norm(y){} };
struct Consumption { std::uint64_t evidence_id,frame_id,track_id,lineage_id; std::string consumer; bool accepted; std::size_t consume_count; std::string reason; };
struct LineageEvent { std::uint64_t frame_id,lineage_id,previous_object_id,current_object_id; double timestamp,reliability; std::string event; std::size_t votes,total_votes,spatial_groups,probation_count; };
class StateEngine {
public:
 StateEngine(); std::uint64_t NewTrackId();
 std::uint64_t ResolveLineage(std::uint64_t,double,std::uint64_t,int,const std::vector<LineageVote>&,double*);
 bool ConsumeFeatureEvidence(const Evidence&);
 void FinalizeFrame(std::uint64_t,double,const std::map<std::uint64_t,std::size_t>&,const std::map<std::uint64_t,std::size_t>&,const std::map<std::uint64_t,std::set<int> >&,const std::map<std::uint64_t,std::set<int> >&,const FrameReliabilityContext&);
 static double DecayValue(double,double,double);
 const std::map<std::uint64_t,FeatureState>& FeatureStates()const; const std::map<std::uint64_t,ObjectState>& ObjectStates()const; const std::vector<Consumption>& Ledger()const; const std::vector<LineageEvent>& LineageEvents()const; std::size_t DuplicateRejectCount()const;
private:
 struct Increment {std::uint64_t track_id;double value;int group,depth_group;};
 struct PendingReassociation {std::uint64_t target_lineage,provisional_lineage,last_frame_id;std::size_t confirmations;};
 static double Clamp(double,double,double); static double SafeDelta(double,double,double,std::string*); static double EvidenceIncrement(double,double); std::uint64_t NewLineageId();
 void AddLineageEvent(std::uint64_t,double,std::uint64_t,std::uint64_t,std::uint64_t,const std::string&,double,std::size_t,std::size_t,std::size_t,std::size_t);
 std::uint64_t next_track_id_,next_lineage_id_; std::map<std::uint64_t,FeatureState> features_; std::map<std::uint64_t,ObjectState> objects_; std::map<std::uint64_t,std::uint64_t> object_to_lineage_; std::map<std::uint64_t,PendingReassociation> pending_; std::map<std::uint64_t,std::uint64_t> last_conflict_frame_; std::map<std::uint64_t,std::vector<Increment> > frame_object_increments_; std::set<std::uint64_t> feature_consumed_; std::vector<Consumption> ledger_; std::vector<LineageEvent> lineage_events_; std::size_t duplicate_reject_count_;
};
} }
#endif
