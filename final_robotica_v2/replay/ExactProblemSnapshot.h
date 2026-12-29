#ifndef BSRW_EXACT_PROBLEM_SNAPSHOT_H
#define BSRW_EXACT_PROBLEM_SNAPSHOT_H
// Diagnostic-only, native g2o objects, no new residual or solver implementation.
#include <sstream>
#include <iomanip>
#include <locale>
#include <vector>
#include <algorithm>
#include <set>
#include <stdexcept>
#include <cstring>
#include <cstdint>
#include "Thirdparty/g2o/g2o/core/sparse_optimizer.h"
#include "Thirdparty/g2o/g2o/core/hyper_graph_action.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.h"
#include "Thirdparty/g2o/g2o/core/robust_kernel_impl.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
namespace ExactPO {
inline void value(std::ostream& s,double d){ std::uint64_t u;std::memcpy(&u,&d,8);s<<u<<' '; }
inline double value(std::istream& s){ std::uint64_t u;if(!(s>>u))throw std::runtime_error("truncated scalar");double d;std::memcpy(&d,&u,8);return d; }
inline void pose(std::ostream& s,const g2o::SE3Quat& p){for(int i=0;i<4;++i)value(s,p.rotation().coeffs()[i]);for(int i=0;i<3;++i)value(s,p.translation()[i]);}
inline g2o::SE3Quat pose(std::istream& s){Eigen::Quaterniond q;Eigen::Vector3d t;for(int i=0;i<4;++i)q.coeffs()[i]=value(s);for(int i=0;i<3;++i)t[i]=value(s);g2o::SE3Quat p;p.setRotation(q);p.setTranslation(t);return p;} // setters avoid re-normalising frozen quaternion
struct EdgeRef {g2o::OptimizableGraph::Edge* e;size_t slot;unsigned long map;int dim;};
inline std::vector<EdgeRef> refs(const std::vector<g2o::EdgeSE3ProjectXYZOnlyPose*>& m,const std::vector<size_t>& mi,const std::vector<unsigned long>& mm,const std::vector<g2o::EdgeStereoSE3ProjectXYZOnlyPose*>& s,const std::vector<size_t>& si,const std::vector<unsigned long>& sm){
 std::vector<EdgeRef> r;for(size_t i=0;i<m.size();++i)r.push_back({m[i],mi.at(i),mm.at(i),2});for(size_t i=0;i<s.size();++i)r.push_back({s[i],si.at(i),sm.at(i),3});
 std::sort(r.begin(),r.end(),[](const EdgeRef&a,const EdgeRef&b){return a.e->internalId()<b.e->internalId();});return r;
}
inline void graph(std::ostream& o,const std::vector<EdgeRef>& r,const std::vector<bool>& out){
 o<<"GRAPH "<<r.size()<<'\n';
 for(const auto& a:r){
  o<<a.dim<<' '<<a.e->internalId()<<' '<<a.slot<<' '<<a.map<<' '<<a.e->level()<<' '<<int(out.at(a.slot))<<' ';
  auto* k=a.e->robustKernel();if(k&&!dynamic_cast<g2o::RobustKernelHuber*>(k))throw std::runtime_error("unsupported kernel");o<<int(k!=nullptr)<<' ';value(o,k?k->delta():0);
  if(a.dim==2){auto* e=static_cast<g2o::EdgeSE3ProjectXYZOnlyPose*>(a.e);for(int j=0;j<3;++j)value(o,e->Xw[j]);value(o,e->fx);value(o,e->fy);value(o,e->cx);value(o,e->cy);for(int j=0;j<2;++j)value(o,e->measurement()[j]);for(int i=0;i<2;++i)for(int j=0;j<2;++j)value(o,e->information()(i,j));}
  else{auto* e=static_cast<g2o::EdgeStereoSE3ProjectXYZOnlyPose*>(a.e);for(int j=0;j<3;++j)value(o,e->Xw[j]);value(o,e->fx);value(o,e->fy);value(o,e->cx);value(o,e->cy);value(o,e->bf);for(int j=0;j<3;++j)value(o,e->measurement()[j]);for(int i=0;i<3;++i)for(int j=0;j<3;++j)value(o,e->information()(i,j));}
  // Initial native error caches may be uninitialised: NEVER read them here.
  o<<'\n';
 }
}
class Events:public g2o::HyperGraphAction {
 public: std::ostringstream text;size_t n=0;unsigned long trials=0;bool post;g2o::VertexSE3Expmap* v;
 Events(bool p,g2o::VertexSE3Expmap* x):post(p),v(x){text.imbue(std::locale::classic());}
 g2o::HyperGraphAction* operator()(const g2o::HyperGraph* graph,g2o::HyperGraphAction::Parameters* x) override{
  auto* p=dynamic_cast<g2o::HyperGraphAction::ParametersIteration*>(x);if(!p||n>=10)throw std::runtime_error("event bound");text<<(post?"POST ":"PRE ")<<p->iteration<<' ';pose(text,v->estimate());
  if(post){auto* o=dynamic_cast<const g2o::SparseOptimizer*>(graph);auto* lm=o?dynamic_cast<g2o::OptimizationAlgorithmLevenberg*>(const_cast<g2o::SparseOptimizer*>(o)->solver()):nullptr;if(!lm)throw std::runtime_error("oracle solver type");int q=lm->levenbergIteration();if(q<0||q>10)throw std::runtime_error("oracle trial bound");trials+=q;text<<"NATIVE_TRIALS "<<q<<" NATIVE_STOP "<<int(lm->lastTerminationReason());}
  text<<'\n';++n;return this;
 }
 void reset(){n=0;trials=0;text.str("");text.clear();}
};
inline bool selected(unsigned long frame){static std::set<unsigned long> done;const bool wanted=frame==1||frame==10||frame==20||frame==30||frame==40||frame==50||frame==60||frame==70;return wanted&&done.insert(frame).second;}
class Capture {
 public: bool enabled;std::ostringstream text;std::vector<EdgeRef> edges;Events pre,post;g2o::SparseOptimizer& opt;g2o::VertexSE3Expmap* v;
 Capture(bool on,unsigned long frame,std::uint64_t call,const char* source,g2o::SparseOptimizer& o,g2o::VertexSE3Expmap* vertex,const std::vector<EdgeRef>& e,const std::vector<bool>& out):enabled(on),edges(e),pre(false,vertex),post(true,vertex),opt(o),v(vertex){
  if(!enabled)return;if(e.size()>2000||out.size()>10000)throw std::runtime_error("snapshot bound");text.imbue(std::locale::classic());text<<"EXACT_PO_V1 "<<frame<<' '<<call<<' '<<source<<' '<<out.size()<<'\n';text<<"INITIAL ";pose(text,v->estimate());text<<'\n';
  auto* lm=dynamic_cast<g2o::OptimizationAlgorithmLevenberg*>(opt.solver());if(!lm||opt.forceStopFlag()!=nullptr||opt.computeBatchStatistics())throw std::runtime_error("unsupported solver settings");
  text<<"SOLVER_PARAMS Dense_BlockSolver_6_3 online_false "<<lm->maxTrialsAfterFailure()<<' ';value(text,lm->userLambdaInit());text<<'\n';graph(text,edges,out);text<<"INITIAL_OUTLIERS ";for(bool x:out)text<<int(x);text<<'\n';opt.addPreIterationAction(&pre);opt.addPostIterationAction(&post);
 }
 ~Capture(){if(enabled){opt.removePreIterationAction(&pre);opt.removePostIterationAction(&post);}}
 void before(int round,int budget,bool init,const std::vector<bool>& out){if(!enabled)return;pre.reset();post.reset();text<<"ROUND "<<round<<' '<<budget<<' '<<int(init)<<'\n';text<<"BEFORE ";pose(text,v->estimate());text<<'\n';text<<"ACTIVE "<<opt.activeEdges().size()<<' ';for(auto* e:opt.activeEdges())text<<e->internalId()<<' ';text<<'\n';for(const auto& a:edges)text<<"STATE "<<a.e->internalId()<<' '<<a.e->level()<<' '<<int(out.at(a.slot))<<' '<<int(a.e->robustKernel()!=nullptr)<<'\n';}
 void solved(int result,g2o::OptimizationAlgorithmLevenberg* lm){if(!enabled)return;text<<pre.text.str()<<post.text.str();text<<"SOLVED "<<result<<' '<<int(lm->lastTerminationReason())<<' '<<pre.n<<' '<<post.n<<' ';pose(text,v->estimate());text<<'\n';}
 void after(const std::vector<bool>& out){if(!enabled)return;for(const auto& a:edges){text<<"AFTER "<<a.e->internalId()<<' '<<a.e->level()<<' '<<int(out.at(a.slot))<<' '<<int(a.e->robustKernel()!=nullptr)<<' ';value(text,a.e->chi2());for(int j=0;j<a.dim;++j)value(text,a.e->errorData()[j]);text<<'\n';}if(text.tellp()>4*1024*1024)throw std::runtime_error("snapshot output bound");}
 std::string finish(const std::vector<bool>& out){if(!enabled)return "";text<<"FINAL ";pose(text,v->estimate());text<<'\n';text<<"OUTLIERS ";for(bool x:out)text<<int(x);text<<"\nEND\n";return text.str();}
};
}
#endif
