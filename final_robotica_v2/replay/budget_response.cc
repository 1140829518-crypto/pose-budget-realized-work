#include "ExactProblemSnapshot.h"
#include "Thirdparty/g2o/g2o/core/block_solver.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_dense.h"
#include <fstream>
#include <iostream>
#include <chrono>
#include <iterator>
// Evaluate on new native edges only, never touching solver error caches.
static double clonedObjective(const std::vector<ExactPO::EdgeRef>& refs,const g2o::SE3Quat& pose){
 g2o::VertexSE3Expmap v;v.setEstimate(pose);double total=0;
 for(const auto&a:refs){if(a.e->level()!=0)continue;double c;
  if(a.dim==2){auto* old=static_cast<g2o::EdgeSE3ProjectXYZOnlyPose*>(a.e);g2o::EdgeSE3ProjectXYZOnlyPose e;e.setVertex(0,&v);e.Xw=old->Xw;e.fx=old->fx;e.fy=old->fy;e.cx=old->cx;e.cy=old->cy;e.setMeasurement(old->measurement());e.setInformation(old->information());e.computeError();c=e.chi2();}
  else{auto* old=static_cast<g2o::EdgeStereoSE3ProjectXYZOnlyPose*>(a.e);g2o::EdgeStereoSE3ProjectXYZOnlyPose e;e.setVertex(0,&v);e.Xw=old->Xw;e.fx=old->fx;e.fy=old->fy;e.cx=old->cx;e.cy=old->cy;e.bf=old->bf;e.setMeasurement(old->measurement());e.setInformation(old->information());e.computeError();c=e.chi2();}
  if(a.e->robustKernel()){g2o::RobustKernelHuber k;k.setDelta(a.e->robustKernel()->delta());Eigen::Vector3d rho;k.robustify(c,rho);c=rho[0];}total+=c;
 }return total;
}
// One invocation only. The controller must account for every optimize below.
int main(int argc,char**argv){try{
 if(argc!=5)throw std::runtime_error("usage: budget_response fixture OFF|COUNT_ONLY budget BRIDGE|RESPONSE|BOUNDARY");
 const std::string mode=argv[2];if(mode!="OFF"&&mode!="COUNT_ONLY")throw std::runtime_error("invalid mode");
 const std::string budgetText=argv[3],purpose=argv[4];
 if(budgetText!="1"&&budgetText!="3"&&budgetText!="5"&&budgetText!="10")throw std::runtime_error("budget not allowed");
 const int budget=std::stoi(budgetText);
 if(purpose!="BRIDGE"&&purpose!="RESPONSE"&&purpose!="BOUNDARY")throw std::runtime_error("purpose");
 if(purpose=="BRIDGE"&&(budget!=10||mode!="COUNT_ONLY"))throw std::runtime_error("bridge contract");
 if(purpose=="RESPONSE"&&(budget==10||mode!="COUNT_ONLY"))throw std::runtime_error("response contract");
 std::ifstream f(argv[1]);if(!f)throw std::runtime_error("fixture open");std::string original((std::istreambuf_iterator<char>(f)),{});if(original.size()>4194304)throw std::runtime_error("fixture size");std::istringstream in(original);in.imbue(std::locale::classic());
 std::string magic,source,tag;unsigned long frame;std::uint64_t call;size_t slots,ne;
 if(!(in>>magic>>frame>>call>>source>>slots)||magic!="EXACT_PO_V1"||slots>10000)throw std::runtime_error("header");
 in>>tag;if(tag!="INITIAL")throw std::runtime_error("initial");const auto initial=ExactPO::pose(in);
 std::string solverType,online;int maxTrials;in>>tag>>solverType>>online>>maxTrials;double lambda=ExactPO::value(in);
 if(tag!="SOLVER_PARAMS"||solverType!="Dense_BlockSolver_6_3"||online!="online_false"||maxTrials!=10||lambda!=0)throw std::runtime_error("unsupported solver parameters");
 in>>tag>>ne;if(tag!="GRAPH"||ne>2000)throw std::runtime_error("graph bound");
 g2o::SparseOptimizer opt;
 auto* linear=new g2o::LinearSolverDense<g2o::BlockSolver_6_3::PoseMatrixType>();auto* block=new g2o::BlockSolver_6_3(linear);auto* lm=new g2o::OptimizationAlgorithmLevenberg(block);opt.setAlgorithm(lm);opt.setVerbose(false);
 opt.setWorkInstrumentationEnabled(mode=="COUNT_ONLY");lm->setWorkInstrumentationEnabled(mode=="COUNT_ONLY");
 auto* v=new g2o::VertexSE3Expmap();v->setId(0);v->setFixed(false);v->setEstimate(initial);opt.addVertex(v);
 std::vector<ExactPO::EdgeRef> edges;std::vector<bool> out(slots,false);std::set<size_t> seen;
 for(size_t i=0;i<ne;++i){int dim,level,bad,kernel;long long id;size_t slot;unsigned long map;
  if(!(in>>dim>>id>>slot>>map>>level>>bad>>kernel)||slot>=slots||id!=static_cast<long long>(i)||!seen.insert(slot).second||(dim!=2&&dim!=3)||(level!=0&&level!=1)||(bad!=0&&bad!=1)||(kernel!=0&&kernel!=1))throw std::runtime_error("edge metadata");
  double delta=ExactPO::value(in);g2o::OptimizableGraph::Edge* edge;
  if(dim==2){auto* e=new g2o::EdgeSE3ProjectXYZOnlyPose();for(int j=0;j<3;++j)e->Xw[j]=ExactPO::value(in);e->fx=ExactPO::value(in);e->fy=ExactPO::value(in);e->cx=ExactPO::value(in);e->cy=ExactPO::value(in);Eigen::Vector2d m;for(int j=0;j<2;++j)m[j]=ExactPO::value(in);e->setMeasurement(m);Eigen::Matrix2d info;for(int j=0;j<2;++j)for(int k=0;k<2;++k)info(j,k)=ExactPO::value(in);e->setInformation(info);edge=e;}
  else{auto* e=new g2o::EdgeStereoSE3ProjectXYZOnlyPose();for(int j=0;j<3;++j)e->Xw[j]=ExactPO::value(in);e->fx=ExactPO::value(in);e->fy=ExactPO::value(in);e->cx=ExactPO::value(in);e->cy=ExactPO::value(in);e->bf=ExactPO::value(in);Eigen::Vector3d m;for(int j=0;j<3;++j)m[j]=ExactPO::value(in);e->setMeasurement(m);Eigen::Matrix3d info;for(int j=0;j<3;++j)for(int k=0;k<3;++k)info(j,k)=ExactPO::value(in);e->setInformation(info);edge=e;}
  edge->setVertex(0,v);edge->setLevel(level);if(kernel){auto* k=new g2o::RobustKernelHuber;k->setDelta(delta);edge->setRobustKernel(k);}opt.addEdge(edge);if(edge->internalId()!=id)throw std::runtime_error("edge ordering");out[slot]=bad;edges.push_back({edge,slot,map,dim});
 }
 std::string bitmap;in>>tag>>bitmap;if(tag!="INITIAL_OUTLIERS"||bitmap.size()!=slots)throw std::runtime_error("initial outlier bitmap");
 for(size_t i=0;i<slots;++i){if(bitmap[i]!='0'&&bitmap[i]!='1')throw std::runtime_error("bitmap");if(seen.count(i)&&out[i]!=(bitmap[i]=='1'))throw std::runtime_error("initial edge/outlier inconsistency");out[i]=bitmap[i]=='1';}
 ExactPO::Capture capture(true,frame,call,source.c_str(),opt,v,edges,out);
 // Match production pre-budget validation; do not add any extra computeError later.
 if(ne>=3){for(const auto& a:edges)if(a.e->level()==0)a.e->computeError();
  for(int r=0;r<4;++r){v->setEstimate(initial);bool ok=opt.initializeOptimization(0);if(mode=="COUNT_ONLY")lm->resetWorkStatistics();capture.before(r,budget,ok,out);
   const double initialCost=clonedObjective(edges,v->estimate());
   const auto start=std::chrono::steady_clock::now();int result=opt.optimize(budget);double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();capture.solved(result,lm);
   const double finalCost=clonedObjective(edges,v->estimate());
   if(mode=="COUNT_ONLY"&&(opt.lastOptimizationRunStatistics().outerIterationsStarted!=capture.pre.n||opt.lastOptimizationRunStatistics().outerIterationsCompleted!=capture.post.n))throw std::runtime_error("independent iteration mismatch");
   if(mode=="COUNT_ONLY"&&result>0){const auto& w=lm->workStatistics();const unsigned long e=opt.activeEdges().size();if(w.lmTrials!=capture.post.trials||w.jacobianEdgeEvaluations!=e*capture.post.n||w.residualEdgeEvaluations!=e*(capture.post.n+capture.post.trials))throw std::runtime_error("independent workload mismatch");}
   std::cerr<<"ROUND_REFERENCE "<<r<<" independent_pre="<<capture.pre.n<<" independent_post="<<capture.post.n<<" independent_native_trials="<<capture.post.trials<<" native_stop="<<int(lm->lastTerminationReason())<<" result="<<result<<" initial_fixed_active_robust_cost="<<std::setprecision(17)<<initialCost<<" final_fixed_active_robust_cost="<<finalCost<<" ms="<<ms<<'\n';
   if(mode=="COUNT_ONLY"){
    const auto& s=opt.lastOptimizationRunStatistics();const auto& w=lm->workStatistics();
    std::cerr<<"RAW_WORK "<<r<<" requested="<<s.requestedIterations<<" started="<<s.outerIterationsStarted<<" completed="<<s.outerIterationsCompleted<<" raw_return="<<s.rawReturnValue<<" solver_result="<<s.lastSolverResult<<" stop="<<int(s.stopReason)<<" cap="<<s.capReached<<" active_edges="<<opt.activeEdges().size()<<" active_vertices="<<opt.activeVertices().size()<<" init="<<ok<<" L="<<w.lmTrials<<" accepted="<<w.acceptedTrials<<" rejected="<<w.rejectedTrials<<" linear_fail="<<w.linearSolveFailures<<" J="<<w.jacobianEdgeEvaluations<<" R="<<w.residualEdgeEvaluations<<'\n';
   }
   for(int dim:{2,3})for(const auto& a:edges)if(a.dim==dim){if(out[a.slot])a.e->computeError();const float chi2=a.e->chi2();const float threshold=dim==2?5.991f:7.815f;out[a.slot]=chi2>threshold;a.e->setLevel(out[a.slot]?1:0);if(r==2)a.e->setRobustKernel(nullptr);}
   capture.after(out);if(opt.edges().size()<10)break;
  }
 }
 const auto actual=capture.finish(out);std::cout<<actual;
 if(purpose=="BRIDGE"&&actual!=original){std::cerr<<"REPLAY_REFERENCE_MISMATCH\n";return 3;}
 std::cerr<<(purpose=="BRIDGE"?"EXACT_REFERENCE_MATCH":"NATIVE_RESPONSE_COMPLETE")<<" mode="<<mode<<" budget="<<budget<<" purpose="<<purpose<<"\n";return 0;
}catch(const std::exception&e){std::cerr<<"REPLAY_ERROR "<<e.what()<<'\n';return 2;}}
