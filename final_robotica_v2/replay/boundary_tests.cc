#include "ExactProblemSnapshot.h"
#include "Thirdparty/g2o/g2o/core/block_solver.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_dense.h"
#include <iostream>
struct Tally: g2o::HyperGraphAction {
 int n=0;
 g2o::HyperGraphAction* operator()(const g2o::HyperGraph*,Parameters*)override{++n;return this;}
};
struct FailInit: g2o::OptimizationAlgorithm {
 bool init(bool=false)override{return false;}
 SolverResult solve(int,bool=false)override{throw std::runtime_error("unexpected solve");}
 bool computeMarginals(g2o::SparseBlockMatrix<g2o::MatrixXd>&,const std::vector<std::pair<int,int>>&)override{return false;}
 bool updateStructure(const std::vector<g2o::HyperGraph::Vertex*>&,const g2o::HyperGraph::EdgeSet&)override{return false;}
};
struct FailBuild: g2o::BlockSolver_6_3 {
 FailBuild(LinearSolverType* l):g2o::BlockSolver_6_3(l){}
 bool buildStructure(bool=false)override{return false;}
};
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("usage boundary_tests E0|F0|F1 OFF|COUNT_ONLY");
 const std::string c=argv[1],mode=argv[2];
 if((c!="E0"&&c!="F0"&&c!="F1")||(mode!="OFF"&&mode!="COUNT_ONLY"))throw std::runtime_error("arguments");
 bool count=mode=="COUNT_ONLY";g2o::SparseOptimizer o;g2o::OptimizationAlgorithmLevenberg* lm=nullptr;
 if(c=="F0")o.setAlgorithm(new FailInit());else{
  auto*l=new g2o::LinearSolverDense<g2o::BlockSolver_6_3::PoseMatrixType>();
  g2o::Solver* b=c=="F1"?static_cast<g2o::Solver*>(new FailBuild(l)):static_cast<g2o::Solver*>(new g2o::BlockSolver_6_3(l));
  lm=new g2o::OptimizationAlgorithmLevenberg(b);o.setAlgorithm(lm);lm->setWorkInstrumentationEnabled(count);
 }
 o.setWorkInstrumentationEnabled(count);o.setVerbose(false);
 auto*v=new g2o::VertexSE3Expmap();v->setId(0);v->setEstimate(g2o::SE3Quat());o.addVertex(v);
 for(int i=0;i<10;++i){auto*e=new g2o::EdgeSE3ProjectXYZOnlyPose();e->setVertex(0,v);e->Xw=Eigen::Vector3d(i*.1,(i%3)*.1,2.0);e->fx=500;e->fy=500;e->cx=320;e->cy=240;e->setMeasurement(Eigen::Vector2d(320+25*i,240+25*(i%3)));e->setInformation(Eigen::Matrix2d::Identity());e->setLevel(c=="E0"?1:0);o.addEdge(e);}
 Tally pre,post;o.addPreIterationAction(&pre);o.addPostIterationAction(&post);
 bool init=o.initializeOptimization(0);if(lm&&count)lm->resetWorkStatistics();
 std::cerr<<"OPTIMIZE_ATTEMPT 0\n";int result=o.optimize(10);
 int expected=c=="F1"?0:-1,n=c=="F1"?1:0,stop=c=="E0"?5:(c=="F0"?6:3);
 std::cout<<"BOUNDARY case="<<c<<" mode="<<mode<<" init="<<init<<" result="<<result<<" pre="<<pre.n<<" post="<<post.n<<" active_edges="<<o.activeEdges().size()<<" active_vertices="<<o.activeVertices().size()<<" lm_entered="<<(c=="F1")<<'\n';
 if(result!=expected||pre.n!=n||post.n!=n)throw std::runtime_error("independent failure path mismatch");
 if(count){const auto&s=o.lastOptimizationRunStatistics();
  std::cout<<"RAW_COUNTER requested="<<s.requestedIterations<<" started="<<s.outerIterationsStarted<<" completed="<<s.outerIterationsCompleted<<" return="<<s.rawReturnValue<<" stop="<<int(s.stopReason)<<'\n';
  if(s.rawReturnValue!=expected||s.outerIterationsStarted!=n||s.outerIterationsCompleted!=n||int(s.stopReason)!=stop)throw std::runtime_error("counter mismatch");
  if(lm){const auto&w=lm->workStatistics();std::cout<<"RAW_LM L="<<w.lmTrials<<" J="<<w.jacobianEdgeEvaluations<<" R="<<w.residualEdgeEvaluations<<'\n';if(w.lmTrials||w.jacobianEdgeEvaluations||w.residualEdgeEvaluations)throw std::runtime_error("unexpected work");}
 }
 o.removePreIterationAction(&pre);o.removePostIterationAction(&post);std::cout<<"BOUNDARY_PASS_SCOPED\n";return 0;
}catch(const std::exception&e){std::cerr<<"BOUNDARY_ERROR "<<e.what()<<'\n';return 2;}}
