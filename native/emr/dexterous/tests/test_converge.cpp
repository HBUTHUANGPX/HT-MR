#include "converge.hpp"
#include <stdexcept>
int main(){using namespace htmr::emr;int evaluated=0,linearized=0;
 DexterousProgram p;
 p.evaluate=[&](const Eigen::VectorXd&x,std::optional<double>){++evaluated;double c=x.squaredNorm();return DexterousEvaluation{c,c,c,0.,Eigen::VectorXi::Zero(1)};};
 p.linearize=[&](const Eigen::VectorXd&x,const DexterousEvaluation&){++linearized;return DexterousLinearization{Eigen::MatrixXd::Identity(1,1),Eigen::MatrixXd(0,1),x,Eigen::VectorXd(0),Eigen::VectorXd::Constant(1,10.),Eigen::VectorXd::Constant(1,-10.)};};
 p.integrate_project=[](const Eigen::VectorXd&x,const Eigen::VectorXd&v){return Eigen::VectorXd(x+v);};
 DexterousConvergeOptions o;o.trust_scale=Eigen::VectorXd::Ones(1);o.penalty=Eigen::VectorXd::Constant(2,1e6);o.stop_relative=0.;
 auto a=dexterous_converge(p,Eigen::VectorXd::Constant(1,2.),20,o);
 if(a.x.cwiseAbs().maxCoeff()>1e-4||a.accepted!=a.iterations||evaluated!=a.iterations+1||linearized!=a.accepted+1)throw std::runtime_error("accepted controller flow");
 evaluated=linearized=0;
 p.evaluate=[&](const Eigen::VectorXd&,std::optional<double>){++evaluated;return DexterousEvaluation{1.,1.,1.,0.,Eigen::VectorXi::Zero(1)};};
 auto b=dexterous_converge(p,Eigen::VectorXd::Ones(1),20,o);
 if(b.iterations!=4||b.accepted!=0||b.x[0]!=1.||linearized!=1||evaluated!=5)throw std::runtime_error("strict merit rejection/radius termination");
 auto c=dexterous_converge(p,Eigen::VectorXd::Ones(1),0,o);
 if(c.iterations||c.accepted||c.warm.x.size()!=1)throw std::runtime_error("zero iterations still initializes QP");
 int attempts=0;
 std::array<Eigen::VectorXd,3> starts{Eigen::VectorXd::Constant(1,3.),Eigen::VectorXd::Constant(1,2.),Eigen::VectorXd::Constant(1,4.)};
 auto rescue=dexterous_rescue(starts,[&](const Eigen::VectorXd&x){++attempts;DexterousConvergeResult z;z.x=x;z.iterations=2;z.accepted=1;z.evaluation.merit=x[0];z.evaluation.violation=attempts==1?1.:0.;return z;});
 if(attempts!=3||!rescue.rescued||rescue.result.x[0]!=2.||rescue.result.encoded_iterations()!=2004)throw std::runtime_error("rescue order/counter semantics");
}
