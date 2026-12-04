#include "no_slip.hpp"
#include "frame_task.hpp"
#include <stdexcept>
#include <numbers>
using namespace htmr::emr;
void check(bool b){if(!b)throw std::runtime_error("EMR task rows mismatch");}
int main(){
 auto I=Eigen::Matrix3d::Identity().eval();FootPoint a{0.,0,I},b{0.,0,2.*I};NoSlipOptions o;o.weight=2.;o.plant_weight=3.;o.plant_margin=.01;Eigen::VectorXd contact(1);contact<<1.;auto t=no_slip({a,b},contact,o);check(t.J.rows()==4&&t.J(0,0)==1.5&&t.J(1,1)==1.5&&t.J(2,2)==1.&&t.J(3,2)==2.);check(t.weight[0]==2.&&std::abs(t.weight[2]-3.*std::sqrt(.5))<1e-14&&t.desired[2]==.3);
 TrackedFrame f;f.position=Eigen::Vector3d::Ones();f.target=Eigen::Vector3d::Zero();f.rotation=I;f.target_rotation=I;f.Jv=I;f.Jw=I;f.weight_position=0.;f.weight_rotation=2.;auto rows=frame_task({f});check(rows.J.rows()==6&&rows.weight[0]==0&&rows.weight[3]==2.&&rows.desired[0]==-1.&&rows.desired[3]==0.);
 f.rotation<<1,0,0,0,-1,0,0,0,-1;rows=frame_task({f});check(rows.desired[3]==-2.); // quaternion vector error at pi, not logarithm pi
 o.sigma=.02;o.plant_sigma.reset();b.z=.02;auto inherited=no_slip({a,b},contact,o);o.plant_sigma=.02;auto explicit_sigma=no_slip({a,b},contact,o);check(inherited.weight==explicit_sigma.weight);
}
