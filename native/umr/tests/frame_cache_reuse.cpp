#include "umr/frame.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

static void require(bool value, const char *message) {
  if (!value) throw std::runtime_error(message);
}
template<class T> static void exact(const std::vector<T>& a, const std::vector<T>& b) {
  require(a.size() == b.size(), "size mismatch");
  require(a.empty() || std::memcmp(a.data(),b.data(),a.size()*sizeof(T)) == 0,
          "scratch still contains pre-integration pose values");
}
int main() {
  const char xml[] = R"(<mujoco><worldbody><body pos="0 0 1"><joint type="slide" axis="1 0 0"/><geom type="sphere" size="0.1"/></body></worldbody></mujoco>)";
  mjVFS vfs; mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs,"model.xml",xml,sizeof(xml));
  char error[1024]; auto *m = mj_loadXML("model.xml",&vfs,error,sizeof(error));
  mj_deleteVFS(&vfs); require(m != nullptr,error);
  auto *d = mj_makeData(m);
  umr::SlotTemplate t{{0},{{.1f,.2f,.3f}},{{0.f,1.f,0.f}}, {}};
  for (bool legacy : {false,true}) {
    mj_resetData(m,d); mj_forward(m,d);
    umr::FrameInput input;
    input.qpos.assign(d->qpos,d->qpos+m->nq);
    input.selected={0}; input.point_costs={1.};
    input.source=umr::template_world(d,t,input.selected);
    input.source[0][0] += .1;
    umr::FrameOptions options;
    options.legacy_geometry=legacy; options.damping=.01; options.max_dq=.2;
    std::map<int,umr::Vec3> anchors;
    umr::SlotKinematics scratch(m,d,t,legacy);
    auto solved=umr::solve_frame(m,d,t,input,options,anchors,nullptr,nullptr,false,nullptr,&scratch);
    require(std::abs(solved.qpos[0]-input.qpos[0])>1e-6,"test requires a nonzero integrated step");
    require(d->qpos[0]==solved.qpos[0],"final FK pose mismatch");
    umr::SlotKinematics fresh(m,d,t,legacy);
    // Do not reset scratch here: solve_frame must leave it safe to query.
    exact(scratch.points_z({0}),fresh.points_z({0}));
    exact(scratch.points({0}),fresh.points({0}));
    exact(scratch.normals({0}),fresh.normals({0}));
    exact(scratch.jacobians(0).first,fresh.jacobians(0).first);
    exact(scratch.normal_jacobian(0),fresh.normal_jacobian(0));
    auto other_template=t;
    bool rejected=false;
    try {
      umr::solve_frame(m,d,other_template,input,options,anchors,nullptr,nullptr,false,nullptr,&scratch);
    } catch (const std::invalid_argument &e) {
      rejected=std::string(e.what())=="kinematics scratch context mismatch";
    }
    require(rejected,"scratch from another template context was accepted");
  }
  mj_deleteData(d); mj_deleteModel(m);
  std::cout << "frame final-pose scratch checks passed\n";
}
