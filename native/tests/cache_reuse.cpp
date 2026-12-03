#include "umr/kinematics.hpp"
#include "umr/numerics.hpp"
#include <cstring>
#include <stdexcept>
#include <iostream>
#include <limits>

static void require(bool value, const char *message) {
  if (!value) throw std::runtime_error(message);
}
template<class T> static void exact(const std::vector<T>& a, const std::vector<T>& b) {
  require(a.size() == b.size(), "size mismatch");
  require(a.empty() || std::memcmp(a.data(), b.data(), a.size()*sizeof(T)) == 0,
          "cache reuse changed binary64 output");
}
int main() {
  const char xml[] = R"(<mujoco><worldbody><body pos="0.1 0.2 1"><freejoint/><geom type="sphere" size="0.1"/><body pos="0.2 0.1 0.3"><joint axis="0 1 0"/><geom type="capsule" size="0.05 0.2"/></body></body></worldbody></mujoco>)";
  mjVFS vfs; mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, "model.xml", xml, sizeof(xml));
  char error[1024]; auto *m = mj_loadXML("model.xml", &vfs, error, sizeof(error));
  mj_deleteVFS(&vfs); require(m != nullptr, error);
  auto *d = mj_makeData(m);
  umr::SlotTemplate t{{1,0,1}, {{.1f,.2f,.3f},{-.2f,.3f,.1f},{.3f,-.4f,.2f}},
                     {{.2f,.4f,.1f},{0.f,0.f,0.f},{-.2f,.1f,.3f}}, {}};
  const std::vector<int> ids{2,0,2,1};
  for (bool legacy : {false,true}) {
    umr::SlotKinematics reuse(m,d,t,legacy);
    const double *jp_storage = nullptr, *jn_storage = nullptr;
    std::vector<umr::Vec3> previous;
    for (int pose=0;pose<3;++pose) {
      mj_resetData(m,d); d->qpos[0] = .17*pose; d->qpos[7] = .31*pose;
      mj_forward(m,d); reuse.reset();
      umr::SlotKinematics fresh(m,d,t,legacy);
      exact(reuse.points_z(ids), fresh.points_z(ids));
      auto points = reuse.points(ids); exact(points, fresh.points(ids));
      if (!legacy) exact(points, umr::template_world(d,t,ids));
      require(pose == 0 || points != previous, "pose failed to change"); previous=points;
      exact(reuse.points_z(ids),fresh.points_z(ids));
      std::vector<double> full_z; for (auto &p : points) full_z.push_back(p[2]);
      exact(reuse.points_z(ids),full_z);
      exact(reuse.normals(ids), fresh.normals(ids));
      // Preserve legacy's distinction between direct jacobians and ensure.
      reuse.jacobians(2); fresh.jacobians(2);
      reuse.ensure(ids); fresh.ensure(ids);
      for (int id: ids) {
        exact(reuse.jacobians(id).first, fresh.jacobians(id).first);
        exact(reuse.jacobians(id).second, fresh.jacobians(id).second);
        if (!legacy) {
          std::vector<double> jp(3*m->nv), jr(3*m->nv);
          auto p = reuse.point(id);
          mj_jac(m,d,jp.data(),jr.data(),p.data(),m->geom_bodyid[t.geom_ids[id]]);
          exact(reuse.jacobians(id).first,jp); exact(reuse.jacobians(id).second,jr);
        }
        exact(reuse.normal_jacobian(id),fresh.normal_jacobian(id));
      }
      const auto *jp = reuse.jacobians(2).first.data();
      const auto *jn = reuse.normal_jacobian(2).data();
      require(pose == 0 || (jp == jp_storage && jn == jn_storage), "buffers were not retained");
      jp_storage=jp; jn_storage=jn;
      reuse.reset(); reuse.reset();
      exact(reuse.points({}), fresh.points({}));
    }
  }
  // Dirty output must be fully initialized, including zero inner dimensions.
  std::vector<double> out(64, std::numeric_limits<double>::quiet_NaN());
  auto *storage = out.data();
  double a[]{1,2,3,4,5,6}, b[]{2,3,4,5,6,7};
  for (auto pair : {std::pair{umr::MatrixView{a,2,3,3,1},umr::MatrixView{b,3,2,2,1}},
                    std::pair{umr::MatrixView{a,2,0,0,1},umr::MatrixView{b,0,3,3,1}},
                    std::pair{umr::MatrixView{a,1,3,3,1},umr::MatrixView{b,3,1,1,1}},
                    std::pair{umr::MatrixView{a,2,3,3,1},umr::MatrixView{a,3,2,1,3}},
                    std::pair{umr::MatrixView{a,0,3,3,1},umr::MatrixView{b,3,2,2,1}}}) {
    auto expected = umr::matmul(pair.first,pair.second);
    umr::matmul_into(pair.first,pair.second,out); exact(out,expected);
    require(out.data() == storage,"matmul capacity was not retained");
  }
  umr::matmul_into({a,2,3,3,1},{b,3,2,2,1},out);
  exact(out,std::vector<double>{28,34,64,79});
  umr::matmul_into({a,2,0,0,1},{b,0,3,3,1},out);
  exact(out,std::vector<double>(6,0.));
  // Non-BLAS strides exercise the scalar fallback and singleton reductions.
  umr::matmul_into({a,2,2,3,2},{b,2,1,2,1},out);
  exact(out,std::vector<double>{14,32});
  mj_deleteData(d); mj_deleteModel(m);
  std::cout << "cache reset/reuse exact checks passed\n";
}
