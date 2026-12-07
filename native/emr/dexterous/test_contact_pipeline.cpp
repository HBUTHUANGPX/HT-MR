#include "emr/human/numeric.hpp"
#include "contact_preparation.hpp"
#include "hand_labels.hpp"
#ifdef HTMR_HAND_CONTACT_MAPPING_TEST
#include "hand_mapping.hpp"
#endif
#include <bit>
#include <iomanip>
#include <iostream>
#include <map>
using namespace htmr::emr;
int main(int argc, char **argv) {
  try {
    auto raw = umr::load_cache(argv[1]);
    std::map<std::string, umr::Array> a;
    for (auto &[k, v] : raw)
      a.emplace(k, umr::contiguous_array(v));
    auto n = [&](const std::string &k, int i) {
      return detail::numeric_value(a.at(k), i);
    };
    bool exact = argc > 2 && std::string(argv[2])=="--byte-exact";
    int T = a.at("vertices").shape[0], N = a.at("vertices").shape[1],
        F = a.at("faces").shape[0];
    std::vector<HandPoints> verts(T, HandPoints(N));
    std::vector<HandKeypoints> kp(T);
    std::vector<Eigen::Vector3i> faces(F);
    HandSurfaceLabels labels;
    for (int t = 0; t < T; ++t) {
      for (int v = 0; v < N; ++v)
        for (int c = 0; c < 3; ++c)
          verts[t][v][c] = n("vertices", (t * N + v) * 3 + c);
      for (int k = 0; k < 21; ++k)
        for (int c = 0; c < 3; ++c)
          kp[t][k][c] = n("keypoints", (t * 21 + k) * 3 + c);
    }
    for (int f = 0; f < F; ++f)
      for (int c = 0; c < 3; ++c)
        faces[f][c] = n("faces", f * 3 + c);
    for (int v = 0; v < N; ++v) {
      labels.regions.push_back(n("regions", v));
      labels.palmar.push_back(n("palmar", v));
    }
    for (int f = 0; f < 5; ++f)
      labels.apex_vertices[f] = n("apex", f);
    auto input = make_native_hand_input(kp, verts, faces, labels);
    auto h =
        prepare_human_hand(input.motion, input.surface, input.mapping, "right");
    Eigen::MatrixXd w(T, N);
    for (int t = 0; t < T; ++t)
      for (int v = 0; v < N; ++v)
        w(t, v) = n("weights", t * N + v);
    size_t bad = 0, count = 0;
    double err = 0;
    for(std::string field:{"normals","axes","palmar_dirs"})if(a.contains(field)){
      size_t b=0;double e=0;int nv=field=="normals"?N:18;
      for(int t=0;t<T;++t)for(int v=0;v<nv;++v)for(int c=0;c<3;++c){double x=field=="normals"?h.surface.normals[t][v][c]:(field=="axes"?h.frames[t].axes[v][c]:h.frames[t].palmar[v][c]);double y=n(field,(t*nv+v)*3+c);b+=std::bit_cast<uint64_t>(x)!=std::bit_cast<uint64_t>(y);e=std::max(e,std::abs(x-y));}
      std::cout<<"upstream "<<field<<" mismatch="<<b<<" max_abs="<<std::setprecision(17)<<e<<'\n';
    }
    for (auto [name, kind] :
         std::vector<std::pair<std::string, HandContactKind>>{
             {"video", HandContactKind::Video},
             {"pressure", HandContactKind::Pressure},
             {"proximity", HandContactKind::Proximity}}) {
      auto got = hand_anchors_from_weights(h, w, kind);
      if(a.contains(name+"_before_snap")){
        HandActivity active(T,18);for(int t=0;t<T;++t)for(int r=0;r<18;++r)active(t,r)=got[t][r].active;
        HandAnchorTrace trace;extract_hand_anchors(h,w,11,0,active,&trace);
        size_t nb=0;double me=0;for(int t=0;t<T;++t)for(int r=0;r<18;++r)for(int c=0;c<3;++c){double x=trace.before_snap[t][r][c],y=n(name+"_before_snap",(t*18+r)*3+c);nb+=std::bit_cast<uint64_t>(x)!=std::bit_cast<uint64_t>(y);me=std::max(me,std::abs(x-y));}std::cout<<name<<" before_snap="<<nb<<" max="<<std::setprecision(17)<<me<<'\n';
        for(auto[field,ptr]:std::vector<std::pair<std::string,const std::vector<std::array<Eigen::Vector3d,18>>*>>{{"centroid",&trace.centroid},{"smoothed",&trace.smoothed}})if(a.contains(name+"_"+field)){size_t b=0;double e=0;for(int t=0;t<T;++t)for(int r=0;r<18;++r)for(int c=0;c<3;++c){double x=(*ptr)[t][r][c],y=n(name+"_"+field,(t*18+r)*3+c);b+=std::bit_cast<uint64_t>(x)!=std::bit_cast<uint64_t>(y);e=std::max(e,std::abs(x-y));}std::cout<<name<<' '<<field<<'='<<b<<" max="<<e<<'\n';}
      }
      size_t b = 0;
      double e = 0;
      std::map<std::string,size_t> fields;
      auto check = [&](const std::string &field, int i, double x) {
        double y = n(name + "_" + field, i);
        bool different =
            exact ? std::bit_cast<uint64_t>(x) != std::bit_cast<uint64_t>(y)
                  : !std::isfinite(x) ||
                        std::abs(x - y) > 1e-10 + 1e-10 * std::abs(y);
        b += different;
        if(different && fields[field]++==0)std::cout<<name<<'_'<<field<<" first="<<i<<" got="<<std::hexfloat<<x<<" ref="<<y<<std::defaultfloat<<'\n';
        ++count;
        e = std::max(e, std::abs(x - y));
      };
      for (int t = 0; t < T; ++t)
        for (int r = 0; r < 18; ++r) {
          auto &v = got[t][r];
          for (int c = 0; c < 3; ++c) {
            check("c", (t * 18 + r) * 3 + c, v.point[c]);
            check("d", (t * 18 + r) * 3 + c, v.direction[c]);
          }
          check("F", t * 18 + r, v.force);
          check("active", t * 18 + r, v.active);
        }
      bad += b;
      err = std::max(err, e);
      std::cout << name << " mismatch=" << b
                << " max_abs=" << std::setprecision(17) << e << '\n';
      for(auto&[field,n]:fields)std::cout<<field<<'='<<n<<' ';std::cout<<'\n';
    }
    std::cout << "source pipeline values=" << count << " mismatch=" << bad
              << " max_abs=" << err << '\n';
#ifdef HTMR_HAND_CONTACT_MAPPING_TEST
    if(argc>5&&std::string(argv[2])=="--raw-solve"){
      auto spec=load_hand_robot_spec(argv[3],argv[4]);auto thumb=load_hand_thumb_map(argv[5]);
      HandContactSourceInput source;source.kind=HandContactKind::Pressure;source.weights=w;
      HandPreparationOptions options;options.sequence.max_iterations=8;options.sequence.free_iterations=4;
      auto mapped=map_hand_contact_motion(spec,input,source,thumb,options);
      if(mapped.frames.size()!=size_t(T))throw std::runtime_error("source mapping frame count");
      double max_violation=0;for(auto&frame:mapped.frames){if(!frame.carry.q.allFinite())throw std::runtime_error("source mapping nonfinite pose");max_violation=std::max(max_violation,frame.solve.result.evaluation.violation);}
      std::cout<<"native physical contact raw trajectory frames="<<T<<" max_violation="<<max_violation<<'\n';
    }
#endif
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
