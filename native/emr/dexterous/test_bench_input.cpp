#include "bench_input.hpp"
#include <ATen/Parallel.h>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

using namespace htmr::emr;
namespace fs = std::filesystem;
namespace {
void check(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
const umr::Value &field(const umr::Value &v, const char *key) {
  const auto *p = v.find(key);
  if (!p) throw std::runtime_error(std::string("missing metadata: ")+key);
  return *p;
}
std::vector<int64_t> frames(const DexterousBenchInput &input) {
  std::vector<int64_t> out;
  for (const auto &v : field(input.metadata,"source_frames").items)
    out.push_back(std::stoll(v.text));
  return out;
}
void same_targets(const HandAnchors &a, const HandAnchors &b, size_t n) {
  check(a.size() >= n && b.size() >= n,"target frame count");
  for (size_t t=0;t<n;++t) for (int r=0;r<18;++r) {
    check(a[t][r].active==b[t][r].active,"target activity changed");
    check(a[t][r].force==b[t][r].force,"full-episode force balance changed");
    check((a[t][r].point-b[t][r].point).norm()==0.,"anchor point changed");
    check((a[t][r].direction-b[t][r].direction).norm()<1e-14,"anchor direction changed");
  }
}
struct TemporaryCache {
  fs::path path=fs::temp_directory_path()/("htmr-bench-input-"+
      std::to_string(getpid())+"-"+std::to_string(
          std::chrono::steady_clock::now().time_since_epoch().count()));
  ~TemporaryCache(){std::error_code ec;fs::remove_all(path,ec);}
};
}
int main(int argc, char **argv) {
  try {
    if (argc!=2 && argc!=6)
      throw std::invalid_argument("usage: GRAB_FIXTURE [ARCTIC_ROOT ARCTIC_MANO OAKINK2_ROOT OAKINK2_MANO]");
    at::set_num_threads(16);
    TemporaryCache cache;
    DexterousBenchInputOptions o;
    o.root=argv[1];o.mano_models=o.root/"mano";
    o.pen_fill="none";o.anchor_cache=false;o.contact_pad_s=.01;o.cache_dir=cache.path;
    auto right=prepare_dexterous_bench_input("s1/fixture",o);
    check(frames(right)==std::vector<int64_t>{3,7},"single right-hand crop");
    check(right.name=="s1_fixture" && right.label==right.name,"BenchClip name/label");
    check(field(right.metadata,"hand_template").text=="tools/right.ply","subject template");
    check(field(right.metadata,"source_num_frames").text=="13","source frame provenance");
    check(field(right.metadata,"table_mesh").text=="tools/table.ply","reference table default");
    check(right.scene.contact.anchors.has_value(),"precomputed solver targets");
    check(right.mano_input && right.mano_input->parameters.global_orient.rows()==2,"raw MANO parameters");
    check(!fs::exists(cache.path),"disabled cache wrote to disk");
    o.contact_hands="both";
    auto both=prepare_dexterous_bench_input("s1/fixture",o);
    check(frames(both)==std::vector<int64_t>{3,7,11},"shared bimanual crop");
    o.max_frames=2;
    auto cut=prepare_dexterous_bench_input("s1/fixture",o);
    check(frames(cut)==std::vector<int64_t>{3,7},"max_frames cut");
    check(field(cut.metadata,"anchor_extraction_frames").text=="3","anchors extracted after cut");
    same_targets(both.grading_anchors,cut.grading_anchors,2);
    o.max_frames.reset();o.side="left";o.contact_hands.clear();
    auto left=prepare_dexterous_bench_input("s1/fixture",o);
    check(frames(left)==std::vector<int64_t>{7,11},"single left-hand crop");
    check(left.name=="s1_fixture_left","mirrored clip label");
    check(field(left.metadata,"mirrored").text=="x","left reflection provenance");
    check(field(left.metadata,"hand_template").text=="tools/left.ply (mirrored)","left template provenance");
    check(left.mano_input.has_value(),"left raw MANO ownership");
    o.side="right";o.window={{4,13}};
    auto window=prepare_dexterous_bench_input("s1/fixture",o);
    check(frames(window)==std::vector<int64_t>{4},"window precedes contact crop");
    o.window.reset();o.hand_template="mean";
    auto mean=prepare_dexterous_bench_input("s1/fixture",o);
    check(field(mean.metadata,"hand_template").text=="mano_mean","mean template selection");
    o.hand_template="auto";o.anchor_cache=true;
    auto cold=prepare_dexterous_bench_input("s1/fixture",o);
    auto warm=prepare_dexterous_bench_input("s1/fixture",o);
    check(!field(cold.metadata,"anchor_cache_hit").boolean &&
        field(warm.metadata,"anchor_cache_hit").boolean,"persistent anchor cache roundtrip");
    check(cold.anchor_seconds==warm.anchor_seconds,"cached extraction timing");
    same_targets(cold.grading_anchors,warm.grading_anchors,2);
    o.anchor_cache=false;o.anchor_source="keypoints";
    auto keypoints=prepare_dexterous_bench_input("s1/fixture",o);
    check(field(keypoints.solver_anchor_metadata,"source").text=="keypoints","solver keypoint override");
    same_targets(right.grading_anchors,keypoints.grading_anchors,2);
    if (argc==6) {
      o.dataset="arctic";o.root=argv[2];o.mano_models=argv[3];
      o.anchor_source="mesh";o.contact_pad_s=0.;
      for (auto side:{"right","left"}) {
        o.side=side;
        auto full=prepare_dexterous_bench_input("s01/box_use_01",o);
        check(full.body_names==std::vector<std::string>{"bottom","top"},"ARCTIC articulated bodies");
        check(full.mano_input.has_value(),"ARCTIC mirrored raw MANO input");
        check(full.grading_anchor_metadata.find("balance"),"ARCTIC force balance report");
        o.max_frames=3;
        auto short_clip=prepare_dexterous_bench_input("s01/box_use_01",o);
        check(field(short_clip.metadata,"anchor_extraction_frames").text=="9","ARCTIC whole-clip extraction");
        same_targets(full.grading_anchors,short_clip.grading_anchors,3);
        o.max_frames.reset();
      }
      o.dataset="oakink2";o.root=argv[4];o.mano_models=argv[5];o.fps=60.;
      hoi::OakInk2Primitive clip;
      clip.id="synthetic-primitive";clip.sequence="s01++box";clip.object="box";
      clip.start=101;clip.stop=109;
      clip.metadata=umr::parse_json("{\"primitive\":\"hold\",\"mode\":\"bimanual\"}");
      o.oakink2_clip=clip;
      for (auto side:{"right","left"}) {
        o.side=side;
        auto input=prepare_dexterous_bench_input(clip.id,o);
        check(frames(input)==std::vector<int64_t>{101,103,105,107},"OakInk2 primitive crop");
        check(field(input.metadata,"object_mesh").text=="object_repair/align_ds/box/model.obj","OakInk2 relative source mesh");
        check(field(input.metadata,"betas_spread").kind==umr::Value::Kind::Float,"OakInk2 selected-hand shape metadata");
        check(input.mano_input.has_value(),"OakInk2 mirrored raw MANO input");
      }
    }
    std::cout<<"Dexterous native dataset preparation fixture checks passed\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr<<e.what()<<'\n';return 1;
  }
}
