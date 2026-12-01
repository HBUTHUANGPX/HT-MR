#include "umr/source_setup.hpp"
#include "umr/config.hpp"
#include "umr/local_regions.hpp"
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <openssl/sha.h>
#include <sstream>
namespace umr {
namespace {
double num(const Value &v) {
  if (v.kind == Value::Kind::Float)
    return v.real;
  if (v.kind == Value::Kind::Bool)
    return v.boolean;
  return std::stod(v.text);
}
double number(const Value &v, const char *k) { return num(*v.find(k)); }
std::string text(const Value &v, const char *k, std::string fallback = {}) {
  auto *p = v.find(k);
  return p ? p->text : fallback;
}
bool boolean(const Value *v, bool fallback) {
  if (!v || v->kind == Value::Kind::Null)
    return fallback;
  if (v->kind != Value::Kind::String)
    return v->truth();
  auto s = v->text;
  auto a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
  s = a == std::string::npos ? "" : s.substr(a, b - a + 1);
  for (char &c : s)
    c = std::tolower(static_cast<unsigned char>(c));
  return s != "0" && s != "false" && s != "no" && s != "off" && !s.empty();
}
template <class T> std::vector<T> values(const Array &a) {
  std::vector<T> v(a.nbytes / sizeof(T));
  std::memcpy(v.data(), a.data, a.nbytes);
  return v;
}
at::Tensor betas(const Value &v) {
  std::vector<float> data;
  for (auto &x : v.items)
    data.push_back(static_cast<float>(num(x)));
  data.resize(10, 0);
  return at::from_blob(data.data(), {10}, at::kFloat).clone();
}
at::Tensor coerce(at::Tensor t) {
  t = t.reshape({-1}).slice(0, 0, 10);
  if (t.numel() < 10)
    t = at::constant_pad_nd(t, {0, 10 - t.numel()}, 0);
  return t;
}
std::pair<std::vector<Float3>, std::vector<Float3>>
zero_model(SmplxModel &model, at::Tensor beta) {
  auto out = model.forward(beta.unsqueeze(0), at::zeros({1, 66}, at::kFloat),
                           at::zeros({1, 3}, at::kFloat));
  return {values<Float3>(tensor_array(out.vertices)),
          values<Float3>(tensor_array(out.joints))};
}
} // namespace
Array unicode_scalar(const std::string &s) {
  std::vector<uint32_t> points;
  for (size_t i = 0; i < s.size();) {
    unsigned char c = s[i++];
    uint32_t value = c;
    int extra = 0;
    if (c >= 240) {
      value = c & 7;
      extra = 3;
    } else if (c >= 224) {
      value = c & 15;
      extra = 2;
    } else if (c >= 192) {
      value = c & 31;
      extra = 1;
    }
    for (int j = 0; j < extra; ++j) {
      if (i == s.size())
        throw Error("ValueError", "truncated UTF8");
      value = (value << 6) | (static_cast<unsigned char>(s[i++]) & 63);
    }
    points.push_back(value);
  }
  size_t width = std::max<size_t>(1, points.size());
  points.resize(width, 0);
  std::vector<std::byte> bytes(width * 4);
  std::memcpy(bytes.data(), points.data(), bytes.size());
  return make_array("<U" + std::to_string(width), {}, false, std::move(bytes));
}
std::string unicode_scalar_text(const Array &a) {
  if (a.nbytes != a.itemsize)
    throw Error("ValueError", "expected scalar string");
  if (a.dtype[1] == 'S') {
    std::string s(reinterpret_cast<const char *>(a.data), a.itemsize);
    while (!s.empty() && !s.back())
      s.pop_back();
    return s;
  }
  if (a.dtype[1] != 'U')
    throw Error("ValueError", "expected unicode scalar");
  std::string s;
  auto *p = reinterpret_cast<const uint32_t *>(a.data);
  for (size_t i = 0; i < a.itemsize / 4; ++i) {
    uint32_t c = p[i];
    if (!c)
      continue;
    if (c < 128)
      s += char(c);
    else if (c < 2048) {
      s += char(192 | (c >> 6));
      s += char(128 | (c & 63));
    } else if (c < 65536) {
      s += char(224 | (c >> 12));
      s += char(128 | ((c >> 6) & 63));
      s += char(128 | (c & 63));
    } else {
      s += char(240 | (c >> 18));
      s += char(128 | ((c >> 12) & 63));
      s += char(128 | ((c >> 6) & 63));
      s += char(128 | (c & 63));
    }
  }
  return s;
}
Array unicode_strings(const std::vector<std::string> &strings) {
  std::vector<Array> encoded;
  size_t width = 4;
  for (auto &s : strings) {
    encoded.push_back(unicode_scalar(s));
    width = std::max(width, encoded.back().nbytes);
  }
  std::vector<std::byte> bytes(width * strings.size(), std::byte(0));
  for (size_t i = 0; i < encoded.size(); ++i)
    std::memcpy(bytes.data() + i * width, encoded[i].data, encoded[i].nbytes);
  return make_array("<U" + std::to_string(width / 4), {strings.size()}, false,
                    std::move(bytes));
}
SmplSourceSetup prepare_smpl_source(Value &args,
                                    const std::filesystem::path &root) {
  namespace fs = std::filesystem;
  SmplSourceSetup out;
  fs::path path = text(args, "data");
  auto selection = select_smpl_motion(path, text(args, "seq_key"),
                                      number(args, "seq_index"));
  out.sequence_key = std::move(selection.first);
  out.motion = std::move(selection.second);
  out.frames = slice_frames(out.motion.pose.size(0), number(args, "start"),
                            number(args, "end"), number(args, "stride"),
                            number(args, "max_frames"));
  auto &config = *args.find("config_data");
  auto template_cfg = config_section(config, "smpl_template");
  auto source = text(template_cfg, "source", "motion"),
       type = text(template_cfg, "type", "smplx"),
       gender = text(template_cfg, "gender", out.motion.gender);
  for (char &c : gender)
    c = std::tolower(static_cast<unsigned char>(c));
  if (type != "smplx")
    throw Error("ValueError",
                "Native source setup has not yet migrated source type: " +
                    type);
  at::Tensor beta;
  bool use_betas = boolean(template_cfg.find("use_betas"), true),
       use_gender = boolean(template_cfg.find("use_gender"), true);
  if (use_betas && source == "motion") {
    beta = coerce(out.motion.betas);
    bool allzero = true;
    for (int i = 0; i < 10; ++i)
      allzero &= std::abs(beta.data_ptr<float>()[i]) <= 1e-8;
    if (allzero)
      beta = at::Tensor();
    if (use_gender)
      gender = out.motion.gender;
  } else if (use_betas && (source == "manual" || source == "config")) {
    auto *p = template_cfg.find("betas");
    if (!p)
      p = template_cfg.find("beta");
    if (p && p->kind != Value::Kind::Null)
      beta = betas(*p);
  }
  out.template_name = text(template_cfg, "name");
  if (out.template_name.empty() || out.template_name == "auto") {
    out.template_name = type + "_" + gender;
    if (beta.defined()) {
      unsigned char digest[SHA_DIGEST_LENGTH];
      SHA1(reinterpret_cast<unsigned char *>(beta.data_ptr<float>()), 40,
           digest);
      std::ostringstream hex;
      for (auto c : digest)
        hex << std::hex << std::setfill('0') << std::setw(2) << int(c);
      out.template_name += "_betas_" + hex.str().substr(0, 10);
    }
  }
  if (!beta.defined())
    beta = at::zeros({10}, at::kFloat);
  fs::path model_path = text(args, "smplx_model_dir");
  SmplxModel model(model_path, at::kCPU, gender);
  auto [vertices, joints] = zero_model(model, beta);
  out.template_vertices = vertices;
  out.template_joints = joints;
  out.faces = values<Face>(tensor_array(model.faces().to(at::kInt)));
  float low = vertices[0][1], high = low;
  for (auto &p : vertices) {
    low = std::min(low, p[1]);
    high = std::max(high, p[1]);
  }
  double human_height = number(args, "human_height");
  if (human_height <= 0) {
    human_height = double(high - low);
    if (out.motion.scale_mode == "local" || out.motion.scale_mode == "world")
      human_height *= out.motion.human_scale;
  }
  auto slot_name = text(args, "smpl_name");
  if (slot_name == "auto")
    slot_name = out.template_name;
  auto slots =
      load_slots(text(args, "slots"), slot_name, text(args, "slots_field"));
  out.robot_slots = load_slots(text(args, "slots"), text(args, "robot_name"),
                               text(args, "slots_field"));
  double robot_height = number(args, "robot_height");
  if (robot_height <= 0) {
    auto points = out.robot_slots.points;
    if (text(args, "slots_field") != "target_points")
      try {
        points = load_slots(text(args, "slots"), out.robot_slots.name,
                            "target_points")
                     .points;
      } catch (const std::exception &) {
      }
    if (points.empty())
      throw Error("ValueError", "empty robot height points");
    Float3 lo = points[0], hi = lo;
    for (auto &p : points)
      for (int k = 0; k < 3; ++k) {
        lo[k] = std::min(lo[k], p[k]);
        hi[k] = std::max(hi[k], p[k]);
      }
    Float3 extent;
    for (int k = 0; k < 3; ++k)
      extent[k] = hi[k] - lo[k];
    robot_height = extent[1];
    if (!std::isfinite(robot_height) || robot_height <= 1e-8)
      robot_height = *std::max_element(extent.begin(), extent.end());
    if (!std::isfinite(robot_height) || robot_height <= 1e-8)
      throw Error("ValueError", "Could not infer robot height");
    args.set("robot_height", Value::floating(robot_height));
  }
  out.options.scale = robot_height / std::max(human_height, 1e-8);
  auto centered = center_source_template(vertices, joints, slots.center_mode);
  out.reference = centered.vertices;
  auto corr = config_section(config, "correspondence");
  if (boolean(corr.find("reuse_across_smplx_betas"), false))
    throw Error("ValueError",
                "Shared SMPL-X slot transfer integration pending");
  if (slots.points.size() != out.robot_slots.points.size())
    throw Error("ValueError", "Source and robot slot counts differ");
  out.binding = bind_points_to_mesh(slots.points, out.reference, out.faces,
                                    number(args, "bind_nearest_vertex_k"));
  std::vector<fs::path> mapping_candidates{
      root / "visualizations/smplx_55_to_17_body_segments.json",
      root.parent_path() / "visualizations/smplx_55_to_17_body_segments.json"};
  fs::path mapping;
  for (auto &p : mapping_candidates)
    if (fs::exists(p)) {
      mapping = p;
      break;
    }
  std::vector<fs::path> seg_candidates{
      root / "smplx_parts_segm.pkl", root / "assets/smplx_parts_segm.pkl",
      root.parent_path() / "visualizations/smplx_parts_segm.pkl"};
  fs::path segmentation;
  for (auto &p : seg_candidates)
    if (fs::exists(p)) {
      segmentation = p;
      break;
    }
  if (segmentation.empty())
    throw Error("FileNotFoundError", "Could not find SMPL-X segmentation");
  BodySegments segments;
  segments.configure(config);
  out.parts = segments.label_slots(load_smplx_face_parts(segmentation, mapping),
                                   out.binding);
  if (auto *prepared = args.find("local_region_prepared")) {
    auto regions = load_local_regions(fs::path(prepared->text) / "regions.npz");
    auto audit = calibrate_region_labels(out.parts, regions);
    if (auto *directory = args.find("local_region_audit_dir")) {
      std::ofstream output(fs::path(directory->text) /
                           "source_binding_audit.json");
      if (!output)
        throw Error("OSError", "Could not write source binding audit");
      output << audit.json();
    }
  }
  out.selected = segments.sample(out.parts, number(args, "seed"));
  out.point_costs = segments.costs(out.parts, false);
  out.normal_costs = segments.costs(out.parts, true);
  auto &o = out.options;
  o.chunk_frames = number(args, "stream_chunk_frames");
  o.body.batch_size = number(args, "batch_size");
  o.body.device = text(args, "smplx_device");
  o.body.requested_batch_size = number(args, "smplx_batch_size");
  o.body.max_batch_size = number(args, "smplx_batch_size_max");
  o.body.safety_factor = number(args, "smplx_batch_size_safety_factor");
  o.mat_height = number(args, "mat_height");
  auto alignment = text(args, "source_ground_align");
  o.ground_align = alignment != "none";
  if (auto *full = args.find("native_full_source"); full && full->truth()) {
    if (alignment == "none" || alignment == "raw" || alignment == "off" ||
        alignment == "false" || alignment == "0")
      o.ground_align = false;
    else if (alignment != "global_foot_joint")
      throw Error("ValueError",
                  "Unsupported source_ground_align='" + alignment + "'");
  }
  o.ground_contacts = number(args, "ground_contact_map_cost") > 0 ||
                      number(args, "ground_contact_anchor_cost") > 0;
  o.self_contacts = number(args, "self_contact_map_cost") > 0;
  o.normal_rotations = text(args, "surface_normal_cost_mode") == "tpose_offset";
  o.ground_snap = number(args, "ground_contact_map_snap_threshold");
  o.contact.threshold = number(args, "self_contact_map_threshold");
  o.contact.max_pairs = number(args, "self_contact_map_max_pairs");
  auto *modes = args.find("self_contact_map_mode");
  o.contact_modes.clear();
  if (modes->kind == Value::Kind::Array)
    for (auto &m : modes->items)
      o.contact_modes.push_back(m.text);
  else {
    o.contact_modes.push_back(modes->text);
  }
  auto *topk = args.find("self_contact_map_body_topk");
  Value parsed =
      topk->kind == Value::Kind::String ? parse_json(topk->text) : *topk;
  if (auto *d = parsed.find("default"))
    o.contact.default_topk = num(*d);
  else if (auto *d = parsed.find("*"))
    o.contact.default_topk = num(*d);
  for (auto &[name, value] : parsed.entries)
    for (auto &s : segments.segments())
      if (s.name == name)
        o.contact.topk[s.id] = num(value);
  std::vector<std::byte> version(4);
  int32_t one = 1;
  std::memcpy(version.data(), &one, 4);
  o.metadata = {
      {"version", make_array("<i4", {1}, false, std::move(version))},
      {"source_data", unicode_scalar(fs::weakly_canonical(path).string())},
      {"source_sequence_key", unicode_scalar(out.sequence_key)},
      {"template_name", unicode_scalar(out.template_name)},
      {"slots_path",
       unicode_scalar(fs::weakly_canonical(text(args, "slots")).string())}};
  return out;
}
} // namespace umr
