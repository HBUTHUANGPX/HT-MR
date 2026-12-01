#include "umr/source_features.hpp"
#include "umr/chunk_store.hpp"
#include <cstring>
#include <iostream>
#include <limits>
namespace umr {
namespace {
template <class T>
Array array(const std::vector<T> &v, const char *dtype,
            std::vector<size_t> shape) {
  std::vector<std::byte> bytes(v.size() * sizeof(T));
  std::memcpy(bytes.data(), v.data(), bytes.size());
  return make_array(dtype, std::move(shape), false, std::move(bytes));
}
std::vector<Float3> points(const at::Tensor &t) {
  auto cpu = t.to(at::kCPU).contiguous();
  std::vector<Float3> out(cpu.numel() / 3);
  std::memcpy(out.data(), cpu.data_ptr<float>(), out.size() * sizeof(Float3));
  return out;
}
} // namespace
void build_smpl_source_features(
    const std::filesystem::path &destination, BodyRuntime &runtime,
    const std::filesystem::path &model, const SmplMotion &motion,
    const std::vector<int32_t> &frames, const std::vector<Float3> &reference,
    const std::vector<Face> &faces, const MeshBinding &binding,
    const std::vector<int> &parts, const std::vector<int> &selected,
    const SourceFeatureOptions &options) {
  size_t total = frames.size(), slots = binding.face_ids.size();
  ChunkStore store(destination, total);
  int chunk = std::max(
      1, std::min(options.chunk_frames ? options.chunk_frames : int(total),
                  10800));
  double minimum = std::numeric_limits<double>::infinity();
  std::vector<int> face_ids;
  for (int id : selected)
    face_ids.push_back(binding.face_ids.at(id));
  size_t joint_count = 0;
  for (size_t start = 0; start < total; start += chunk) {
    size_t end = std::min(total, start + chunk), count = end - start;
    auto body_options = options.body;
    body_options.batch_size = std::min<int>(body_options.batch_size, count);
    body_options.max_batch_size = std::min(body_options.max_batch_size, 10800);
    auto output = runtime.motion(model, motion,
                                 {frames.begin() + start, frames.begin() + end},
                                 body_options);
    size_t vertex_count = output.vertices.size(1);
    joint_count = output.joints.size(1);
    auto vertices = source_to_retarget_frame(points(output.vertices), "smplx",
                                             motion.output_up, vertex_count),
         joints = source_to_retarget_frame(points(output.joints), "smplx",
                                           motion.output_up, joint_count);
    if (options.ground_align)
      for (size_t f = 0; f < count; ++f)
        for (int toe : {options.left_toe, options.right_toe})
          minimum =
              std::min(minimum, double(joints.at(f * joint_count + toe)[2]));
    float scale = static_cast<float>(options.scale);
    for (auto *v : {&vertices, &joints})
      for (auto &p : *v)
        for (float &x : p)
          x *= scale;
    std::vector<Float3> all_slots, all_normals;
    std::vector<std::array<float, 9>> rotations;
    all_slots.reserve(count * slots);
    all_normals.reserve(count * slots);
    for (size_t f = 0; f < count; ++f) {
      std::vector<Float3> frame(vertices.begin() + f * vertex_count,
                                vertices.begin() + (f + 1) * vertex_count);
      auto surface = source_surface(frame, faces, binding);
      all_slots.insert(all_slots.end(), surface.points.begin(),
                       surface.points.end());
      all_normals.insert(all_normals.end(), surface.normals.begin(),
                         surface.normals.end());
      if (options.normal_rotations) {
        auto r = source_face_rotations(frame, reference, faces, face_ids);
        rotations.insert(rotations.end(), r.begin(), r.end());
      }
    }
    store.write("source_slots", start, end,
                array(all_slots, "<f4", {count, slots, 3}));
    store.write("source_slot_normals", start, end,
                array(all_normals, "<f4", {count, slots, 3}));
    store.write("joints_scaled", start, end,
                array(joints, "<f4", {count, joint_count, 3}));
    if (options.normal_rotations)
      store.write("source_face_rotations", start, end,
                  array(rotations, "<f4", {count, selected.size(), 3, 3}));
    std::cout << "[SourceFeatureFeeder] frames=" << end << "/" << total << "\n"
              << std::flush;
  }
  double ground = options.ground_align ? minimum : 0.;
  if (ground >= options.mat_height)
    ground -= options.mat_height;
  float shift = static_cast<float>(ground * options.scale);
  auto source = store.array("source_slots"),
       joints = store.array("joints_scaled");
  for (auto *a : {&source, &joints}) {
    float *data = reinterpret_cast<float *>(const_cast<std::byte *>(a->data));
    for (size_t i = 2; i < a->nbytes / 4; i += 3)
      data[i] -= shift;
  }
  std::vector<Float3> source_points(source.nbytes / sizeof(Float3));
  std::memcpy(source_points.data(), source.data, source.nbytes);
  Cache payload{{"source_slots", source},
                {"source_slot_normals", store.array("source_slot_normals")},
                {"joints_scaled", joints}};
  payload.emplace_back(
      "source_face_rotations",
      options.normal_rotations
          ? store.array("source_face_rotations")
          : array(std::vector<float>{}, "<f4", {total, 0, 3, 3}));
  payload.emplace_back(
      "ground_z",
      array(std::vector<float>{static_cast<float>(ground)}, "<f4", {1}));
  payload.emplace_back(
      "smpl_scale",
      array(std::vector<float>{static_cast<float>(options.scale)}, "<f4", {1}));
  payload.emplace_back("selected_slot_ids",
                       array(selected, "<i4", {selected.size()}));
  payload.emplace_back("source_slot_part_ids",
                       array(parts, "<i4", {parts.size()}));
  payload.emplace_back("frame_ids", array(frames, "<i4", {total}));
  auto contact =
      options.ground_contacts
          ? source_ground_contacts(source_points, slots, options.ground_snap)
          : GroundContact{};
  for (auto entry : {std::pair{"ground", &contact.ground},
                     std::pair{"raw_ground", &contact.raw},
                     std::pair{"ground_weights", &contact.weights}})
    payload.emplace_back(entry.first,
                         array(*entry.second, "<f4",
                               options.ground_contacts
                                   ? std::vector<size_t>{total, slots}
                                   : std::vector<size_t>{0, 0}));
  std::vector<SourceContact> maps(total);
  size_t maximum = 0;
  if (options.self_contacts) {
    auto candidates = non_adjacent_source_pairs(parts, selected);
    for (size_t f = 0; f < total; ++f) {
      std::vector<Float3> frame(source_points.begin() + f * slots,
                                source_points.begin() + (f + 1) * slots);
      auto [threshold, clearance] =
          source_self_contacts(frame, parts, candidates, options.contact);
      std::vector<SourceContact> groups;
      for (auto &mode : options.contact_modes) {
        if (mode == "threshold_global_topk")
          groups.push_back(threshold);
        else if (mode == "source_clearance_body_pair_topk")
          groups.push_back(clearance);
        else
          throw std::invalid_argument("Unknown self-contact map mode: " + mode);
      }
      maps[f] = merge_source_contacts(groups);
      maximum = std::max(maximum, maps[f].pairs.size());
    }
  }
  std::vector<std::array<int, 2>> pairs(total * maximum, {-1, -1});
  std::vector<float> distances(total * maximum, 0), weights(total * maximum, 0);
  std::vector<int> counts;
  for (size_t f = 0; f < total; ++f) {
    counts.push_back(maps[f].pairs.size());
    std::copy(maps[f].pairs.begin(), maps[f].pairs.end(),
              pairs.begin() + f * maximum);
    std::copy(maps[f].distances.begin(), maps[f].distances.end(),
              distances.begin() + f * maximum);
    std::copy(maps[f].weights.begin(), maps[f].weights.end(),
              weights.begin() + f * maximum);
  }
  payload.emplace_back("self_contact_pair_ids",
                       array(pairs, "<i4", {total, maximum, 2}));
  payload.emplace_back("self_contact_distances",
                       array(distances, "<f4", {total, maximum}));
  payload.emplace_back("self_contact_weights",
                       array(weights, "<f4", {total, maximum}));
  payload.emplace_back("self_contact_counts", array(counts, "<i4", {total}));
  store.finish(payload);
}
} // namespace umr
